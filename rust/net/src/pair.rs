//! One WebRTC connection to one peer: a str0m `Rtc` with the two data
//! channels of the group. The type does no input or output of its own. The
//! driver gives it datagrams and a clock and takes datagrams and events.

use chrono_rs::net::Channel;
use std::net::UdpSocket;
use std::sync::Arc;
use std::time::{Duration, Instant};
use str0m::change::{SdpAnswer, SdpOffer, SdpPendingOffer};
use str0m::channel::{ChannelConfig, ChannelId, Reliability};
use str0m::crypto::CryptoProvider;
use str0m::{Candidate, Event, IceConnectionState, Input, Output, Rtc};

/// Label of the ordered channel with retransmission.
pub(crate) const RELIABLE: &str = "reliable";
/// Label of the unordered channel without retransmission.
pub(crate) const BEST_EFFORT: &str = "besteffort";

/// A pair that cannot be set up or that fails. The driver falls back to the relay.
#[derive(Debug)]
pub(crate) struct PairError(pub(crate) String);

fn fail<E: std::fmt::Debug>(context: &str) -> impl FnOnce(E) -> PairError + '_ {
    move |e| PairError(format!("{context}: {e:?}"))
}

#[derive(Debug)]
pub(crate) enum PairEvent {
    /// Both data channels are open.
    Up,
    Frame {
        channel: Channel,
        bytes: Vec<u8>,
    },
    /// The connection ended or failed, with the reason.
    Lost(&'static str),
}

/// What a pair needs to be built.
pub(crate) struct PairSetup<'a> {
    pub(crate) crypto: &'a Arc<CryptoProvider>,
    pub(crate) candidates: &'a [Candidate],
    pub(crate) max_buffered: usize,
}

pub(crate) struct Pair {
    rtc: Rtc,
    pending: Option<SdpPendingOffer>,
    reliable: Option<ChannelId>,
    best: Option<ChannelId>,
    up: bool,
    max_buffered: usize,
}

fn build(setup: &PairSetup) -> Result<Rtc, PairError> {
    let mut rtc = Rtc::builder()
        .set_crypto_provider(setup.crypto.clone())
        .set_sctp_max_buffered_amount(2 * setup.max_buffered)
        .build(Instant::now());
    for candidate in setup.candidates {
        rtc.add_local_candidate(candidate.clone());
    }
    Ok(rtc)
}

impl Pair {
    fn with(rtc: Rtc, setup: &PairSetup) -> Self {
        Self {
            rtc,
            pending: None,
            reliable: None,
            best: None,
            up: false,
            max_buffered: setup.max_buffered,
        }
    }

    /// The side that makes the offer. Returns the pair and the text of the offer.
    pub(crate) fn offer(setup: &PairSetup) -> Result<(Self, String), PairError> {
        let mut rtc = build(setup)?;
        let mut api = rtc.sdp_api();
        api.add_channel_with_config(ChannelConfig {
            label: RELIABLE.to_owned(),
            ordered: true,
            reliability: Reliability::Reliable,
            negotiated: None,
            protocol: String::new(),
        });
        api.add_channel_with_config(ChannelConfig {
            label: BEST_EFFORT.to_owned(),
            ordered: false,
            reliability: Reliability::MaxRetransmits { retransmits: 0 },
            negotiated: None,
            protocol: String::new(),
        });
        let (offer, pending) = api
            .apply()
            .ok_or_else(|| PairError("the offer has no change".to_owned()))?;
        let text = offer.to_sdp_string();
        let mut pair = Self::with(rtc, setup);
        pair.pending = Some(pending);
        Ok((pair, text))
    }

    /// The side that answers. Returns the pair and the text of the answer.
    pub(crate) fn answer(setup: &PairSetup, offer: &str) -> Result<(Self, String), PairError> {
        let offer = SdpOffer::from_sdp_string(offer).map_err(fail("offer"))?;
        let mut rtc = build(setup)?;
        let answer = rtc
            .sdp_api()
            .accept_offer(offer)
            .map_err(fail("accept offer"))?;
        let text = answer.to_sdp_string();
        Ok((Self::with(rtc, setup), text))
    }

    pub(crate) fn accept_answer(&mut self, answer: &str) -> Result<(), PairError> {
        let answer = SdpAnswer::from_sdp_string(answer).map_err(fail("answer"))?;
        let pending = self
            .pending
            .take()
            .ok_or_else(|| PairError("an answer without an offer".to_owned()))?;
        self.rtc
            .sdp_api()
            .accept_answer(pending, answer)
            .map_err(fail("accept answer"))
    }

    pub(crate) fn add_remote_candidate(&mut self, candidate: Candidate) {
        self.rtc.add_remote_candidate(candidate);
    }

    /// True when the datagram belongs to this connection.
    pub(crate) fn accepts(&self, input: &Input) -> bool {
        self.rtc.accepts(input)
    }

    pub(crate) fn input(&mut self, input: Input) -> Result<(), PairError> {
        self.rtc.handle_input(input).map_err(fail("input"))
    }

    /// Write one frame into a channel. `Ok(false)` when the channel has no
    /// room: the buffered amount is at the limit, or the connection is full.
    pub(crate) fn write(&mut self, channel: Channel, bytes: &[u8]) -> Result<bool, PairError> {
        let id = match channel {
            Channel::Reliable => self.reliable,
            Channel::BestEffort => self.best,
        }
        .ok_or_else(|| PairError("channel is not open".to_owned()))?;
        let limit = self.max_buffered;
        let mut channel = self
            .rtc
            .channel(id)
            .ok_or_else(|| PairError("channel is closed".to_owned()))?;
        if channel.buffered_amount() + bytes.len() > limit {
            return Ok(false);
        }
        channel.write(true, bytes).map_err(fail("write"))
    }

    /// Advance the clock, send every datagram that is ready and collect the
    /// events. Returns when the connection wants to be called again.
    pub(crate) fn drive(
        &mut self,
        now: Instant,
        socket: &UdpSocket,
        events: &mut Vec<PairEvent>,
    ) -> Instant {
        if self.rtc.handle_input(Input::Timeout(now)).is_err() {
            events.push(PairEvent::Lost("the clock input failed"));
            return now + Duration::from_secs(1);
        }
        loop {
            match self.rtc.poll_output() {
                Ok(Output::Transmit(transmit)) => {
                    // A datagram that cannot be sent is lost like on any network.
                    let _ = socket.send_to(&transmit.contents, transmit.destination);
                }
                Ok(Output::Timeout(at)) => return at,
                Ok(Output::Event(event)) => self.event(event, events),
                Err(_) => {
                    events.push(PairEvent::Lost("the output failed"));
                    return now + Duration::from_secs(1);
                }
            }
        }
    }

    fn event(&mut self, event: Event, events: &mut Vec<PairEvent>) {
        match event {
            Event::ChannelOpen(id, label) => {
                match label.as_str() {
                    RELIABLE => self.reliable = Some(id),
                    BEST_EFFORT => self.best = Some(id),
                    _ => return,
                }
                let threshold = self.max_buffered / 2;
                if let Some(mut channel) = self.rtc.channel(id) {
                    channel.set_buffered_amount_low_threshold(threshold);
                }
                if !self.up && self.reliable.is_some() && self.best.is_some() {
                    self.up = true;
                    events.push(PairEvent::Up);
                }
            }
            Event::ChannelData(data) => {
                let channel = if Some(data.id) == self.reliable {
                    Channel::Reliable
                } else if Some(data.id) == self.best {
                    Channel::BestEffort
                } else {
                    return;
                };
                events.push(PairEvent::Frame {
                    channel,
                    bytes: data.data,
                });
            }
            Event::ChannelClose(id) if Some(id) == self.reliable || Some(id) == self.best => {
                events.push(PairEvent::Lost("a data channel closed"))
            }
            Event::IceConnectionStateChange(IceConnectionState::Disconnected) | Event::Closed => {
                events.push(PairEvent::Lost("ICE failed or the peer closed"))
            }
            _ => {}
        }
    }

    /// End the connection and send the closing datagrams.
    pub(crate) fn shutdown(mut self, socket: &UdpSocket) {
        if self.rtc.close().is_err() {
            return;
        }
        let mut events = Vec::new();
        let now = Instant::now();
        self.drive(now, socket, &mut events);
    }
}
