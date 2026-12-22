//! The I/O thread of a link. It owns the UDP socket, the relay client and the
//! connection of every peer. The steps of one turn are: read the relay,
//! end the peers that the caller closed, write queued frames and advance the
//! clock of every connection, then wait for a datagram.
//!
//! A peer goes through `Connecting` and then `Direct` (both data channels
//! open) or `Relay` (the frames go through the relay). The caller sees a peer
//! only when it is `Direct` or `Relay`, as the browser link does.

use crate::config::WebRtcConfig;
use crate::pair::{Pair, PairEvent, PairSetup};
use crate::shared::Shared;
use crate::signal::{self, Signal};
use chrono_rs::net::relay::{RelayClient, RelayEvent};
use chrono_rs::net::{Channel, PeerId};
use std::collections::BTreeMap;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use str0m::crypto::CryptoProvider;
use str0m::net::{Protocol, Receive};
use str0m::{Candidate, Input};

/// Candidates that arrive before the description of the peer wait here.
const MAX_PENDING_CANDIDATES: usize = 64;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Phase {
    Connecting,
    Direct,
    Relay,
}

pub(crate) struct Slot {
    phase: Phase,
    pair: Option<Pair>,
    deadline: Instant,
    remote_ready: bool,
    pending_ice: Vec<Candidate>,
}

pub(crate) struct Driver {
    pub(crate) config: WebRtcConfig,
    pub(crate) rank: PeerId,
    pub(crate) relay: RelayClient,
    pub(crate) socket: UdpSocket,
    pub(crate) local: SocketAddr,
    pub(crate) candidates: Vec<Candidate>,
    pub(crate) crypto: Arc<CryptoProvider>,
    pub(crate) shared: Arc<Shared>,
    pub(crate) stop: Arc<AtomicBool>,
    pub(crate) slots: BTreeMap<PeerId, Slot>,
    pub(crate) fatal: bool,
}

/// Marks the link as closed when the thread ends, also after a panic.
struct CloseOnExit(Arc<Shared>);

impl Drop for CloseOnExit {
    fn drop(&mut self) {
        self.0.close();
    }
}

impl Driver {
    pub(crate) fn run(mut self) {
        let _closed = CloseOnExit(self.shared.clone());
        let mut buffer = vec![0u8; 65536];
        while !self.stop.load(Ordering::Relaxed) && !self.fatal {
            self.relay_events();
            self.teardown();
            let wait = self.drive();
            self.receive(&mut buffer, wait);
        }
        for slot in std::mem::take(&mut self.slots).into_values() {
            if let Some(pair) = slot.pair {
                pair.shutdown(&self.socket);
            }
        }
    }

    // ---- the relay ----

    fn relay_events(&mut self) {
        for _ in 0..256 {
            match self.relay.poll(Duration::ZERO) {
                None => break,
                Some(RelayEvent::PeerUp(peer)) => self.appears(peer),
                Some(RelayEvent::PeerDown(peer)) => self.leaves(peer),
                Some(RelayEvent::Data {
                    from,
                    channel,
                    bytes,
                }) => self.relay_frame(from, channel, bytes),
                Some(RelayEvent::Signal { from, bytes }) => self.signal(from, &bytes),
                Some(RelayEvent::Error(_)) => {}
                Some(RelayEvent::Closed) => {
                    self.fatal = true;
                    break;
                }
            }
        }
    }

    fn send_signal(&mut self, peer: PeerId, message: Vec<u8>) {
        if self.relay.send_signal(peer, &message).is_err() {
            self.fatal = true;
        }
    }

    fn send_candidates(&mut self, peer: PeerId) {
        let messages: Vec<Vec<u8>> = self
            .candidates
            .iter()
            .map(|c| signal::ice(&c.to_sdp_string()))
            .collect();
        for message in messages {
            self.send_signal(peer, message);
        }
    }

    /// The relay announces a peer: start the pair. The lower rank makes the offer.
    fn appears(&mut self, peer: PeerId) {
        if peer == self.rank || self.slots.contains_key(&peer) {
            return;
        }
        let mut slot = Slot {
            phase: Phase::Connecting,
            pair: None,
            deadline: Instant::now() + self.config.connect_timeout,
            remote_ready: false,
            pending_ice: Vec::new(),
        };
        let mut offer = None;
        let mut failed = None;
        if self.rank < peer {
            let setup = PairSetup {
                crypto: &self.crypto,
                candidates: &self.candidates,
                max_buffered: self.config.max_buffered,
            };
            match Pair::offer(&setup) {
                Ok((pair, sdp)) => {
                    slot.pair = Some(pair);
                    offer = Some(signal::offer(&sdp));
                }
                Err(e) => failed = Some(e.0),
            }
        }
        self.slots.insert(peer, slot);
        if let Some(why) = failed {
            self.lost(peer, &why);
        } else if let Some(message) = offer {
            self.send_signal(peer, message);
            self.send_candidates(peer);
        }
    }

    fn leaves(&mut self, peer: PeerId) {
        self.slots.remove(&peer);
        self.shared.peer_down(peer);
    }

    /// A frame through the relay. A peer that still connects and sends through
    /// the relay has no data channels: this side uses the relay too.
    fn relay_frame(&mut self, from: PeerId, channel: Channel, bytes: Vec<u8>) {
        if bytes.len() > self.config.max_frame {
            return;
        }
        match self.slots.get(&from).map(|s| s.phase) {
            None => return,
            Some(Phase::Connecting) => {
                if !self.config.fallback {
                    return;
                }
                self.lost(from, "the peer sends through the relay");
            }
            Some(_) => {}
        }
        self.shared.lock().stats.relay_in += 1;
        self.shared.deliver(from, channel, bytes);
    }

    fn signal(&mut self, from: PeerId, bytes: &[u8]) {
        let Some(message) = signal::parse(bytes) else {
            return;
        };
        let setup = PairSetup {
            crypto: &self.crypto,
            candidates: &self.candidates,
            max_buffered: self.config.max_buffered,
        };
        let Some(slot) = self.slots.get_mut(&from) else {
            return;
        };
        if slot.phase != Phase::Connecting {
            return;
        }
        let mut replies = Vec::new();
        let mut failed = None;
        match message {
            Signal::Offer(sdp) => {
                if self.rank < from || slot.pair.is_some() {
                    return;
                }
                match Pair::answer(&setup, &sdp) {
                    Ok((mut pair, answer)) => {
                        for candidate in std::mem::take(&mut slot.pending_ice) {
                            pair.add_remote_candidate(candidate);
                        }
                        slot.pair = Some(pair);
                        slot.remote_ready = true;
                        replies.push(signal::answer(&answer));
                    }
                    Err(e) => failed = Some(e.0),
                }
            }
            Signal::Answer(sdp) => {
                let Some(pair) = slot.pair.as_mut() else {
                    return;
                };
                if slot.remote_ready {
                    return;
                }
                match pair.accept_answer(&sdp) {
                    Ok(()) => {
                        slot.remote_ready = true;
                        for candidate in std::mem::take(&mut slot.pending_ice) {
                            pair.add_remote_candidate(candidate);
                        }
                    }
                    Err(e) => failed = Some(e.0),
                }
            }
            Signal::Ice(text) => {
                let Ok(candidate) = Candidate::from_sdp_string(&text) else {
                    return;
                };
                match (slot.pair.as_mut(), slot.remote_ready) {
                    (Some(pair), true) => pair.add_remote_candidate(candidate),
                    _ if slot.pending_ice.len() < MAX_PENDING_CANDIDATES => {
                        slot.pending_ice.push(candidate)
                    }
                    _ => {}
                }
            }
        }
        if let Some(why) = failed {
            self.lost(from, &why);
            return;
        }
        let answered = !replies.is_empty();
        for reply in replies {
            self.send_signal(from, reply);
        }
        if answered {
            self.send_candidates(from);
        }
    }

    // ---- the callers requests ----

    fn teardown(&mut self) {
        let peers = std::mem::take(&mut self.shared.lock().teardown);
        for peer in peers {
            if let Some(slot) = self.slots.remove(&peer) {
                if let Some(pair) = slot.pair {
                    pair.shutdown(&self.socket);
                }
            }
        }
    }

    /// Move queued frames to the channels or the relay, advance the clock of
    /// every connection and handle what the connections report. Returns how
    /// long the thread may wait for a datagram.
    fn drive(&mut self) -> Duration {
        let mut next = Instant::now() + self.config.io_tick;
        let peers: Vec<PeerId> = self.slots.keys().copied().collect();
        for peer in peers {
            self.flush(peer);
            if let Some(at) = self.pump(peer) {
                next = next.min(at);
            }
            let Some(slot) = self.slots.get(&peer) else {
                continue;
            };
            if slot.phase == Phase::Connecting {
                if Instant::now() >= slot.deadline {
                    self.lost(peer, "the pair did not open in time");
                } else {
                    next = next.min(slot.deadline);
                }
            }
        }
        next.saturating_duration_since(Instant::now())
            .max(Duration::from_millis(1))
    }

    /// Run the connection of one peer until it waits for time or input, and
    /// handle what it reports. A connection must be run after every input:
    /// its queues are small and a burst of datagrams would fill them.
    fn pump(&mut self, peer: PeerId) -> Option<Instant> {
        let pair = self.slots.get_mut(&peer)?.pair.as_mut()?;
        let mut events = Vec::new();
        let at = pair.drive(Instant::now(), &self.socket, &mut events);
        for event in events {
            self.report(peer, event);
        }
        Some(at)
    }

    fn report(&mut self, peer: PeerId, event: PairEvent) {
        match event {
            PairEvent::Up => {
                if let Some(slot) = self.slots.get_mut(&peer) {
                    if slot.phase == Phase::Connecting {
                        slot.phase = Phase::Direct;
                        self.shared.peer_up(peer, true);
                    }
                }
            }
            PairEvent::Frame { channel, bytes } => {
                if bytes.len() > self.config.max_frame {
                    return;
                }
                let mut st = self.shared.lock();
                st.stats.direct_in += 1;
                if channel == Channel::BestEffort {
                    st.stats.best_effort_in += 1;
                }
                drop(st);
                self.shared.deliver(peer, channel, bytes);
            }
            PairEvent::Lost(why) => self.lost(peer, why),
        }
    }

    /// The pair of a peer failed, timed out or never started: use the relay,
    /// or drop the peer when the fallback is off.
    fn lost(&mut self, peer: PeerId, why: &str) {
        let Some(slot) = self.slots.get_mut(&peer) else {
            return;
        };
        if slot.phase == Phase::Relay {
            return;
        }
        if let Some(pair) = slot.pair.take() {
            pair.shutdown(&self.socket);
        }
        slot.pending_ice.clear();
        self.shared.lock().last_failure = Some(format!("peer {peer}: {why}"));
        if self.config.fallback {
            slot.phase = Phase::Relay;
            self.shared.peer_to_relay(peer);
        } else {
            self.slots.remove(&peer);
            self.shared.peer_down(peer);
        }
    }

    /// Send the queued frames of one peer.
    fn flush(&mut self, peer: PeerId) {
        let Some(slot) = self.slots.get_mut(&peer) else {
            return;
        };
        match slot.phase {
            Phase::Connecting => {}
            Phase::Direct => {
                let Some(pair) = slot.pair.as_mut() else {
                    return;
                };
                let mut st = self.shared.lock();
                let Some(state) = st.peers.get_mut(&peer) else {
                    return;
                };
                let (mut written, mut dropped, mut failed) = (0u64, 0u64, None);
                while let Some(frame) = state.reliable.front() {
                    match pair.write(Channel::Reliable, frame) {
                        Ok(true) => {
                            state.reliable_bytes -= frame.len();
                            state.reliable.pop_front();
                            written += 1;
                        }
                        Ok(false) => break,
                        Err(e) => {
                            failed = Some(e.0);
                            break;
                        }
                    }
                }
                while failed.is_none() {
                    let Some(frame) = state.best.pop_front() else {
                        break;
                    };
                    state.best_bytes -= frame.len();
                    match pair.write(Channel::BestEffort, &frame) {
                        Ok(true) => written += 1,
                        Ok(false) => dropped += 1,
                        Err(e) => failed = Some(e.0),
                    }
                }
                st.stats.direct_out += written;
                st.stats.dropped += dropped;
                drop(st);
                if let Some(why) = failed {
                    self.lost(peer, &why);
                }
            }
            Phase::Relay => {
                let (reliable, best) = {
                    let mut st = self.shared.lock();
                    let Some(state) = st.peers.get_mut(&peer) else {
                        return;
                    };
                    state.reliable_bytes = 0;
                    state.best_bytes = 0;
                    (
                        std::mem::take(&mut state.reliable),
                        std::mem::take(&mut state.best),
                    )
                };
                let mut sent = 0u64;
                for (channel, frames) in
                    [(Channel::Reliable, reliable), (Channel::BestEffort, best)]
                {
                    for frame in frames {
                        if self.relay.send_data(peer, channel, &frame).is_err() {
                            self.fatal = true;
                            return;
                        }
                        sent += 1;
                    }
                }
                self.shared.lock().stats.relay_out += sent;
            }
        }
    }

    // ---- the socket ----

    fn receive(&mut self, buffer: &mut [u8], wait: Duration) {
        let _ = self.socket.set_read_timeout(Some(wait));
        // An error is a timeout, or on Windows the report of a datagram that
        // reached no socket. Both end this wait.
        let Ok((size, source)) = self.socket.recv_from(buffer) else {
            return;
        };
        // Read what else is ready, then put the socket back in blocking mode
        // before any connection sends: a send on a socket that does not block
        // can fail when its buffer is full, and the datagram would be lost.
        let mut batch = vec![(source, buffer[..size].to_vec())];
        if self.socket.set_nonblocking(true).is_ok() {
            while batch.len() < 256 {
                let Ok((size, source)) = self.socket.recv_from(buffer) else {
                    break;
                };
                batch.push((source, buffer[..size].to_vec()));
            }
            let _ = self.socket.set_nonblocking(false);
        }
        for (source, data) in batch {
            self.datagram(source, &data);
        }
    }

    /// The address that a datagram was sent to, as the connections know it.
    fn destination(&self, source: SocketAddr) -> SocketAddr {
        if !self.local.ip().is_unspecified() {
            return self.local;
        }
        self.config
            .advertise
            .iter()
            .find(|ip| ip.is_ipv4() == source.is_ipv4())
            .map_or(self.local, |ip| SocketAddr::new(*ip, self.local.port()))
    }

    fn datagram(&mut self, source: SocketAddr, data: &[u8]) {
        let destination = self.destination(source);
        let Ok(receive) = Receive::new(Protocol::Udp, source, destination, data) else {
            return;
        };
        let input = Input::Receive(Instant::now(), receive);
        let Some(peer) = self
            .slots
            .iter()
            .find(|(_, s)| s.pair.as_ref().is_some_and(|p| p.accepts(&input)))
            .map(|(peer, _)| *peer)
        else {
            return;
        };
        let failed = self
            .slots
            .get_mut(&peer)
            .and_then(|s| s.pair.as_mut())
            .and_then(|pair| pair.input(input).err());
        match failed {
            Some(error) => self.lost(peer, &error.0),
            None => {
                self.pump(peer);
            }
        }
    }
}
