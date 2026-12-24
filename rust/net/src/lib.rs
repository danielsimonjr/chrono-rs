//! Native WebRTC link for the network groups of `chrono_rs`.
//!
//! [WebRtcLink] implements [chrono_rs::net::Link] with the same rules as the
//! browser link `createWebRtcLink` of `rust/web/chrono-net.mjs`, so a native
//! process and a browser page can be members of one group:
//!
//! * The relay (`chrono_rs::net::relay`) carries the signalling: offer,
//!   answer and ICE candidates as JSON in relay `SIGNAL` messages.
//! * Each pair has two data channels. `reliable` is ordered and retransmits.
//!   `besteffort` is unordered with no retransmission. The lower rank makes
//!   the offer.
//! * A peer is reported up when both channels are open. A pair that does not
//!   open in `connect_timeout`, or that fails, sends its frames through the
//!   relay: the peer goes down and comes up again.
//! * Queues are bounded. A reliable frame that does not fit ends the peer
//!   and `send` returns an error. A best-effort frame that does not fit is
//!   dropped.
//!
//! The connections use str0m (pure Rust ICE, DTLS and SCTP, no async
//! runtime). One I/O thread owns the UDP socket and the connections.
//! The socket binds to the loopback address by default. Only host candidates
//! are offered, and no STUN or TURN server is used unless the settings name one.

mod config;
mod driver;
mod pair;
mod shared;
mod signal;
mod stun;

pub use config::{LinkError, WebRtcConfig};
pub use shared::Stats;

use chrono_rs::net::{Channel, Link, LinkEvent, NetError, PeerId};
use driver::Driver;
use shared::Shared;
use std::net::{Ipv4Addr, Ipv6Addr, SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use str0m::Candidate;

/// A [Link] over WebRTC data channels, with the relay as signalling and fallback.
pub struct WebRtcLink {
    rank: PeerId,
    local_addr: SocketAddr,
    max_frame: usize,
    max_queued: usize,
    shared: Arc<Shared>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    /// Sends an empty datagram to the socket of the I/O thread. The thread
    /// then leaves its wait at once instead of at the end of `io_tick`.
    waker: UdpSocket,
    wake_addr: SocketAddr,
}

/// A view of a link that other threads may keep, for example after the link
/// moved into a `Runner`.
#[derive(Clone)]
pub struct Observer {
    shared: Arc<Shared>,
}

impl Observer {
    /// True when the peer is up and its frames use the data channels. False
    /// for a peer that uses the relay, and for an unknown peer.
    pub fn direct(&self, peer: PeerId) -> bool {
        self.shared
            .lock()
            .peers
            .get(&peer)
            .is_some_and(|p| p.direct)
    }

    /// The peers that are up now.
    pub fn peers(&self) -> Vec<PeerId> {
        self.shared.lock().peers.keys().copied().collect()
    }

    pub fn stats(&self) -> Stats {
        self.shared.lock().stats
    }

    /// Why the last pair of this link failed, if one did.
    pub fn last_failure(&self) -> Option<String> {
        self.shared.lock().last_failure.clone()
    }
}

impl WebRtcLink {
    /// Connect to the relay as member `rank` of `room` and start the I/O thread.
    pub fn connect(
        relay: impl ToSocketAddrs,
        room: &str,
        rank: PeerId,
        config: WebRtcConfig,
    ) -> Result<Self, LinkError> {
        config.validate()?;
        let socket = UdpSocket::bind(config.bind)?;
        let local = socket.local_addr()?;
        let wake_ip = match (local.ip().is_unspecified(), local.is_ipv4()) {
            (false, _) => local.ip(),
            (true, true) => Ipv4Addr::LOCALHOST.into(),
            (true, false) => Ipv6Addr::LOCALHOST.into(),
        };
        let waker = UdpSocket::bind(SocketAddr::new(wake_ip, 0))?;
        let wake_addr = SocketAddr::new(wake_ip, local.port());
        let ips = if config.advertise.is_empty() {
            vec![local.ip()]
        } else {
            config.advertise.clone()
        };
        let mut candidates = Vec::new();
        for ip in ips {
            let candidate = Candidate::host(SocketAddr::new(ip, local.port()), "udp")
                .map_err(|_| LinkError::Config("an address cannot be a host candidate"))?;
            candidates.push(candidate);
        }
        candidates.extend(stun::gather(
            &socket,
            local,
            &config.stun_servers,
            config.relay_timeout,
        ));
        let relay = chrono_rs::net::relay::RelayClient::connect(
            relay,
            room,
            rank,
            config.relay_max_message,
            config.relay_timeout,
        )
        .map_err(LinkError::Relay)?;
        let shared = Arc::new(Shared::new(config.max_inbox));
        let stop = Arc::new(AtomicBool::new(false));
        let (max_frame, max_queued) = (config.max_frame, config.max_queued);
        let driver = Driver {
            config,
            rank,
            relay,
            socket,
            local,
            candidates,
            crypto: Arc::new(str0m::crypto::from_feature_flags()),
            shared: shared.clone(),
            stop: stop.clone(),
            slots: Default::default(),
            fatal: false,
        };
        let thread = std::thread::Builder::new()
            .name(format!("chrono-net-{rank}"))
            .spawn(move || driver.run())?;
        Ok(Self {
            rank,
            local_addr: local,
            max_frame,
            max_queued,
            shared,
            stop,
            thread: Some(thread),
            waker,
            wake_addr,
        })
    }

    /// The address of the UDP socket.
    pub fn local_addr(&self) -> SocketAddr {
        self.local_addr
    }

    /// A handle for `direct`, `peers` and `stats` that stays valid when the
    /// link moves.
    pub fn observer(&self) -> Observer {
        Observer {
            shared: self.shared.clone(),
        }
    }

    /// True when the peer is up and its frames use the data channels.
    pub fn direct(&self, peer: PeerId) -> bool {
        self.observer().direct(peer)
    }

    pub fn stats(&self) -> Stats {
        self.observer().stats()
    }
}

impl Link for WebRtcLink {
    fn local(&self) -> PeerId {
        self.rank
    }

    /// Queue one frame. Frames above `max_frame` are refused with
    /// `TooLarge`. A reliable frame that does not fit in the queue of the
    /// peer ends the peer: `send` returns `Closed` and `poll` reports `PeerDown`.
    fn send(&mut self, to: PeerId, channel: Channel, bytes: &[u8]) -> Result<(), NetError> {
        if bytes.len() > self.max_frame {
            return Err(NetError::TooLarge);
        }
        let mut st = self.shared.lock();
        if st.closed {
            return Err(NetError::Closed);
        }
        let max = self.max_queued;
        let peer = st.peers.get_mut(&to).ok_or(NetError::UnknownPeer)?;
        let wake;
        match channel {
            Channel::Reliable => {
                if peer.reliable_bytes + bytes.len() > max {
                    st.stats.overflows += 1;
                    st.peers.remove(&to);
                    st.teardown.push(to);
                    st.events.push_back(LinkEvent::PeerDown(to));
                    self.shared.notify();
                    return Err(NetError::Closed);
                }
                wake = peer.reliable.is_empty() && peer.best.is_empty();
                peer.reliable_bytes += bytes.len();
                peer.reliable.push_back(bytes.to_vec());
            }
            Channel::BestEffort => {
                if peer.best_bytes + bytes.len() > max {
                    st.stats.dropped += 1;
                    return Ok(());
                }
                wake = peer.reliable.is_empty() && peer.best.is_empty();
                peer.best_bytes += bytes.len();
                peer.best.push_back(bytes.to_vec());
            }
        }
        drop(st);
        if wake {
            // The I/O thread may wait for a datagram: give it one.
            let _ = self.waker.send_to(&[], self.wake_addr);
        }
        Ok(())
    }

    fn poll(&mut self, timeout: Duration) -> Result<Option<LinkEvent>, NetError> {
        let deadline = Instant::now() + timeout;
        let mut st = self.shared.lock();
        loop {
            if let Some(event) = st.events.pop_front() {
                if matches!(event, LinkEvent::Frame { .. }) {
                    st.frames_queued -= 1;
                }
                return Ok(Some(event));
            }
            if st.closed {
                return Err(NetError::Closed);
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(None);
            }
            st = self.shared.wait(st, left);
        }
    }

    /// End the connection to one peer. No event follows.
    fn close(&mut self, peer: PeerId) {
        let mut st = self.shared.lock();
        st.peers.remove(&peer);
        st.teardown.push(peer);
    }
}

impl Drop for WebRtcLink {
    /// Stop the I/O thread. The sockets close, and the relay sees the member leave.
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
