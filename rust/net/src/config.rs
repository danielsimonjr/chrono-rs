//! Settings of a [WebRtcLink](crate::WebRtcLink) and its error type.

use chrono_rs::net::websocket::WsError;
use std::net::{IpAddr, SocketAddr};
use std::time::Duration;

/// Settings of a link. Every default is safe for one machine: the socket
/// binds to the loopback address, only host candidates are used and no STUN
/// or TURN server is named.
#[derive(Clone, Debug)]
pub struct WebRtcConfig {
    /// Address of the UDP socket. The address must name one interface, unless
    /// `advertise` names the addresses to offer. Port 0 takes a free port.
    pub bind: SocketAddr,
    /// Addresses that go into the host candidates, with the port of the
    /// socket. Empty means the address of the socket.
    pub advertise: Vec<IpAddr>,
    /// STUN servers as `host:port`. Empty by default: no connection to a
    /// public server is made. A server is asked once, when the link starts,
    /// and the mapped address becomes a further candidate.
    pub stun_servers: Vec<String>,
    /// The largest frame that `send` accepts and that a peer may send, in bytes.
    pub max_frame: usize,
    /// The most that the link writes into one data channel before it keeps
    /// frames back, in bytes.
    pub max_buffered: usize,
    /// The bounded send queue of one peer and one channel, in bytes.
    pub max_queued: usize,
    /// The most frames that wait for `poll`. A reader that stays behind loses
    /// best-effort frames and, for a reliable frame, the peer.
    pub max_inbox: usize,
    /// Time to open both data channels of a pair. After it the pair uses the relay.
    pub connect_timeout: Duration,
    /// Use the relay for the frames of a pair that does not open or that fails.
    pub fallback: bool,
    /// The longest wait of the I/O thread for a datagram. This is also the
    /// delay of a frame that waits in a queue.
    pub io_tick: Duration,
    /// Time to connect to the relay, and the time of one write to it.
    pub relay_timeout: Duration,
    /// The largest relay message that this link reads, in bytes.
    pub relay_max_message: usize,
}

impl Default for WebRtcConfig {
    fn default() -> Self {
        Self {
            bind: SocketAddr::from(([127, 0, 0, 1], 0)),
            advertise: Vec::new(),
            stun_servers: Vec::new(),
            max_frame: 16 * 1024,
            max_buffered: 1 << 20,
            max_queued: 1 << 20,
            max_inbox: 4096,
            connect_timeout: Duration::from_secs(10),
            fallback: true,
            io_tick: Duration::from_millis(2),
            relay_timeout: Duration::from_secs(10),
            relay_max_message: 64 * 1024,
        }
    }
}

/// Why a link could not start.
#[derive(Debug)]
pub enum LinkError {
    /// A setting is not valid.
    Config(&'static str),
    /// The UDP socket or the I/O thread failed.
    Io(std::io::Error),
    /// The relay refused or did not answer.
    Relay(WsError),
}

impl std::fmt::Display for LinkError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            LinkError::Config(why) => write!(f, "invalid setting: {why}"),
            LinkError::Io(e) => write!(f, "socket: {e}"),
            LinkError::Relay(e) => write!(f, "relay: {e:?}"),
        }
    }
}

impl std::error::Error for LinkError {}

impl From<std::io::Error> for LinkError {
    fn from(e: std::io::Error) -> Self {
        LinkError::Io(e)
    }
}

impl WebRtcConfig {
    pub(crate) fn validate(&self) -> Result<(), LinkError> {
        let bad = LinkError::Config;
        if !(64..=60 * 1024).contains(&self.max_frame) {
            return Err(bad("max_frame must be 64 to 61440 bytes"));
        }
        if self.max_buffered < self.max_frame || self.max_queued < self.max_frame {
            return Err(bad("max_buffered and max_queued must hold one frame"));
        }
        if self.max_inbox == 0 {
            return Err(bad("max_inbox must be at least 1"));
        }
        if self.io_tick < Duration::from_millis(1) || self.io_tick > Duration::from_millis(100) {
            return Err(bad("io_tick must be 1 to 100 ms"));
        }
        if self.connect_timeout.is_zero() || self.relay_timeout.is_zero() {
            return Err(bad("timeouts must not be zero"));
        }
        if self.relay_max_message < self.max_frame + 64 {
            return Err(bad("relay_max_message must hold a frame and its header"));
        }
        if self.bind.ip().is_multicast()
            || self.bind.ip().is_unspecified() && self.advertise.is_empty()
        {
            return Err(bad(
                "bind must name an interface address, or advertise must name the addresses to offer",
            ));
        }
        if self
            .advertise
            .iter()
            .any(|ip| ip.is_unspecified() || ip.is_multicast())
        {
            return Err(bad("advertise must hold unicast addresses"));
        }
        Ok(())
    }
}
