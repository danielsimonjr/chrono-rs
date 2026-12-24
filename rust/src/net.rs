//! Group communication for SynChrono and ROS topics without MPI, DDS or a ROS 2
//! installation. [Node] holds the protocol and has no input or output.
//! A [Link] moves bytes: [LocalHub] (in one process or between threads), a
//! WebSocket through the relay ([relay], [websocket]), Web Workers in the
//! browser, or a WebRTC data channel (crate `chrono_net`, and the browser's own
//! RTCDataChannel). The semantics are the same for every link.
//!
//! The collectives follow SynMPICommunicator (all-gather in rank order,
//! barrier), the topics follow ChROSBridge (publish, subscribe, quality of
//! service) and the membership follows SynDDSCommunicator (peers appear and
//! disappear, a node waits for the founders).

mod frame;
mod link;
mod node;
#[cfg(not(target_arch = "wasm32"))]
pub mod relay;
#[cfg(not(target_arch = "wasm32"))]
pub mod websocket;

pub use frame::{Channel, Joiner, NetError, PeerId, Splitter};
pub use link::{Link, LinkEvent};
#[cfg(not(target_arch = "wasm32"))]
pub use link::{LocalHub, LocalLink, Runner};
pub use node::{Config, Event, Node, Qos, Round, TopicSample, Transmit};
