//! The [Link] trait: the one interface between a [super::Node] and a way
//! to move bytes. A link connects this node to a set of peers. It reports
//! when a peer appears or disappears and carries frames per peer, in order on
//! the reliable channel. In-process queues, threads, Web Workers, a WebSocket
//! relay and a WebRTC data channel are all links, so the code above does not
//! change when the link changes.

use super::frame::{Channel, NetError, PeerId};
use std::time::Duration;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkEvent {
    PeerUp(PeerId),
    PeerDown(PeerId),
    Frame { from: PeerId, bytes: Vec<u8> },
}

pub trait Link {
    fn local(&self) -> PeerId;

    /// Send one frame to a connected peer. A link with a bounded queue drops a
    /// best-effort frame that does not fit. For a reliable frame it
    /// disconnects the peer that does not read, and reports `PeerDown`.
    fn send(&mut self, to: PeerId, channel: Channel, bytes: &[u8]) -> Result<(), NetError>;

    /// The next event. With a zero timeout it returns at once.
    fn poll(&mut self, timeout: Duration) -> Result<Option<LinkEvent>, NetError>;

    /// End the connection to one peer.
    fn close(&mut self, peer: PeerId);
}

#[cfg(not(target_arch = "wasm32"))]
mod local {
    use super::*;
    use crate::net::{Config, Node, Round};
    use std::collections::{BTreeMap, VecDeque};
    use std::sync::{Arc, Condvar, Mutex, MutexGuard};
    use std::time::Instant;

    struct State {
        mailboxes: BTreeMap<PeerId, VecDeque<LinkEvent>>,
        max_queue: usize,
    }

    struct Shared {
        state: Mutex<State>,
        wake: Condvar,
    }

    fn lock(shared: &Shared) -> MutexGuard<'_, State> {
        shared.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// A set of queues in memory. [LocalHub::join] gives one [LocalLink]
    /// per peer. All links may live in one thread, which polls them with a
    /// zero timeout, or each link may live in a thread of its own, which polls
    /// with a timeout. Every queue holds at most `max_queue` events.
    #[derive(Clone)]
    pub struct LocalHub {
        shared: Arc<Shared>,
    }

    impl LocalHub {
        pub fn new(max_queue: usize) -> Self {
            Self {
                shared: Arc::new(Shared {
                    state: Mutex::new(State {
                        mailboxes: BTreeMap::new(),
                        max_queue,
                    }),
                    wake: Condvar::new(),
                }),
            }
        }

        /// A new peer. Every present peer and the new one get `PeerUp`.
        pub fn join(&self, id: PeerId) -> Option<LocalLink> {
            let mut state = lock(&self.shared);
            if state.mailboxes.contains_key(&id) {
                return None;
            }
            let mut mine = VecDeque::new();
            for (other, queue) in state.mailboxes.iter_mut() {
                queue.push_back(LinkEvent::PeerUp(id));
                mine.push_back(LinkEvent::PeerUp(*other));
            }
            state.mailboxes.insert(id, mine);
            self.shared.wake.notify_all();
            Some(LocalLink {
                id,
                shared: self.shared.clone(),
            })
        }
    }

    pub struct LocalLink {
        id: PeerId,
        shared: Arc<Shared>,
    }

    fn remove(state: &mut State, id: PeerId) {
        if state.mailboxes.remove(&id).is_some() {
            for queue in state.mailboxes.values_mut() {
                queue.push_back(LinkEvent::PeerDown(id));
            }
        }
    }

    impl Drop for LocalLink {
        fn drop(&mut self) {
            remove(&mut lock(&self.shared), self.id);
            self.shared.wake.notify_all();
        }
    }

    impl Link for LocalLink {
        fn local(&self) -> PeerId {
            self.id
        }

        fn send(&mut self, to: PeerId, channel: Channel, bytes: &[u8]) -> Result<(), NetError> {
            let mut state = lock(&self.shared);
            let max = state.max_queue;
            let queue = state.mailboxes.get_mut(&to).ok_or(NetError::UnknownPeer)?;
            if queue.len() >= max {
                if channel == Channel::BestEffort {
                    return Ok(());
                }
                // A reader that does not keep up is disconnected.
                remove(&mut state, to);
                self.shared.wake.notify_all();
                return Err(NetError::Closed);
            }
            queue.push_back(LinkEvent::Frame {
                from: self.id,
                bytes: bytes.to_vec(),
            });
            self.shared.wake.notify_all();
            Ok(())
        }

        fn poll(&mut self, timeout: Duration) -> Result<Option<LinkEvent>, NetError> {
            let deadline = Instant::now() + timeout;
            let mut state = lock(&self.shared);
            loop {
                let queue = state.mailboxes.get_mut(&self.id).ok_or(NetError::Closed)?;
                if let Some(event) = queue.pop_front() {
                    return Ok(Some(event));
                }
                let left = deadline.saturating_duration_since(Instant::now());
                if left.is_zero() {
                    return Ok(None);
                }
                state = self
                    .shared
                    .wake
                    .wait_timeout(state, left)
                    .unwrap_or_else(|e| e.into_inner())
                    .0;
            }
        }

        /// A hub has no connection of one pair to end. Peers see `PeerDown`
        /// of this node when the link is dropped. The node refuses the frames
        /// of a peer that it has removed.
        fn close(&mut self, _peer: PeerId) {}
    }

    /// A [Node] with a [Link] and a clock. It repeats the three steps of a
    /// network loop: send what the node produced, read what the link has,
    /// advance the clock.
    pub struct Runner<L: Link> {
        pub node: Node,
        link: L,
        start: Instant,
    }

    impl<L: Link> Runner<L> {
        pub fn new(link: L, config: Config) -> Option<Self> {
            if link.local() != config.rank {
                return None;
            }
            Some(Self {
                node: Node::new(config)?,
                link,
                start: Instant::now(),
            })
        }

        pub fn now(&self) -> u64 {
            self.start.elapsed().as_millis() as u64
        }

        pub fn flush(&mut self) {
            while let Some(t) = self.node.poll_transmit() {
                if self.link.send(t.to, t.channel, &t.bytes).is_err() {
                    let now = self.now();
                    self.node.peer_down(t.to, now);
                }
            }
            while let Some(peer) = self.node.poll_close() {
                self.link.close(peer);
            }
        }

        /// One step of the loop. Waits up to `timeout` for the first event
        /// and then reads every event that is ready. Returns the number of
        /// frames that this step handled.
        pub fn pump(&mut self, timeout: Duration) -> Result<usize, NetError> {
            self.flush();
            let mut wait = timeout;
            let mut handled = 0;
            while handled < 4096 {
                let Some(event) = self.link.poll(wait)? else {
                    break;
                };
                wait = Duration::ZERO;
                handled += 1;
                let now = self.now();
                match event {
                    LinkEvent::PeerUp(peer) => self.node.peer_up(peer, now),
                    LinkEvent::PeerDown(peer) => self.node.peer_down(peer, now),
                    LinkEvent::Frame { from, bytes } => {
                        // A faulty frame is dropped and the group goes on.
                        let _ = self.node.handle(from, &bytes, now);
                    }
                }
                self.flush();
            }
            let now = self.now();
            self.node.tick(now);
            self.flush();
            Ok(handled)
        }

        /// SynMPICommunicator::Synchronize: contribute a packet and wait for
        /// the packets of all members.
        pub fn all_gather(&mut self, payload: &[u8], limit: Duration) -> Result<Round, NetError> {
            let deadline = Instant::now() + limit;
            loop {
                match self.node.start_round(payload) {
                    Ok(_) => {
                        self.flush();
                        break;
                    }
                    Err(
                        NetError::Busy
                        | NetError::Joining
                        | NetError::NotReady
                        | NetError::NotAdmitted,
                    ) => {}
                    Err(e) => return Err(e),
                }
                if Instant::now() >= deadline {
                    return Err(NetError::Timeout);
                }
                self.pump(Duration::from_millis(5))?;
            }
            loop {
                if let Some(round) = self.node.poll_round() {
                    return Ok(round);
                }
                if Instant::now() >= deadline {
                    return Err(NetError::Timeout);
                }
                self.pump(Duration::from_millis(5))?;
            }
        }

        /// SynCommunicator::Barrier: a round with an empty packet.
        pub fn barrier(&mut self, limit: Duration) -> Result<Round, NetError> {
            self.all_gather(&[], limit)
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub use local::{LocalHub, LocalLink, Runner};
