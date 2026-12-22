//! The state that the caller of the link and the I/O thread share. One lock
//! guards it. The caller reads events and puts frames into the bounded
//! queues of a peer. The I/O thread moves the frames to the data channels
//! (or to the relay) and puts the events of the network here.

use chrono_rs::net::{Channel, LinkEvent, PeerId};
use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, VecDeque};
use std::sync::{Condvar, Mutex, MutexGuard};

/// Counters of one link. They only grow.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Pairs that went to the relay because the data channels did not open or failed.
    pub fallbacks: u64,
    /// Frames that were written to a data channel.
    pub direct_out: u64,
    /// Frames that came from a data channel.
    pub direct_in: u64,
    /// Frames that came from the unordered data channel (a part of `direct_in`).
    pub best_effort_in: u64,
    /// Frames that were sent through the relay.
    pub relay_out: u64,
    /// Frames that came through the relay.
    pub relay_in: u64,
    /// Best-effort frames that were dropped because a queue or a channel was full.
    pub dropped: u64,
    /// Peers that were ended because a reliable queue or the inbox was full.
    pub overflows: u64,
}

/// What the caller may know about a peer that is up.
pub(crate) struct PeerState {
    pub(crate) direct: bool,
    pub(crate) reliable: VecDeque<Vec<u8>>,
    pub(crate) reliable_bytes: usize,
    pub(crate) best: VecDeque<Vec<u8>>,
    pub(crate) best_bytes: usize,
}

impl PeerState {
    pub(crate) fn new(direct: bool) -> Self {
        Self {
            direct,
            reliable: VecDeque::new(),
            reliable_bytes: 0,
            best: VecDeque::new(),
            best_bytes: 0,
        }
    }
}

#[derive(Default)]
pub(crate) struct State {
    pub(crate) events: VecDeque<LinkEvent>,
    pub(crate) frames_queued: usize,
    /// The peers that are up, in the order of the node.
    pub(crate) peers: BTreeMap<PeerId, PeerState>,
    /// Peers whose connection the I/O thread ends without an event.
    pub(crate) teardown: Vec<PeerId>,
    pub(crate) closed: bool,
    pub(crate) stats: Stats,
    /// The reason of the last pair that failed, for diagnosis.
    pub(crate) last_failure: Option<String>,
}

pub(crate) struct Shared {
    state: Mutex<State>,
    wake: Condvar,
    max_inbox: usize,
}

impl Shared {
    pub(crate) fn new(max_inbox: usize) -> Self {
        Self {
            state: Mutex::default(),
            wake: Condvar::new(),
            max_inbox,
        }
    }

    pub(crate) fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Wait for a change until the deadline passes.
    pub(crate) fn wait<'a>(
        &self,
        guard: MutexGuard<'a, State>,
        left: std::time::Duration,
    ) -> MutexGuard<'a, State> {
        self.wake
            .wait_timeout(guard, left)
            .unwrap_or_else(|e| e.into_inner())
            .0
    }

    pub(crate) fn notify(&self) {
        self.wake.notify_all();
    }

    /// The peer is up. A peer that is up already gives no event.
    pub(crate) fn peer_up(&self, peer: PeerId, direct: bool) {
        let mut st = self.lock();
        if let Entry::Vacant(slot) = st.peers.entry(peer) {
            slot.insert(PeerState::new(direct));
            st.events.push_back(LinkEvent::PeerUp(peer));
            self.notify();
        }
    }

    /// The peer is gone. Its queues end. Returns false when it was not up.
    pub(crate) fn peer_down(&self, peer: PeerId) -> bool {
        let mut st = self.lock();
        let was_up = st.peers.remove(&peer).is_some();
        if was_up {
            st.events.push_back(LinkEvent::PeerDown(peer));
            self.notify();
        }
        was_up
    }

    /// The pair of a peer failed and the frames go through the relay: the
    /// caller sees the peer go down and come up again.
    pub(crate) fn peer_to_relay(&self, peer: PeerId) {
        let mut st = self.lock();
        if st.peers.remove(&peer).is_some() {
            st.events.push_back(LinkEvent::PeerDown(peer));
        }
        st.peers.insert(peer, PeerState::new(false));
        st.events.push_back(LinkEvent::PeerUp(peer));
        st.stats.fallbacks += 1;
        self.notify();
    }

    /// A frame for the caller. A peer that is not up gets no frame. Returns
    /// false when the inbox is full of reliable frames and the peer ended.
    pub(crate) fn deliver(&self, from: PeerId, channel: Channel, bytes: Vec<u8>) -> bool {
        let mut st = self.lock();
        if !st.peers.contains_key(&from) {
            return true;
        }
        if st.frames_queued >= self.max_inbox {
            if channel == Channel::BestEffort {
                st.stats.dropped += 1;
                return true;
            }
            // The reader does not keep up: end the peer, as a hub does.
            st.stats.overflows += 1;
            st.peers.remove(&from);
            st.events.push_back(LinkEvent::PeerDown(from));
            st.teardown.push(from);
            self.notify();
            return false;
        }
        st.frames_queued += 1;
        st.events.push_back(LinkEvent::Frame { from, bytes });
        self.notify();
        true
    }

    pub(crate) fn close(&self) {
        let mut st = self.lock();
        let up: Vec<PeerId> = st.peers.keys().copied().collect();
        for peer in up {
            st.peers.remove(&peer);
            st.events.push_back(LinkEvent::PeerDown(peer));
        }
        st.closed = true;
        self.notify();
    }
}
