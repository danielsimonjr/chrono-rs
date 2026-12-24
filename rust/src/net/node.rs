//! The group protocol of SynCommunicator, SynMPICommunicator and the
//! publish and subscribe calls of ChROSBridge, with no input or output of its
//! own: bytes arrive through [Node::handle], and bytes to send leave
//! through [Node::poll_transmit]. A link of any kind (threads, Web Workers,
//! WebSocket, WebRTC) only moves the frames. Time is a millisecond counter that
//! the caller supplies.
//!
//! - Round: `all_gather` of SynMPICommunicator::Synchronize. Every member
//!   contributes one packet and every member gets all packets in rank order.
//!   An empty packet is a barrier (SynCommunicator::Barrier).
//! - Direct message: one reliable, ordered message to one peer or to all.
//! - Topic: publish and subscribe with a quality of service (ChROSQoS).
//! - Keepalive: a ping when a peer is silent and a timeout that removes it.
//! - Late join: a node that is not a founder asks the members. Every member
//!   pauses at its next round, the joiner picks the first round that no member
//!   has started, and all members include the joiner from that round on.
//! - Leave: a peer that disconnects or times out leaves the group. A running
//!   round stops waiting for it.
//!
//! A link must deliver the frames of one peer on the `Reliable` channel in
//! order and without loss. A node never sends to itself.

use super::frame::*;
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// Quality of service of a topic, as ChROSQoS (`core::QoSSpec`).
/// `reliable` selects the reliable channel, otherwise the best-effort channel.
/// `latched` is TransientLocal: a late subscriber gets the last sample.
/// `depth` is the KEEP_LAST depth of the subscriber queue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Qos {
    pub reliable: bool,
    pub latched: bool,
    pub depth: u16,
}

impl Qos {
    /// Reliable, volatile, depth 10.
    pub const DEFAULT: Self = Self::new(true, false, 10);
    /// Best-effort, volatile, depth 5 (high-rate sensor streams).
    pub const SENSOR_DATA: Self = Self::new(false, false, 5);
    /// Reliable, transient-local, depth 1 (for example the robot model).
    pub const LATCHED: Self = Self::new(true, true, 1);
    /// Best-effort, volatile, depth 1 (the clock).
    pub const CLOCK: Self = Self::new(false, false, 1);

    pub const fn new(reliable: bool, latched: bool, depth: u16) -> Self {
        Self {
            reliable,
            latched,
            depth,
        }
    }

    fn channel(&self) -> Channel {
        if self.reliable {
            Channel::Reliable
        } else {
            Channel::BestEffort
        }
    }
}

#[derive(Clone, Debug)]
pub struct Config {
    pub rank: PeerId,
    /// The founding members, including this rank. Empty for a node that joins
    /// an existing group.
    pub initial: Vec<PeerId>,
    pub keepalive_ms: u64,
    pub timeout_ms: u64,
    pub join_retry_ms: u64,
    pub max_frame: usize,
    pub max_message: usize,
    pub max_events: usize,
    pub max_peers: usize,
    /// Bytes of frames that wait to be sent; a frame beyond it is dropped.
    /// The sim-to-node capacity of ChROSBridge::SetChannelCapacity (default
    /// 128 MiB).
    pub out_capacity: usize,
    /// Bytes of received topic samples that wait to be taken; the oldest
    /// samples are dropped to make room. The node-to-sim capacity of
    /// ChROSBridge::SetChannelCapacity (default 32 MiB).
    pub in_capacity: usize,
}

impl Config {
    pub fn new(rank: PeerId, initial: Vec<PeerId>) -> Self {
        Self {
            rank,
            initial,
            keepalive_ms: 1000,
            timeout_ms: 5000,
            join_retry_ms: 100,
            max_frame: 16 * 1024,
            max_message: 1 << 20,
            max_events: 1024,
            max_peers: 256,
            out_capacity: 128 << 20,
            in_capacity: 32 << 20,
        }
    }
}

/// The result of one round: the packet of every participant in rank order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Round {
    pub index: u64,
    pub packets: Vec<(PeerId, Vec<u8>)>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TopicSample {
    pub from: PeerId,
    pub topic: String,
    pub type_name: String,
    pub qos: Qos,
    pub bytes: Vec<u8>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Event {
    /// A peer is connected and greeted this node.
    PeerJoined(PeerId),
    PeerLeft(PeerId),
    /// This node became a member (after a join).
    Admitted,
    Message {
        from: PeerId,
        bytes: Vec<u8>,
    },
    Topic(TopicSample),
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Transmit {
    pub to: PeerId,
    pub channel: Channel,
    pub bytes: Vec<u8>,
}

#[derive(Debug, Default)]
struct Peer {
    hello: bool,
    last_heard: u64,
    last_sent: u64,
    rx: BTreeMap<u64, Vec<u8>>,
    subs: BTreeSet<String>,
}

#[derive(Debug)]
struct Current {
    index: u64,
    expected: BTreeSet<PeerId>,
    got: BTreeMap<PeerId, Vec<u8>>,
}

#[derive(Debug)]
struct PendingJoin {
    peer: PeerId,
    reserve: u64,
    since: u64,
}

#[derive(Clone, Copy, Debug)]
enum Reply {
    Welcome(u64),
    Busy,
    NotMember,
}

#[derive(Debug, Default)]
struct Joining {
    asked: BTreeSet<PeerId>,
    replies: BTreeMap<PeerId, Reply>,
    retry_at: Option<u64>,
    started: u64,
}

pub struct Node {
    cfg: Config,
    now: u64,
    admitted: bool,
    next_round: u64,
    view: BTreeMap<PeerId, u64>,
    peers: BTreeMap<PeerId, Peer>,
    current: Option<Current>,
    done: VecDeque<Round>,
    pending_join: Option<PendingJoin>,
    want_join: bool,
    joining: Option<Joining>,
    out: VecDeque<Transmit>,
    events: VecDeque<Event>,
    closes: VecDeque<PeerId>,
    splitter: Splitter,
    joiner: Joiner,
    subs: BTreeMap<String, u16>,
    latched: BTreeMap<String, (String, Qos, Vec<u8>)>,
    dropped: u64,
    /// Bytes of the frames in `out`.
    out_bytes: usize,
    /// Bytes of the topic samples in `events`.
    in_bytes: usize,
}

/// The bytes of an event that count against [Config::in_capacity].
fn sample_bytes(event: &Event) -> usize {
    match event {
        Event::Topic(s) => s.bytes.len(),
        _ => 0,
    }
}

fn is_topic_name(name: &str) -> bool {
    !name.is_empty() && name.len() <= 1024
}

impl Node {
    /// `None` for a configuration that cannot work: a frame limit below 64
    /// bytes, a founder list that lacks this rank or repeats a rank, or more
    /// peers than `max_peers`.
    pub fn new(cfg: Config) -> Option<Self> {
        let founders: BTreeSet<_> = cfg.initial.iter().copied().collect();
        if cfg.max_frame < 64
            || cfg.max_message < cfg.max_frame
            || founders.len() != cfg.initial.len()
            || founders.len() > cfg.max_peers
            || (!founders.is_empty() && !founders.contains(&cfg.rank))
        {
            return None;
        }
        let admitted = !founders.is_empty();
        let view = founders
            .into_iter()
            .filter(|p| *p != cfg.rank)
            .map(|p| (p, 0))
            .collect();
        Some(Self {
            joiner: Joiner::new(8, cfg.max_message),
            cfg,
            now: 0,
            admitted,
            next_round: 0,
            view,
            peers: BTreeMap::new(),
            current: None,
            done: VecDeque::new(),
            pending_join: None,
            want_join: false,
            joining: None,
            out: VecDeque::new(),
            events: VecDeque::new(),
            closes: VecDeque::new(),
            splitter: Splitter::default(),
            subs: BTreeMap::new(),
            latched: BTreeMap::new(),
            dropped: 0,
            out_bytes: 0,
            in_bytes: 0,
        })
    }

    pub fn rank(&self) -> PeerId {
        self.cfg.rank
    }

    pub fn admitted(&self) -> bool {
        self.admitted
    }

    /// Peers that are connected and greeted this node.
    pub fn peers(&self) -> Vec<PeerId> {
        self.peers
            .iter()
            .filter(|(_, p)| p.hello)
            .map(|(id, _)| *id)
            .collect()
    }

    /// The members of the group, including this node.
    pub fn members(&self) -> Vec<PeerId> {
        let mut all: BTreeSet<_> = self.view.keys().copied().collect();
        if self.admitted {
            all.insert(self.cfg.rank);
        }
        all.into_iter().collect()
    }

    /// Events and frames dropped because a queue was full, and frames above
    /// the message limit (ChROSBridge::GetDroppedOutboundCount).
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// ChROSBridge::SetChannelCapacity: the bytes of frames that may wait to
    /// be sent (`sim_to_node`) and of topic samples that may wait to be taken
    /// (`node_to_sim`). Unlike the shared-memory rings of C++, the limits may
    /// change at any time. `Err(NetError::TooLarge)` and no change when a
    /// limit is below one frame or below the bytes that wait now.
    pub fn set_channel_capacity(
        &mut self,
        sim_to_node: usize,
        node_to_sim: usize,
    ) -> Result<(), NetError> {
        if sim_to_node < self.cfg.max_frame
            || node_to_sim < self.cfg.max_frame
            || sim_to_node < self.out_bytes
            || node_to_sim < self.in_bytes
        {
            return Err(NetError::TooLarge);
        }
        self.cfg.out_capacity = sim_to_node;
        self.cfg.in_capacity = node_to_sim;
        Ok(())
    }

    /// The limits of [Self::set_channel_capacity]: (sim to node, node to sim).
    pub fn channel_capacity(&self) -> (usize, usize) {
        (self.cfg.out_capacity, self.cfg.in_capacity)
    }

    fn remove_event(&mut self, index: usize) -> Option<Event> {
        let event = self.events.remove(index)?;
        self.in_bytes -= sample_bytes(&event);
        Some(event)
    }

    fn push_event(&mut self, event: Event) {
        let size = sample_bytes(&event);
        if size > self.cfg.in_capacity {
            self.dropped += 1;
            return;
        }
        // Room for the bytes of a sample: drop the oldest samples.
        while self.in_bytes + size > self.cfg.in_capacity {
            let Some(oldest) = self
                .events
                .iter()
                .position(|e| matches!(e, Event::Topic(_)))
            else {
                break;
            };
            self.remove_event(oldest);
            self.dropped += 1;
        }
        if self.events.len() >= self.cfg.max_events {
            let oldest_topic = self
                .events
                .iter()
                .position(|e| matches!(e, Event::Topic(_)))
                .unwrap_or(0);
            self.remove_event(oldest_topic);
            self.dropped += 1;
        }
        self.in_bytes += size;
        self.events.push_back(event);
    }

    fn queue(&mut self, to: PeerId, channel: Channel, frame: Vec<u8>) {
        let Some(peer) = self.peers.get_mut(&to) else {
            return;
        };
        peer.last_sent = self.now;
        // A frame beyond max_message cannot be joined again: refuse it here.
        if frame.len() > self.cfg.max_message {
            self.dropped += 1;
            return;
        }
        if let Some(parts) = self.splitter.split(frame, self.cfg.max_frame) {
            // The outbound channel is full: drop the whole frame, as the C++
            // bridge drops a message that its ring cannot take.
            let size: usize = parts.iter().map(Vec::len).sum();
            if self.out_bytes + size > self.cfg.out_capacity {
                self.dropped += 1;
                return;
            }
            self.out_bytes += size;
            for bytes in parts {
                self.out.push_back(Transmit { to, channel, bytes });
            }
        }
    }

    fn greeted(&self) -> Vec<PeerId> {
        self.peers()
    }

    /// The link to `peer` is up. Both sides send a greeting.
    pub fn peer_up(&mut self, peer: PeerId, now: u64) {
        self.now = now;
        if peer == self.cfg.rank
            || self.peers.contains_key(&peer)
            || self.peers.len() >= self.cfg.max_peers
        {
            return;
        }
        self.peers.insert(
            peer,
            Peer {
                last_heard: now,
                ..Peer::default()
            },
        );
        let mut hello = vec![HELLO, VERSION];
        hello.extend(self.cfg.rank.to_le_bytes());
        self.queue(peer, Channel::Reliable, hello);
    }

    /// The link to `peer` is down.
    pub fn peer_down(&mut self, peer: PeerId, now: u64) {
        self.now = now;
        let Some(state) = self.peers.remove(&peer) else {
            return;
        };
        self.joiner.drop_peer(peer);
        self.view.remove(&peer);
        if state.hello {
            self.push_event(Event::PeerLeft(peer));
        }
        if self.pending_join.as_ref().is_some_and(|p| p.peer == peer) {
            self.pending_join = None;
        }
        if let Some(joining) = &mut self.joining {
            joining.asked.remove(&peer);
            joining.replies.remove(&peer);
        }
        if let Some(current) = &mut self.current {
            current.expected.remove(&peer);
        }
        self.progress();
        self.try_commit();
    }

    /// Ask to become a member. Call it when the links to all existing peers
    /// are up. It is not needed for a founder.
    pub fn join(&mut self) {
        if !self.admitted {
            self.want_join = true;
        }
    }

    fn try_join(&mut self) {
        if !self.want_join || self.joining.is_some() {
            return;
        }
        let greeted = self.greeted();
        if greeted.is_empty() || greeted.len() != self.peers.len() {
            return;
        }
        let mut joining = Joining {
            started: self.now,
            ..Joining::default()
        };
        for peer in greeted {
            joining.asked.insert(peer);
            self.queue(peer, Channel::Reliable, vec![JOIN]);
        }
        self.joining = Some(joining);
    }

    fn try_commit(&mut self) {
        let Some(joining) = &self.joining else {
            return;
        };
        if joining.asked.is_empty() || joining.replies.len() != joining.asked.len() {
            return;
        }
        let welcomes: Vec<(PeerId, u64)> = joining
            .replies
            .iter()
            .filter_map(|(p, r)| match r {
                Reply::Welcome(round) => Some((*p, *round)),
                _ => None,
            })
            .collect();
        let refused = welcomes.len() != joining.replies.len();
        if refused {
            // A member is busy or is not a member: release the members that
            // agreed and ask again later.
            for (peer, _) in &welcomes {
                self.queue(*peer, Channel::Reliable, vec![CANCEL]);
            }
            let retry = self.now + self.cfg.join_retry_ms;
            self.joining = Some(Joining {
                retry_at: Some(retry),
                started: self.now,
                ..Joining::default()
            });
            return;
        }
        let from = welcomes.iter().map(|(_, r)| *r).max().unwrap_or(0);
        for (peer, _) in &welcomes {
            let mut commit = vec![COMMIT];
            commit.extend(from.to_le_bytes());
            self.queue(*peer, Channel::Reliable, commit);
            self.view.insert(*peer, 0);
        }
        self.next_round = from;
        self.admitted = true;
        self.want_join = false;
        self.joining = None;
        self.push_event(Event::Admitted);
    }

    /// Process one frame that arrived from `from`.
    pub fn handle(&mut self, from: PeerId, bytes: &[u8], now: u64) -> Result<(), NetError> {
        self.now = now;
        let peer = self.peers.get_mut(&from).ok_or(NetError::UnknownPeer)?;
        peer.last_heard = now;
        match bytes.first().ok_or(NetError::Frame)? {
            &FRAGMENT => match self.joiner.push(from, bytes, now)? {
                Some(frame) => self.dispatch(from, &frame),
                None => Ok(()),
            },
            _ => self.dispatch(from, bytes),
        }
    }

    fn dispatch(&mut self, from: PeerId, frame: &[u8]) -> Result<(), NetError> {
        let greeted = self.peers.get(&from).is_some_and(|p| p.hello);
        let kind = *frame.first().ok_or(NetError::Frame)?;
        if kind != HELLO && !greeted {
            return Err(NetError::Protocol);
        }
        match kind {
            HELLO => self.on_hello(from, frame),
            PING => Ok(()),
            DATA => {
                self.push_event(Event::Message {
                    from,
                    bytes: frame[1..].to_vec(),
                });
                Ok(())
            }
            ROUND => self.on_round(from, frame),
            JOIN => {
                self.on_join(from);
                Ok(())
            }
            WELCOME => self.on_reply(
                from,
                Reply::Welcome(u64_at(frame, 1).ok_or(NetError::Frame)?),
            ),
            BUSY => self.on_reply(from, Reply::Busy),
            NOT_MEMBER => self.on_reply(from, Reply::NotMember),
            COMMIT => self.on_commit(from, u64_at(frame, 1).ok_or(NetError::Frame)?),
            CANCEL => {
                if self.pending_join.as_ref().is_some_and(|p| p.peer == from) {
                    self.pending_join = None;
                }
                Ok(())
            }
            SUBSCRIBE => self.on_subscribe(from, frame),
            UNSUBSCRIBE => {
                let topic = std::str::from_utf8(&frame[1..]).map_err(|_| NetError::Frame)?;
                if let Some(peer) = self.peers.get_mut(&from) {
                    peer.subs.remove(topic);
                }
                Ok(())
            }
            TOPIC => self.on_topic(from, frame),
            _ => Err(NetError::Frame),
        }
    }

    fn on_hello(&mut self, from: PeerId, frame: &[u8]) -> Result<(), NetError> {
        if frame.get(1) != Some(&VERSION) || u32_at(frame, 2) != Some(from) {
            return Err(NetError::Protocol);
        }
        let first = !self.peers.get(&from).is_some_and(|p| p.hello);
        if let Some(peer) = self.peers.get_mut(&from) {
            peer.hello = true;
        }
        if first {
            self.push_event(Event::PeerJoined(from));
            let topics: Vec<(String, u16)> =
                self.subs.iter().map(|(t, d)| (t.clone(), *d)).collect();
            for (topic, _) in topics {
                self.send_subscribe(from, &topic);
            }
            self.try_join();
        }
        Ok(())
    }

    fn on_join(&mut self, from: PeerId) {
        if !self.admitted {
            self.queue(from, Channel::Reliable, vec![NOT_MEMBER]);
            return;
        }
        match &self.pending_join {
            Some(p) if p.peer == from => {
                let mut welcome = vec![WELCOME];
                welcome.extend(p.reserve.to_le_bytes());
                self.queue(from, Channel::Reliable, welcome);
            }
            Some(_) => self.queue(from, Channel::Reliable, vec![BUSY]),
            None if self.view.contains_key(&from) => {
                self.queue(from, Channel::Reliable, vec![BUSY])
            }
            None => {
                let reserve = self.next_round;
                self.pending_join = Some(PendingJoin {
                    peer: from,
                    reserve,
                    since: self.now,
                });
                let mut welcome = vec![WELCOME];
                welcome.extend(reserve.to_le_bytes());
                self.queue(from, Channel::Reliable, welcome);
            }
        }
    }

    fn on_reply(&mut self, from: PeerId, reply: Reply) -> Result<(), NetError> {
        let joining = self.joining.as_mut().ok_or(NetError::Protocol)?;
        if !joining.asked.contains(&from) {
            return Err(NetError::Protocol);
        }
        joining.replies.insert(from, reply);
        self.try_commit();
        Ok(())
    }

    fn on_commit(&mut self, from: PeerId, first_round: u64) -> Result<(), NetError> {
        let pending = self.pending_join.take().ok_or(NetError::Protocol)?;
        if pending.peer != from || first_round < pending.reserve {
            self.pending_join = Some(pending);
            return Err(NetError::Protocol);
        }
        self.view.insert(from, first_round);
        Ok(())
    }

    fn on_round(&mut self, from: PeerId, frame: &[u8]) -> Result<(), NetError> {
        let round = u64_at(frame, 1).ok_or(NetError::Frame)?;
        if !self.admitted {
            return Ok(());
        }
        let floor = self.current.as_ref().map_or(self.next_round, |c| c.index);
        let peer = self.peers.get_mut(&from).ok_or(NetError::UnknownPeer)?;
        // A peer is at most one round ahead of a node that waits for it.
        if round + 1 < floor || round > self.next_round + 1 || peer.rx.len() >= 3 {
            return Err(NetError::Protocol);
        }
        peer.rx.insert(round, frame[9..].to_vec());
        self.progress();
        Ok(())
    }

    fn on_subscribe(&mut self, from: PeerId, frame: &[u8]) -> Result<(), NetError> {
        let topic = std::str::from_utf8(&frame[1..]).map_err(|_| NetError::Frame)?;
        if !is_topic_name(topic) {
            return Err(NetError::Frame);
        }
        if let Some(peer) = self.peers.get_mut(&from) {
            peer.subs.insert(topic.to_owned());
        }
        if let Some((type_name, qos, bytes)) = self.latched.get(topic).cloned() {
            let frame = topic_frame(topic, &type_name, qos, &bytes);
            self.queue(from, qos.channel(), frame);
        }
        Ok(())
    }

    fn on_topic(&mut self, from: PeerId, frame: &[u8]) -> Result<(), NetError> {
        let flags = *frame.get(1).ok_or(NetError::Frame)?;
        let depth = u16_at(frame, 2).ok_or(NetError::Frame)?;
        let topic_len = usize::from(u16_at(frame, 4).ok_or(NetError::Frame)?);
        let topic = std::str::from_utf8(frame.get(6..6 + topic_len).ok_or(NetError::Frame)?)
            .map_err(|_| NetError::Frame)?;
        let at = 6 + topic_len;
        let type_len = usize::from(u16_at(frame, at).ok_or(NetError::Frame)?);
        let type_name = std::str::from_utf8(
            frame
                .get(at + 2..at + 2 + type_len)
                .ok_or(NetError::Frame)?,
        )
        .map_err(|_| NetError::Frame)?;
        let bytes = frame[at + 2 + type_len..].to_vec();
        let Some(&keep) = self.subs.get(topic) else {
            return Ok(());
        };
        let sample = TopicSample {
            from,
            topic: topic.to_owned(),
            type_name: type_name.to_owned(),
            qos: Qos::new(flags & 1 != 0, flags & 2 != 0, depth),
            bytes,
        };
        // KEEP_LAST: the subscriber queue of a topic holds at most `keep` samples.
        let same = |e: &Event| matches!(e, Event::Topic(s) if s.topic == sample.topic);
        while self.events.iter().filter(|e| same(e)).count() >= usize::from(keep.max(1)) {
            if let Some(oldest) = self.events.iter().position(same) {
                self.remove_event(oldest);
                self.dropped += 1;
            }
        }
        self.push_event(Event::Topic(sample));
        Ok(())
    }

    fn send_subscribe(&mut self, to: PeerId, topic: &str) {
        let mut frame = vec![SUBSCRIBE];
        frame.extend(topic.as_bytes());
        self.queue(to, Channel::Reliable, frame);
    }

    /// Advance the clock: keepalive pings, timeouts, join retries.
    pub fn tick(&mut self, now: u64) {
        self.now = now;
        self.joiner.expire(now, self.cfg.timeout_ms);
        let mut silent = Vec::new();
        let mut ping = Vec::new();
        for (id, peer) in &self.peers {
            if peer.hello && now.saturating_sub(peer.last_heard) > self.cfg.timeout_ms {
                silent.push(*id);
            } else if now.saturating_sub(peer.last_sent) >= self.cfg.keepalive_ms {
                ping.push(*id);
            }
        }
        for id in silent {
            self.peer_down(id, now);
            self.closes.push_back(id);
        }
        for id in ping {
            self.queue(id, Channel::Reliable, vec![PING]);
        }
        if self
            .pending_join
            .as_ref()
            .is_some_and(|p| now.saturating_sub(p.since) > self.cfg.timeout_ms)
        {
            self.pending_join = None;
        }
        let retry = self.joining.as_ref().is_some_and(|j| match j.retry_at {
            Some(at) => now >= at,
            None => now.saturating_sub(j.started) > self.cfg.timeout_ms,
        });
        if retry {
            self.joining = None;
            self.try_join();
        }
    }

    pub fn poll_transmit(&mut self) -> Option<Transmit> {
        let t = self.out.pop_front()?;
        self.out_bytes -= t.bytes.len();
        Some(t)
    }

    /// A peer that the node removed (a timeout): the link should end its connection.
    pub fn poll_close(&mut self) -> Option<PeerId> {
        self.closes.pop_front()
    }

    pub fn poll_event(&mut self) -> Option<Event> {
        self.remove_event(0)
    }

    /// One reliable, ordered message to a connected peer.
    pub fn send(&mut self, to: PeerId, bytes: &[u8]) -> Result<(), NetError> {
        if !self.peers.get(&to).is_some_and(|p| p.hello) {
            return Err(NetError::UnknownPeer);
        }
        if bytes.len() >= self.cfg.max_message {
            return Err(NetError::TooLarge);
        }
        let mut frame = vec![DATA];
        frame.extend(bytes);
        self.queue(to, Channel::Reliable, frame);
        Ok(())
    }

    /// The same message to every connected peer. Returns the peer count.
    pub fn broadcast(&mut self, bytes: &[u8]) -> Result<usize, NetError> {
        let peers = self.greeted();
        for peer in &peers {
            self.send(*peer, bytes)?;
        }
        Ok(peers.len())
    }

    /// Start a round with this node's packet. It completes when all
    /// participants have sent theirs ([Self::poll_round]).
    pub fn start_round(&mut self, payload: &[u8]) -> Result<u64, NetError> {
        if !self.admitted {
            return Err(NetError::NotAdmitted);
        }
        if self.current.is_some() || self.done.len() >= 2 {
            return Err(NetError::Busy);
        }
        if self.pending_join.is_some() {
            return Err(NetError::Joining);
        }
        if payload.len() + 9 > self.cfg.max_message {
            return Err(NetError::TooLarge);
        }
        let index = self.next_round;
        let mut expected = BTreeSet::new();
        for (peer, first) in &self.view {
            if *first > index {
                continue;
            }
            if !self.peers.get(peer).is_some_and(|p| p.hello) {
                return Err(NetError::NotReady);
            }
            expected.insert(*peer);
        }
        let mut frame = vec![ROUND];
        frame.extend(index.to_le_bytes());
        frame.extend(payload);
        for peer in &expected {
            self.queue(*peer, Channel::Reliable, frame.clone());
        }
        self.next_round += 1;
        self.current = Some(Current {
            index,
            expected,
            got: BTreeMap::from([(self.cfg.rank, payload.to_vec())]),
        });
        self.progress();
        Ok(index)
    }

    fn progress(&mut self) {
        let Some(current) = &mut self.current else {
            return;
        };
        for peer in current.expected.clone() {
            if current.got.contains_key(&peer) {
                continue;
            }
            if let Some(state) = self.peers.get_mut(&peer) {
                state.rx.retain(|r, _| *r >= current.index);
                if let Some(payload) = state.rx.remove(&current.index) {
                    current.got.insert(peer, payload);
                }
            }
        }
        if current.expected.iter().all(|p| current.got.contains_key(p)) {
            let finished = self.current.take();
            if let Some(c) = finished {
                self.done.push_back(Round {
                    index: c.index,
                    packets: c.got.into_iter().collect(),
                });
            }
        }
    }

    /// The oldest finished round.
    pub fn poll_round(&mut self) -> Option<Round> {
        self.done.pop_front()
    }

    /// Publish a sample to the peers that subscribed. Returns their count.
    /// A latched topic keeps the sample for later subscribers.
    pub fn publish(
        &mut self,
        topic: &str,
        type_name: &str,
        qos: Qos,
        bytes: &[u8],
    ) -> Result<usize, NetError> {
        if !is_topic_name(topic) || type_name.len() > 1024 {
            return Err(NetError::Frame);
        }
        if bytes.len() + topic.len() + type_name.len() + 8 > self.cfg.max_message {
            return Err(NetError::TooLarge);
        }
        if qos.latched {
            self.latched.insert(
                topic.to_owned(),
                (type_name.to_owned(), qos, bytes.to_vec()),
            );
        }
        let frame = topic_frame(topic, type_name, qos, bytes);
        let targets: Vec<PeerId> = self
            .peers
            .iter()
            .filter(|(_, p)| p.hello && p.subs.contains(topic))
            .map(|(id, _)| *id)
            .collect();
        for peer in &targets {
            self.queue(*peer, qos.channel(), frame.clone());
        }
        Ok(targets.len())
    }

    /// Remove the received topic samples whose topic `wanted` accepts, in
    /// arrival order. Every other event stays queued in its order.
    pub fn take_samples(&mut self, wanted: impl Fn(&str) -> bool) -> Vec<TopicSample> {
        let mut taken = Vec::new();
        let mut kept = VecDeque::with_capacity(self.events.len());
        for event in self.events.drain(..) {
            match event {
                Event::Topic(sample) if wanted(&sample.topic) => {
                    self.in_bytes -= sample.bytes.len();
                    taken.push(sample);
                }
                other => kept.push_back(other),
            }
        }
        self.events = kept;
        taken
    }

    /// ChROSPublisher::GetSubscriptionCount.
    pub fn subscriber_count(&self, topic: &str) -> usize {
        self.peers
            .values()
            .filter(|p| p.hello && p.subs.contains(topic))
            .count()
    }

    pub fn subscribe(&mut self, topic: &str, depth: u16) -> Result<(), NetError> {
        if !is_topic_name(topic) || self.subs.len() >= 1024 {
            return Err(NetError::Frame);
        }
        if self.subs.insert(topic.to_owned(), depth).is_none() {
            for peer in self.greeted() {
                self.send_subscribe(peer, topic);
            }
        }
        Ok(())
    }

    pub fn unsubscribe(&mut self, topic: &str) {
        if self.subs.remove(topic).is_some() {
            let mut frame = vec![UNSUBSCRIBE];
            frame.extend(topic.as_bytes());
            for peer in self.greeted() {
                self.queue(peer, Channel::Reliable, frame.clone());
            }
        }
    }
}

fn topic_frame(topic: &str, type_name: &str, qos: Qos, bytes: &[u8]) -> Vec<u8> {
    let mut frame = vec![TOPIC, u8::from(qos.reliable) | (u8::from(qos.latched) << 1)];
    frame.extend(qos.depth.to_le_bytes());
    frame.extend((topic.len() as u16).to_le_bytes());
    frame.extend(topic.as_bytes());
    frame.extend((type_name.len() as u16).to_le_bytes());
    frame.extend(type_name.as_bytes());
    frame.extend(bytes);
    frame
}
