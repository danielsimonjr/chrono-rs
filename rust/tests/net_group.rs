//! The group protocol of chrono_rs::net with no input or output (a hand-driven
//! network of nodes), and with threads over a LocalHub. These are the rules of
//! SynMPICommunicator (all-gather, barrier), SynDDSCommunicator (founders,
//! discovery) and ChROSBridge (topics, quality of service) in one place.
use chrono_rs::net::*;
use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

struct Net {
    nodes: BTreeMap<PeerId, Node>,
    now: u64,
    cut: BTreeSet<(PeerId, PeerId)>,
    channels: Vec<(PeerId, PeerId, Channel, usize)>,
    errors: Vec<(PeerId, NetError)>,
}

impl Net {
    fn new(ranks: &[PeerId], founders: &[PeerId]) -> Self {
        let nodes = ranks
            .iter()
            .map(|&r| {
                let initial = if founders.contains(&r) {
                    founders.to_vec()
                } else {
                    vec![]
                };
                (r, Node::new(Config::new(r, initial)).unwrap())
            })
            .collect();
        Self {
            nodes,
            now: 0,
            cut: BTreeSet::new(),
            channels: Vec::new(),
            errors: Vec::new(),
        }
    }

    fn connect(&mut self, a: PeerId, b: PeerId) {
        let now = self.now;
        self.nodes.get_mut(&a).unwrap().peer_up(b, now);
        self.nodes.get_mut(&b).unwrap().peer_up(a, now);
    }

    fn connect_all(&mut self) {
        let ids: Vec<_> = self.nodes.keys().copied().collect();
        for (i, &a) in ids.iter().enumerate() {
            for &b in &ids[i + 1..] {
                self.connect(a, b);
            }
        }
    }

    // Deliver frames until no node has anything left to send.
    fn pump(&mut self) {
        loop {
            let mut batch = Vec::new();
            for (&id, node) in self.nodes.iter_mut() {
                while let Some(t) = node.poll_transmit() {
                    batch.push((id, t));
                }
            }
            if batch.is_empty() {
                return;
            }
            for (from, t) in batch {
                self.channels.push((from, t.to, t.channel, t.bytes.len()));
                if self.cut.contains(&(from, t.to)) {
                    continue;
                }
                let now = self.now;
                if let Some(dst) = self.nodes.get_mut(&t.to) {
                    if let Err(e) = dst.handle(from, &t.bytes, now) {
                        self.errors.push((t.to, e));
                    }
                }
            }
        }
    }

    fn node(&mut self, id: PeerId) -> &mut Node {
        self.nodes.get_mut(&id).unwrap()
    }

    fn tick(&mut self, now: u64) {
        self.now = now;
        for node in self.nodes.values_mut() {
            node.tick(now);
        }
        self.pump();
    }

    fn leave(&mut self, id: PeerId) {
        self.nodes.remove(&id);
        let now = self.now;
        for node in self.nodes.values_mut() {
            node.peer_down(id, now);
        }
        self.pump();
    }

    fn events(&mut self, id: PeerId) -> Vec<Event> {
        let node = self.node(id);
        std::iter::from_fn(|| node.poll_event()).collect()
    }
}

fn packets(round: &Round) -> Vec<(PeerId, Vec<u8>)> {
    round.packets.clone()
}

#[test]
fn all_gather_gives_every_member_all_packets_in_rank_order() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1, 2]);
    net.connect_all();
    net.pump();
    for round in 0..5u64 {
        for rank in [2, 0, 1] {
            let index = net
                .node(rank)
                .start_round(&[rank as u8, round as u8])
                .unwrap();
            assert_eq!(index, round);
        }
        net.pump();
        let first = net.node(0).poll_round().unwrap();
        assert_eq!(first.index, round);
        let expected: Vec<_> = (0..3u32).map(|r| (r, vec![r as u8, round as u8])).collect();
        assert_eq!(packets(&first), expected);
        for rank in [1, 2] {
            assert_eq!(net.node(rank).poll_round().unwrap(), first);
        }
    }
    assert!(net.errors.is_empty());
}

#[test]
fn rounds_wait_for_the_founders_and_for_each_other() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1, 2]);
    net.connect(0, 1);
    net.pump();
    assert_eq!(net.node(0).start_round(b"a"), Err(NetError::NotReady));
    net.connect(0, 2);
    net.connect(1, 2);
    net.pump();
    net.node(0).start_round(b"a").unwrap();
    assert_eq!(net.node(0).start_round(b"b"), Err(NetError::Busy));
    net.pump();
    assert!(net.node(0).poll_round().is_none());
    net.node(1).start_round(b"b").unwrap();
    net.pump();
    assert!(net.node(0).poll_round().is_none());
    net.node(2).start_round(b"").unwrap();
    net.pump();
    let round = net.node(0).poll_round().unwrap();
    assert_eq!(
        packets(&round),
        vec![(0, b"a".to_vec()), (1, b"b".to_vec()), (2, vec![])]
    );
}

#[test]
fn a_late_joiner_takes_part_from_the_next_round_that_nobody_started() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1]);
    net.connect(0, 1);
    net.pump();
    for round in 0..2u8 {
        net.node(0).start_round(&[0, round]).unwrap();
        net.node(1).start_round(&[1, round]).unwrap();
        net.pump();
        assert_eq!(net.node(0).poll_round().unwrap().packets.len(), 2);
        net.node(1).poll_round().unwrap();
    }
    // Node 0 starts round 2 and waits for node 1 while node 2 joins.
    net.node(0).start_round(&[0, 2]).unwrap();
    net.connect(2, 0);
    net.connect(2, 1);
    net.node(2).join();
    net.pump();
    assert!(net.node(2).admitted());
    assert!(net.events(2).contains(&Event::Admitted));
    assert_eq!(net.node(0).members(), vec![0, 1, 2]);
    // Round 2 was started before node 2 joined: it stays a round of two.
    net.node(1).start_round(&[1, 2]).unwrap();
    net.pump();
    assert_eq!(net.node(0).poll_round().unwrap().packets.len(), 2);
    net.node(1).poll_round().unwrap();
    // From round 3 on all three take part.
    for rank in [0, 1, 2] {
        assert_eq!(net.node(rank).start_round(&[rank as u8, 3]).unwrap(), 3);
    }
    net.pump();
    let first = net.node(0).poll_round().unwrap();
    assert_eq!(first.packets.len(), 3);
    assert_eq!(net.node(1).poll_round().unwrap(), first);
    assert_eq!(net.node(2).poll_round().unwrap(), first);
    assert!(net.errors.is_empty(), "{:?}", net.errors);
}

#[test]
fn a_member_pauses_while_it_admits_a_joiner() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1]);
    net.connect(0, 1);
    net.connect(0, 2);
    net.pump();
    // The JOIN frame of node 2 reaches node 0, and the commit never follows.
    net.node(0).handle(2, &[5], 0).unwrap();
    assert_eq!(net.node(0).start_round(b"x"), Err(NetError::Joining));
    let welcome = net.node(0).poll_transmit().unwrap();
    assert_eq!((welcome.to, welcome.bytes[0]), (2, 6));
    // The joiner disconnects: the member goes on.
    net.leave(2);
    assert!(net.node(0).start_round(b"x").is_ok());
    // A joiner that falls silent is dropped after the timeout.
    let mut net = Net::new(&[0, 1, 2], &[0, 1]);
    net.connect(0, 1);
    net.connect(0, 2);
    net.pump();
    net.node(0).handle(2, &[5], 0).unwrap();
    assert_eq!(net.node(0).start_round(b"x"), Err(NetError::Joining));
    net.node(0).tick(5001);
    assert!(net.node(0).start_round(b"x").is_ok());
}

#[test]
fn a_leaving_peer_ends_the_wait_of_a_running_round() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1, 2]);
    net.connect_all();
    net.pump();
    net.node(0).start_round(b"a").unwrap();
    net.node(1).start_round(b"b").unwrap();
    net.pump();
    assert!(net.node(0).poll_round().is_none());
    net.leave(2);
    let round = net.node(0).poll_round().unwrap();
    assert_eq!(
        packets(&round),
        vec![(0, b"a".to_vec()), (1, b"b".to_vec())]
    );
    assert!(net.events(0).contains(&Event::PeerLeft(2)));
    // The next round has two members.
    net.node(0).start_round(b"c").unwrap();
    net.node(1).start_round(b"d").unwrap();
    net.pump();
    assert_eq!(net.node(1).poll_round().unwrap().packets.len(), 2);
    net.node(1).poll_round();
}

#[test]
fn keepalive_pings_a_quiet_peer_and_a_silent_peer_times_out() {
    let mut net = Net::new(&[0, 1], &[0, 1]);
    net.connect_all();
    net.pump();
    let before = net.channels.len();
    net.tick(1000);
    assert!(
        net.channels.len() > before,
        "a ping goes out after the keepalive time"
    );
    assert!(net.events(0).iter().all(|e| *e != Event::PeerLeft(1)));
    // Node 1 stops answering: nothing from node 1 reaches node 0 any more.
    net.cut.insert((1, 0));
    net.tick(2000);
    net.tick(5999);
    assert!(net.node(0).peers().contains(&1));
    net.tick(7001);
    assert!(net.node(0).peers().is_empty());
    assert!(net.events(0).contains(&Event::PeerLeft(1)));
    assert_eq!(net.node(0).poll_close(), Some(1));
}

#[test]
fn large_messages_are_split_and_joined_again() {
    let mut net = Net::new(&[0, 1], &[0, 1]);
    net.connect_all();
    net.pump();
    let big: Vec<u8> = (0..200_000u32).map(|i| (i % 251) as u8).collect();
    net.node(0).start_round(&big).unwrap();
    net.node(1).start_round(b"s").unwrap();
    let mut sizes = Vec::new();
    for _ in 0..2 {
        // Collect the frame sizes that leave node 0.
        let before = net.channels.len();
        net.pump();
        sizes.extend(net.channels[before..].iter().map(|c| c.3));
    }
    assert!(sizes.iter().all(|&n| n <= 16 * 1024));
    let round = net.node(1).poll_round().unwrap();
    assert_eq!(round.packets[0].1, big);
    assert_eq!(net.node(0).poll_round().unwrap(), round);
    let huge = vec![0u8; 2 << 20];
    assert_eq!(net.node(0).start_round(&huge), Err(NetError::TooLarge));
    assert_eq!(net.node(0).send(1, &huge), Err(NetError::TooLarge));
}

#[test]
fn topics_follow_the_quality_of_service() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1, 2]);
    net.connect_all();
    net.pump();
    // No subscriber yet: nothing is sent.
    assert_eq!(
        net.node(0)
            .publish("/clock", "rosgraph_msgs/msg/Clock", Qos::CLOCK, b"t0")
            .unwrap(),
        0
    );
    net.node(1).subscribe("/clock", 1).unwrap();
    net.node(1).subscribe("/scan", 2).unwrap();
    net.pump();
    assert_eq!(net.node(0).subscriber_count("/clock"), 1);
    let before = net.channels.len();
    for i in 0..5u8 {
        net.node(0)
            .publish("/scan", "sensor_msgs/msg/LaserScan", Qos::SENSOR_DATA, &[i])
            .unwrap();
    }
    net.node(0)
        .publish("/clock", "rosgraph_msgs/msg/Clock", Qos::CLOCK, b"t1")
        .unwrap();
    net.pump();
    // Sensor data and the clock are best effort.
    assert!(net.channels[before..]
        .iter()
        .all(|c| c.2 == Channel::BestEffort));
    let topics: Vec<_> = net
        .events(1)
        .into_iter()
        .filter_map(|e| match e {
            Event::Topic(s) => Some((s.topic, s.bytes, s.type_name)),
            _ => None,
        })
        .collect();
    // KEEP_LAST: depth 2 keeps the last two scans, depth 1 the last clock.
    assert_eq!(
        topics,
        vec![
            (
                "/scan".to_owned(),
                vec![3],
                "sensor_msgs/msg/LaserScan".to_owned()
            ),
            (
                "/scan".to_owned(),
                vec![4],
                "sensor_msgs/msg/LaserScan".to_owned()
            ),
            (
                "/clock".to_owned(),
                b"t1".to_vec(),
                "rosgraph_msgs/msg/Clock".to_owned()
            ),
        ]
    );
    // Node 2 did not subscribe.
    assert!(net.events(2).iter().all(|e| !matches!(e, Event::Topic(_))));
    // A latched sample reaches a subscriber that comes later, and it is reliable.
    net.node(0)
        .publish(
            "/robot_description",
            "std_msgs/msg/String",
            Qos::LATCHED,
            b"<robot/>",
        )
        .unwrap();
    net.node(2).subscribe("/robot_description", 1).unwrap();
    let before = net.channels.len();
    net.pump();
    assert!(net.channels[before..]
        .iter()
        .any(|c| c.2 == Channel::Reliable));
    let got = net.events(2).into_iter().find_map(|e| match e {
        Event::Topic(s) => Some(s),
        _ => None,
    });
    assert_eq!(got.unwrap().bytes, b"<robot/>");
    net.node(2).unsubscribe("/robot_description");
    net.pump();
    assert_eq!(net.node(0).subscriber_count("/robot_description"), 0);
}

#[test]
fn direct_messages_reach_one_peer_or_all() {
    let mut net = Net::new(&[0, 1, 2], &[0, 1, 2]);
    net.connect_all();
    net.pump();
    net.node(0).send(2, b"to two").unwrap();
    assert_eq!(net.node(0).broadcast(b"all").unwrap(), 2);
    assert_eq!(net.node(0).send(9, b"x"), Err(NetError::UnknownPeer));
    net.pump();
    let from_zero = |events: Vec<Event>| -> Vec<Vec<u8>> {
        events
            .into_iter()
            .filter_map(|e| match e {
                Event::Message { from: 0, bytes } => Some(bytes),
                _ => None,
            })
            .collect()
    };
    assert_eq!(
        from_zero(net.events(2)),
        vec![b"to two".to_vec(), b"all".to_vec()]
    );
    assert_eq!(from_zero(net.events(1)), vec![b"all".to_vec()]);
}

#[test]
fn bad_frames_are_refused_and_change_nothing() {
    let mut net = Net::new(&[0, 1], &[0, 1]);
    assert_eq!(
        net.node(0).handle(1, &[PING_KIND], 0),
        Err(NetError::UnknownPeer)
    );
    net.connect_all();
    // Before the greeting only the greeting is allowed.
    assert_eq!(
        net.node(0).handle(1, &[PING_KIND], 0),
        Err(NetError::Protocol)
    );
    let mut wrong = vec![1, 1];
    wrong.extend(7u32.to_le_bytes());
    assert_eq!(net.node(0).handle(1, &wrong, 0), Err(NetError::Protocol));
    assert_eq!(net.node(0).handle(1, &[], 0), Err(NetError::Frame));
    net.pump();
    assert_eq!(net.node(0).handle(1, &[99], 0), Err(NetError::Frame));
    // A round far ahead of this node.
    let mut far = vec![4];
    far.extend(50u64.to_le_bytes());
    assert_eq!(net.node(0).handle(1, &far, 0), Err(NetError::Protocol));
    // Damaged fragments.
    assert_eq!(
        net.node(0).handle(1, &[12, 0, 0, 0, 0, 5, 0, 2, 0, 1], 0),
        Err(NetError::Frame)
    );
    assert_eq!(
        net.node(0).handle(1, &[12, 0, 0, 0], 0),
        Err(NetError::Frame)
    );
    net.node(0).start_round(b"a").unwrap();
    net.node(1).start_round(b"b").unwrap();
    net.pump();
    assert_eq!(net.node(0).poll_round().unwrap().packets.len(), 2);
    assert!(Node::new(Config::new(5, vec![0, 1])).is_none());
    assert!(Node::new(Config::new(0, vec![0, 0])).is_none());
    let mut small = Config::new(0, vec![0]);
    small.max_frame = 10;
    assert!(Node::new(small).is_none());
}

#[test]
fn splitter_and_joiner_accept_any_order_and_bound_their_memory() {
    let frame: Vec<u8> = (0..1000u32).map(|i| (i % 7) as u8 + 1).collect();
    let mut parts = Splitter::default().split(frame.clone(), 100).unwrap();
    assert!(parts.iter().all(|p| p.len() <= 100) && parts.len() == 11);
    parts.reverse();
    let mut joiner = Joiner::new(2, 4096);
    let mut joined = None;
    for part in &parts {
        joined = joiner.push(3, part, 0).unwrap();
        // A repeated fragment changes nothing.
        let _ = joiner.push(3, part, 0);
    }
    // The repeat after completion starts a new message that never completes.
    assert_eq!(joined, Some(frame));
    assert_eq!(joiner.pending(), 1);
    joiner.expire(10_000, 100);
    assert_eq!(joiner.pending(), 0);
    // At most two unfinished messages for each peer.
    let mut splitter = Splitter::default();
    for id in 0..5u8 {
        let mut two = splitter.split(vec![id + 1; 300], 100).unwrap();
        two.truncate(1);
        joiner.push(1, &two[0], id.into()).unwrap();
    }
    assert_eq!(joiner.pending(), 2);
    // A message beyond the byte limit is refused.
    let mut big = Splitter::default().split(vec![1; 9000], 1000).unwrap();
    let mut joiner = Joiner::new(2, 4096);
    let mut result = Ok(None);
    for part in big.drain(..) {
        result = joiner.push(1, &part, 0);
        if result.is_err() {
            break;
        }
    }
    assert_eq!(result, Err(NetError::TooLarge));
    assert!(Splitter::default().split(vec![0; 10], 9).is_none());
}

const PING_KIND: u8 = 2;

fn spawn_member(
    link: LocalLink,
    founders: Vec<PeerId>,
    rounds: usize,
) -> std::thread::JoinHandle<Vec<Round>> {
    std::thread::spawn(move || {
        let rank = link.local();
        let mut runner = Runner::new(link, Config::new(rank, founders)).unwrap();
        let mut out = Vec::new();
        for round in 0..rounds {
            // Payload sizes cross the 16 KiB frame limit.
            let size = 1 + (round * 7919 + rank as usize * 104_729) % 90_000;
            let payload: Vec<u8> = (0..size)
                .map(|i| (i + rank as usize + round) as u8)
                .collect();
            out.push(
                runner
                    .all_gather(&payload, Duration::from_secs(20))
                    .unwrap(),
            );
        }
        out
    })
}

#[test]
fn threads_over_a_hub_agree_on_every_round() {
    let hub = LocalHub::new(4096);
    let links: Vec<_> = (0..4).map(|r| hub.join(r).unwrap()).collect();
    assert!(hub.join(2).is_none());
    let handles: Vec<_> = links
        .into_iter()
        .map(|l| spawn_member(l, vec![0, 1, 2, 3], 25))
        .collect();
    let results: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    for r in &results[1..] {
        assert_eq!(*r, results[0]);
    }
    assert_eq!(results[0].len(), 25);
    assert!(results[0].iter().all(|round| round.packets.len() == 4));
}

#[test]
fn a_thread_that_leaves_does_not_stop_the_others() {
    let hub = LocalHub::new(4096);
    let links: Vec<_> = (0..3).map(|r| hub.join(r).unwrap()).collect();
    let mut handles = Vec::new();
    for link in links {
        let leaves = link.local() == 2;
        handles.push(spawn_member(
            link,
            vec![0, 1, 2],
            if leaves { 3 } else { 10 },
        ));
    }
    let results: Vec<_> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    assert_eq!(results[0], results[1]);
    // Rounds 0 to 2 have three packets. Later rounds have two.
    assert!(results[0][..3].iter().all(|r| r.packets.len() == 3));
    assert!(results[0][3..].iter().all(|r| r.packets.len() == 2));
}

#[test]
fn a_hub_refuses_a_reader_that_does_not_keep_up() {
    let hub = LocalHub::new(8);
    let mut a = hub.join(0).unwrap();
    let mut b = hub.join(1).unwrap();
    assert_eq!(a.poll(Duration::ZERO).unwrap(), Some(LinkEvent::PeerUp(1)));
    assert_eq!(b.poll(Duration::ZERO).unwrap(), Some(LinkEvent::PeerUp(0)));
    for _ in 0..30 {
        // Best-effort frames beyond the queue are dropped without an error.
        a.send(1, Channel::BestEffort, b"x").unwrap();
    }
    let mut got = 0;
    while let Some(LinkEvent::Frame { .. }) = b.poll(Duration::ZERO).unwrap() {
        got += 1;
    }
    assert_eq!(got, 8);
    for _ in 0..8 {
        let _ = a.send(1, Channel::Reliable, b"y");
    }
    assert_eq!(a.send(1, Channel::Reliable, b"z"), Err(NetError::Closed));
    assert_eq!(
        a.poll(Duration::ZERO).unwrap(),
        Some(LinkEvent::PeerDown(1))
    );
    assert!(b.poll(Duration::ZERO).is_err());
}
