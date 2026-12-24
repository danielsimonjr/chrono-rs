//! Native links over loopback. Two `WebRtcLink`s meet through a relay, open
//! their data channels and run the shared two-node simulation. Every test
//! asserts how the frames travelled, so a pass cannot come from the relay
//! fallback by accident (except in the test of the fallback itself).

use chrono_net::{Observer, WebRtcConfig, WebRtcLink};
use chrono_rs::net::relay::{Relay, RelayConfig};
use chrono_rs::net::{Channel, Config, Event, Link, LinkEvent, NetError, Qos, Runner};
use std::sync::Arc;
use std::time::{Duration, Instant};

#[path = "../../tests/common/net_two_node.rs"]
mod sim;

const LIMIT: Duration = Duration::from_secs(30);

fn relay() -> Relay {
    Relay::start(RelayConfig::default()).unwrap()
}

fn connect(relay: &Relay, room: &str, rank: u32, config: &WebRtcConfig) -> WebRtcLink {
    WebRtcLink::connect(relay.addr(), room, rank, config.clone()).unwrap()
}

/// Run `body` for rank 0 and rank 1, each on its own thread with its own runner.
fn both<T, F>(relay: &Relay, room: &str, config: &WebRtcConfig, body: F) -> Vec<T>
where
    T: Send + 'static,
    F: Fn(u32, &mut Runner<WebRtcLink>, &Observer) -> T + Send + Sync + 'static,
{
    let body = Arc::new(body);
    let handles: Vec<_> = (0..2u32)
        .map(|rank| {
            let link = connect(relay, room, rank, config);
            let observer = link.observer();
            let body = body.clone();
            std::thread::spawn(move || {
                let mut runner = Runner::new(link, Config::new(rank, vec![0, 1])).unwrap();
                // A failure prints what the link knows, so that a flaw can be traced.
                let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    body(rank, &mut runner, &observer)
                }));
                let out = match result {
                    Ok(out) => out,
                    Err(panic) => {
                        eprintln!(
                            "rank {rank}: {:?} {:?}",
                            observer.stats(),
                            observer.last_failure()
                        );
                        std::panic::resume_unwind(panic)
                    }
                };
                // The peer reads the last packet before this link goes away.
                std::thread::sleep(Duration::from_millis(200));
                out
            })
        })
        .collect();
    handles.into_iter().map(|h| h.join().unwrap()).collect()
}

fn wait_up(link: &mut WebRtcLink, peer: u32) {
    let end = Instant::now() + LIMIT;
    while Instant::now() < end {
        if let Some(LinkEvent::PeerUp(p)) = link.poll(Duration::from_millis(100)).unwrap() {
            if p == peer {
                return;
            }
        }
    }
    panic!("peer {peer} did not come up");
}

fn payload(rank: u32) -> Vec<u8> {
    (0..100_000u32)
        .map(|i| (i * 7 + rank) as u8)
        .collect::<Vec<u8>>()
}

#[test]
fn two_links_reach_the_states_of_the_run_without_a_transport() {
    let relay = relay();
    let out = both(
        &relay,
        "sim",
        &WebRtcConfig::default(),
        |rank, runner, observer| {
            let state = sim::simulate(runner, rank);
            (state, observer.direct(1 - rank), observer.stats())
        },
    );
    let want = sim::reference();
    for (rank, (state, direct, stats)) in out.iter().enumerate() {
        assert_eq!(sim::bits(*state), sim::bits(want[rank]), "rank {rank}");
        assert!(*direct, "rank {rank}: the data channels are not open");
        assert_eq!(
            (stats.relay_in, stats.relay_out, stats.fallbacks),
            (0, 0, 0),
            "rank {rank}: frames went through the relay"
        );
        assert!(stats.direct_in > 0 && stats.direct_out > 0, "{stats:?}");
    }
    relay.stop();
}

#[test]
fn a_message_of_100000_bytes_is_split_sent_and_joined() {
    let relay = relay();
    let out = both(
        &relay,
        "big",
        &WebRtcConfig::default(),
        |rank, runner, observer| {
            let round = runner.all_gather(&payload(rank), LIMIT).unwrap();
            (
                round.packets,
                observer.direct(1 - rank),
                observer.stats(),
                observer.last_failure(),
            )
        },
    );
    for (rank, (packets, direct, stats, failure)) in out.iter().enumerate() {
        let ranks: Vec<u32> = packets.iter().map(|(r, _)| *r).collect();
        assert_eq!(ranks, vec![0, 1], "rank {rank}: {stats:?} {failure:?}");
        for (from, bytes) in packets {
            let want = payload(*from);
            let first = bytes.iter().zip(&want).position(|(a, b)| a != b);
            assert_eq!(
                (bytes.len(), first),
                (want.len(), None),
                "rank {rank}: the packet of rank {from} differs: {:?} {stats:?}",
                &bytes[..bytes.len().min(16)]
            );
        }
        assert!(*direct);
        assert_eq!((stats.relay_in, stats.relay_out), (0, 0));
    }
    relay.stop();
}

/// Pump two runners in one thread until `done` holds.
fn pump_until<F>(a: &mut Runner<WebRtcLink>, b: &mut Runner<WebRtcLink>, mut done: F)
where
    F: FnMut(&mut Runner<WebRtcLink>, &mut Runner<WebRtcLink>) -> bool,
{
    let end = Instant::now() + LIMIT;
    while !done(a, b) {
        assert!(Instant::now() < end, "timeout");
        a.pump(Duration::from_millis(2)).unwrap();
        b.pump(Duration::from_millis(2)).unwrap();
    }
}

#[test]
fn a_best_effort_topic_arrives_on_the_unordered_channel() {
    let relay = relay();
    let config = WebRtcConfig::default();
    let (la, lb) = (
        connect(&relay, "topic", 0, &config),
        connect(&relay, "topic", 1, &config),
    );
    let (oa, ob) = (la.observer(), lb.observer());
    let mut a = Runner::new(la, Config::new(0, vec![0, 1])).unwrap();
    let mut b = Runner::new(lb, Config::new(1, vec![0, 1])).unwrap();
    pump_until(&mut a, &mut b, |a, b| {
        a.node.peers().contains(&1) && b.node.peers().contains(&0)
    });
    b.node.subscribe("/scan", 5).unwrap();
    pump_until(&mut a, &mut b, |a, _| a.node.subscriber_count("/scan") == 1);
    a.node
        .publish(
            "/scan",
            "sensor_msgs/msg/LaserScan",
            Qos::SENSOR_DATA,
            &[42; 5000],
        )
        .unwrap();
    let mut got = None;
    pump_until(&mut a, &mut b, |_, b| {
        while let Some(event) = b.node.poll_event() {
            if let Event::Topic(sample) = event {
                got = Some(sample);
            }
        }
        got.is_some()
    });
    let sample = got.unwrap();
    assert_eq!((sample.topic.as_str(), sample.bytes.len()), ("/scan", 5000));
    assert!(sample.bytes.iter().all(|&byte| byte == 42));
    assert!(!sample.qos.reliable);
    let stats = ob.stats();
    assert!(stats.best_effort_in >= 1, "{stats:?}");
    assert_eq!((stats.relay_in, oa.stats().relay_out), (0, 0));
    assert!(oa.direct(1) && ob.direct(0));
    drop((a, b));
    relay.stop();
}

#[test]
fn a_pair_that_cannot_connect_uses_the_relay() {
    let relay = relay();
    // Each side offers an address that nobody can reach, so ICE cannot succeed.
    let config = WebRtcConfig {
        advertise: vec!["198.51.100.7".parse().unwrap()],
        connect_timeout: Duration::from_millis(1500),
        ..WebRtcConfig::default()
    };
    let out = both(&relay, "fallback", &config, |rank, runner, observer| {
        let state = sim::simulate(runner, rank);
        (state, observer.direct(1 - rank), observer.stats())
    });
    let want = sim::reference();
    for (rank, (state, direct, stats)) in out.iter().enumerate() {
        assert_eq!(sim::bits(*state), sim::bits(want[rank]), "rank {rank}");
        assert!(!*direct, "rank {rank}");
        assert_eq!(stats.fallbacks, 1, "rank {rank}: {stats:?}");
        assert!(stats.relay_in > 0 && stats.relay_out > 0, "{stats:?}");
        assert_eq!(stats.direct_in, 0);
    }
    relay.stop();
}

#[test]
fn queues_are_bounded_and_oversized_frames_are_refused() {
    let relay = relay();
    let config = WebRtcConfig {
        max_frame: 1024,
        max_queued: 4096,
        ..WebRtcConfig::default()
    };
    let mut a = connect(&relay, "limits", 0, &config);
    let mut b = connect(&relay, "limits", 1, &config);
    wait_up(&mut a, 1);
    wait_up(&mut b, 0);
    assert_eq!(
        a.send(1, Channel::Reliable, &[0; 1025]),
        Err(NetError::TooLarge)
    );
    assert_eq!(
        a.send(7, Channel::Reliable, &[0; 8]),
        Err(NetError::UnknownPeer)
    );
    // A best-effort frame that does not fit is dropped and counted.
    for _ in 0..2000 {
        a.send(1, Channel::BestEffort, &[0; 1024]).unwrap();
    }
    assert!(a.stats().dropped > 0, "{:?}", a.stats());
    // A reliable frame that does not fit ends the peer.
    let ended =
        (0..100_000).any(|_| a.send(1, Channel::Reliable, &[1; 1024]) == Err(NetError::Closed));
    assert!(ended, "the queue never overflowed");
    let end = Instant::now() + LIMIT;
    loop {
        assert!(Instant::now() < end, "no PeerDown");
        if a.poll(Duration::from_millis(50)).unwrap() == Some(LinkEvent::PeerDown(1)) {
            break;
        }
    }
    assert_eq!(
        a.send(1, Channel::Reliable, &[0; 8]),
        Err(NetError::UnknownPeer)
    );
    assert_eq!(a.stats().overflows, 1);
    drop((a, b));
    relay.stop();
}

#[test]
fn a_link_that_is_dropped_leaves_the_relay_and_closes_its_socket() {
    let relay = relay();
    let link = connect(&relay, "drop", 0, &WebRtcConfig::default());
    let address = link.local_addr();
    assert_eq!(relay.clients(), 1);
    drop(link);
    let end = Instant::now() + Duration::from_secs(5);
    while relay.clients() != 0 {
        assert!(Instant::now() < end, "the relay still has the client");
        std::thread::sleep(Duration::from_millis(10));
    }
    // The port is free again.
    std::net::UdpSocket::bind(address).unwrap();
    relay.stop();
}

#[test]
fn a_setting_that_is_not_valid_is_refused() {
    let relay = relay();
    for config in [
        WebRtcConfig {
            max_frame: 10,
            ..WebRtcConfig::default()
        },
        WebRtcConfig {
            bind: "0.0.0.0:0".parse().unwrap(),
            ..WebRtcConfig::default()
        },
        WebRtcConfig {
            io_tick: Duration::ZERO,
            ..WebRtcConfig::default()
        },
    ] {
        assert!(WebRtcLink::connect(relay.addr(), "bad", 0, config).is_err());
    }
    relay.stop();
}
