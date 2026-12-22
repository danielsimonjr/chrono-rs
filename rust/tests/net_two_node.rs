//! Two simulations that each own a vehicle and exchange its state every round.
//! The final states over each transport must be bit-equal to a run in one
//! process with no transport: in-process threads, and two processes that talk
//! through the WebSocket relay. (WebRTC runs the same simulation from
//! rust/net/tests with the same file, and Web Workers in rust/tests/net_workers.mjs.)
use chrono_rs::net::relay::{Relay, RelayConfig, WebSocketLink};
use chrono_rs::net::LocalHub;
use std::io::Read;
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

#[path = "common/net_two_node.rs"]
mod sim;
use sim::{bits, reference, run, State};

#[test]
fn threads_over_a_hub_reach_the_states_of_the_run_without_a_transport() {
    let hub = LocalHub::new(1024);
    let handles: Vec<_> = (0..2u32)
        .map(|rank| {
            let link = hub.join(rank).unwrap();
            std::thread::spawn(move || run(link, rank))
        })
        .collect();
    let got: Vec<State> = handles.into_iter().map(|h| h.join().unwrap()).collect();
    let want = reference();
    assert_eq!([bits(got[0]), bits(got[1])], [bits(want[0]), bits(want[1])]);
}

/// The child of the two-process test. It does nothing unless the parent sets its variables.
#[test]
fn child_node() {
    let Ok(rank) = std::env::var("CHRONO_NET_RANK") else {
        return;
    };
    let rank: u32 = rank.parse().unwrap();
    let addr = std::env::var("CHRONO_NET_ADDR").unwrap();
    let room = std::env::var("CHRONO_NET_ROOM").unwrap();
    let link = WebSocketLink::connect(addr.as_str(), &room, rank, 1 << 20, Duration::from_secs(10))
        .unwrap();
    let s = run(link, rank);
    println!("FINAL {rank} {:016x} {:016x}", s.0.to_bits(), s.1.to_bits());
}

#[test]
fn two_processes_through_the_relay_reach_the_states_of_the_run_without_a_transport() {
    let relay = Relay::start(RelayConfig::default()).unwrap();
    let exe = std::env::current_exe().unwrap();
    let mut children: Vec<_> = (0..2)
        .map(|rank| {
            Command::new(&exe)
                .args(["--exact", "child_node", "--nocapture", "--test-threads=1"])
                .env("CHRONO_NET_RANK", rank.to_string())
                .env("CHRONO_NET_ADDR", relay.addr().to_string())
                .env("CHRONO_NET_ROOM", "two-node")
                .stdout(Stdio::piped())
                .stderr(Stdio::null())
                .spawn()
                .unwrap()
        })
        .collect();
    let deadline = Instant::now() + Duration::from_secs(60);
    let mut finals = [(0u64, 0u64); 2];
    for (rank, child) in children.iter_mut().enumerate() {
        // The children share the relay, so a child can only finish together with its peer.
        let mut out = String::new();
        child
            .stdout
            .take()
            .unwrap()
            .read_to_string(&mut out)
            .unwrap();
        let status = child.wait().unwrap();
        assert!(
            status.success() && Instant::now() < deadline,
            "child {rank}: {out}"
        );
        // The test harness prints "test child_node ... " before the text of the child.
        let at = out
            .find("FINAL ")
            .unwrap_or_else(|| panic!("child {rank}: {out}"));
        let f: Vec<&str> = out[at..].lines().next().unwrap().split(' ').collect();
        assert_eq!(f[1], rank.to_string());
        finals[rank] = (
            u64::from_str_radix(f[2], 16).unwrap(),
            u64::from_str_radix(f[3], 16).unwrap(),
        );
    }
    let want = reference();
    assert_eq!(finals, [bits(want[0]), bits(want[1])]);
    relay.stop();
}
