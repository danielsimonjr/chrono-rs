//! A native member of a two-node group over WebRTC. The test
//! `rust/net/tests/native-browser.cjs` starts it next to a browser page.
//!
//! Usage: `net_peer RANK RELAY_ADDRESS ROOM [UDP_BIND]`
//!
//! The peer runs the shared two-node simulation as `RANK`, then exchanges a
//! message of 100000 bytes. It prints one line each for `FINAL rank xbits
//! vbits` (the bits of the final state in hexadecimal), `BIG true|false`
//! (the message of the other member arrived whole), `DIRECT true|false` (the
//! data channels carried the frames) and `STATS`.

use chrono_net::{WebRtcConfig, WebRtcLink};
use chrono_rs::net::{Config, Runner};
use std::time::Duration;

#[path = "../../tests/common/net_two_node.rs"]
mod sim;

fn big(rank: u32) -> Vec<u8> {
    (0..100_000u32).map(|i| (i * 7 + rank) as u8).collect()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [rank, relay, room, rest @ ..] = args.as_slice() else {
        eprintln!("usage: net_peer RANK RELAY_ADDRESS ROOM [UDP_BIND]");
        std::process::exit(2);
    };
    let rank: u32 = rank.parse().expect("RANK is a number");
    let mut config = WebRtcConfig::default();
    if let Some(bind) = rest.first() {
        config.bind = bind.parse().expect("UDP_BIND is an address and port");
    }
    let link = WebRtcLink::connect(relay.as_str(), room, rank, config).expect("connect");
    let observer = link.observer();
    let mut runner = Runner::new(link, Config::new(rank, vec![0, 1])).expect("runner");
    let state = sim::simulate(&mut runner, rank);
    let round = runner
        .all_gather(&big(rank), Duration::from_secs(30))
        .expect("the large round");
    let whole = round.packets == vec![(0, big(0)), (1, big(1))];
    println!(
        "FINAL {rank} {:016x} {:016x}",
        state.0.to_bits(),
        state.1.to_bits()
    );
    println!("BIG {whole}");
    println!("DIRECT {}", observer.direct(1 - rank));
    println!("STATS {:?} {:?}", observer.stats(), observer.last_failure());
    // The other member reads the last packet before this link goes away.
    std::thread::sleep(Duration::from_millis(500));
}
