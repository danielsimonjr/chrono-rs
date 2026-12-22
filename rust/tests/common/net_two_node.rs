//! Two simulations that each own a vehicle and exchange its state every round.
//! The final states over each transport must be bit-equal to a run in one
//! process with no transport. The tests of the crate and of `chrono_net` share
//! this file, so the simulation exists once.
#![allow(dead_code)]

use chrono_rs::net::{Config, Link, Runner};
use std::time::Duration;

pub const DT: f64 = 0.01;
pub const K: f64 = 4.0;
pub const C: f64 = 0.1;
pub const ROUNDS: usize = 200;
pub const START: [(f64, f64); 2] = [(0.0, 0.5), (1.0, -0.25)];

pub type State = (f64, f64);

pub fn step(me: State, other: State) -> State {
    let v = me.1 + DT * (K * (other.0 - me.0) - C * me.1);
    (me.0 + DT * v, v)
}

pub fn pack(s: State) -> Vec<u8> {
    [s.0, s.1].iter().flat_map(|v| v.to_le_bytes()).collect()
}

pub fn unpack(bytes: &[u8]) -> State {
    let f = |i: usize| f64::from_le_bytes(bytes[8 * i..8 * i + 8].try_into().unwrap());
    (f(0), f(1))
}

/// The states after `ROUNDS` rounds in one process with no transport.
pub fn reference() -> [State; 2] {
    let mut s = START;
    for _ in 0..ROUNDS {
        s = [step(s[0], s[1]), step(s[1], s[0])];
    }
    s
}

pub fn bits(s: State) -> (u64, u64) {
    (s.0.to_bits(), s.1.to_bits())
}

/// Run the rounds of rank `rank` on a runner that already has a link.
pub fn simulate<L: Link>(runner: &mut Runner<L>, rank: u32) -> State {
    let mut s = START[rank as usize];
    for _ in 0..ROUNDS {
        let round = runner
            .all_gather(&pack(s), Duration::from_secs(30))
            .unwrap();
        let other = round.packets.iter().find(|(r, _)| *r != rank).unwrap();
        s = step(s, unpack(&other.1));
    }
    s
}

/// Run the rounds over `link` and wait a moment, so that the peer reads the
/// last packet before this link goes away.
pub fn run<L: Link>(link: L, rank: u32) -> State {
    let mut runner = Runner::new(link, Config::new(rank, vec![0, 1])).unwrap();
    let s = simulate(&mut runner, rank);
    std::thread::sleep(Duration::from_millis(200));
    s
}
