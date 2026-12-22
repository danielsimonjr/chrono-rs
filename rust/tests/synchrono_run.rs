//! Runs of two and three SynChronoManager nodes on threads against the C++
//! zombies (synchrono-run.csv and .hex, src/tests/rust/synchrono-run.sh). Each
//! node owns StateAgents that send the C++ messages of its node; after every
//! heartbeat the zombies of each node must hold the bodies of the C++ zombies.
use chrono_rs::net::{Config, LocalHub, Runner};
use chrono_rs::synchrono::agents::StateAgent;
use chrono_rs::synchrono::manager::{NodeCommunicator, SynChronoManager};
use chrono_rs::synchrono::messages::*;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;
use std::time::Duration;

const CSV: &str = include_str!("synchrono-run.csv");
const HEX: &str = include_str!("synchrono-run.hex");
/// Rotation matrix (C++) against quaternion products: 1e-13 absolute, as in core-frame.
const TOL: f64 = 1e-13;

/// (run, node, step) -> the messages of that packet.
fn packets() -> BTreeMap<(u32, u32, u32), Vec<Envelope>> {
    HEX.lines()
        .map(|l| {
            let f: Vec<&str> = l.split(' ').collect();
            let bytes: Vec<u8> = (0..f[3].len())
                .step_by(2)
                .map(|k| u8::from_str_radix(&f[3][k..k + 2], 16).unwrap())
                .collect();
            let id = (
                f[0].parse().unwrap(),
                f[1].parse().unwrap(),
                f[2].parse().unwrap(),
            );
            (id, decode_buffer(&bytes).unwrap())
        })
        .collect()
}

/// One row per zombie body: (node, step, zombie key, body) -> 14 frame values.
type Bodies = BTreeMap<(u32, u32, AgentKey, usize), Vec<f64>>;

fn node(
    hub: &LocalHub,
    run: u32,
    rank: u32,
    ranks: u32,
    packets: &BTreeMap<(u32, u32, u32), Vec<Envelope>>,
) -> Bodies {
    let link = hub.join(rank).unwrap();
    let runner = Runner::new(link, Config::new(rank, (0..ranks).collect())).unwrap();
    let communicator = NodeCommunicator::new(runner, rank, Duration::from_secs(20));
    let mut manager = SynChronoManager::new(rank as i32, ranks as i32, Some(communicator));
    let mut agents = Vec::new();
    for d in &packets[&(run, rank, 0)] {
        let agent = Rc::new(RefCell::new(StateAgent::new(d.payload.clone()).unwrap()));
        assert_eq!(manager.add_agent(Box::new(agent.clone())), Some(d.source));
        agents.push(agent);
    }
    assert!(manager.initialize().unwrap());
    let mut out = Bodies::new();
    for step in 1..=3 {
        for (agent, m) in agents.iter().zip(&packets[&(run, rank, step)]) {
            assert!(agent.borrow_mut().set_state(m.payload.clone()));
        }
        assert!(manager.synchronize(0.01 * f64::from(step - 1)).unwrap());
        for z in manager.zombies() {
            for (b, body) in z.bodies.iter().enumerate() {
                let v: Vec<f64> = [body.reference, body.com]
                    .iter()
                    .flat_map(|f| {
                        let (p, q) = (f.position, f.rotation);
                        [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
                    })
                    .collect();
                out.insert((rank, step, z.key, b), v);
            }
        }
    }
    assert_eq!(manager.skipped(), 0);
    out
}

fn run(run: u32, ranks: u32) {
    let packets = packets();
    let hub = LocalHub::new(1024);
    let got: Bodies = std::thread::scope(|s| {
        let handles: Vec<_> = (0..ranks)
            .map(|rank| {
                let (hub, packets) = (&hub, &packets);
                s.spawn(move || node(hub, run, rank, ranks, packets))
            })
            .collect();
        handles
            .into_iter()
            .flat_map(|h| h.join().unwrap())
            .collect()
    });
    let mut worst = 0f64;
    let mut rows = 0;
    for row in CSV.lines().filter(|l| l.starts_with(&format!("{run},"))) {
        let f: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        let key = AgentKey::new(f[3] as i32, f[4] as i32);
        let mine = &got[&(f[1] as u32, f[2] as u32, key, f[5] as usize)];
        for (a, b) in mine.iter().zip(&f[6..]) {
            let e = (a - b).abs();
            assert!(e <= TOL, "{row}: {a}");
            worst = worst.max(e);
        }
        rows += 1;
    }
    // Every Rust zombie body has its C++ row.
    assert_eq!(rows, got.len());
    println!("synchrono-run {run} nodes: {rows} bodies, largest error {worst:e}");
}

#[test]
fn two_nodes_on_threads_match_the_cpp_zombies() {
    run(2, 2);
}

#[test]
fn three_nodes_on_threads_match_the_cpp_zombies() {
    run(3, 3);
}

/// A communicator that returns scripted peer packets, one list per exchange.
struct Script(std::collections::VecDeque<Vec<Vec<u8>>>);

impl chrono_rs::synchrono::manager::Communicator for Script {
    fn synchronize(
        &mut self,
        _packet: &[u8],
    ) -> Result<Vec<Vec<u8>>, chrono_rs::synchrono::manager::ManagerError> {
        Ok(self.0.pop_front().unwrap_or_default())
    }
}

#[test]
fn agents_that_join_or_leave_during_a_run() {
    let packets = packets();
    let encode = |list: &[Envelope]| encode_buffer(list).unwrap();
    // Run 2, node 0 (wheeled) seen from a third node: its description, then
    // its states. The tracked agent of node 1 joins after the start.
    let (d0, d1) = (&packets[&(2, 0, 0)], &packets[&(2, 1, 0)]);
    let state = |node, step| encode(&packets[&(2, node, step)]);
    let script = Script(
        [
            vec![encode(d0)],
            vec![state(0, 1), encode(d1), state(1, 1)],
            vec![state(1, 2)],
            vec![vec![1, 2, 3, 4, 5, 6, 7, 8]],
            vec![state(0, 3)],
        ]
        .into(),
    );
    let mut manager = SynChronoManager::new(2, 3, Some(script));
    let agent = StateAgent::new(packets[&(3, 2, 0)][0].payload.clone()).unwrap();
    manager.add_agent(Box::new(agent)).unwrap();
    assert!(manager.initialize().unwrap());
    let key = d0[0].source;
    let frames = |m: &SynChronoManager<Script>| {
        m.zombies()
            .iter()
            .map(|z| (z.key, z.bodies[0].reference))
            .collect::<Vec<_>>()
    };
    assert!(manager.synchronize(0.).unwrap());
    let after_one = frames(&manager);
    // The late descriptions and states (tracked and copter) have no zombie:
    // skipped, as in C++.
    assert_eq!(after_one.len(), 1);
    assert_eq!(manager.skipped(), 4);
    // Node 0 sends nothing: its zombie keeps its last frame.
    assert!(manager.synchronize(0.01).unwrap());
    assert_eq!(frames(&manager), after_one);
    assert_eq!(manager.skipped(), 6);
    // A bad packet is an error; the heartbeat is not used and the next one runs.
    assert!(manager.synchronize(0.02).is_err());
    assert_eq!(frames(&manager), after_one);
    assert!(manager.synchronize(0.02).unwrap());
    assert_ne!(frames(&manager), after_one);
    assert_eq!(manager.zombie(key).unwrap().key, key);
}
