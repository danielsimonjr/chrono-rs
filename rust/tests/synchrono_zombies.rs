//! Zombies against the C++ SynAgentFactory and agent classes
//! (synchrono-zombies.csv and .hex, src/tests/rust/synchrono-zombies.sh): the
//! same buffers give the same meshes and the same absolute reference and COM
//! frames for every body after every state step.
use chrono_rs::synchrono::manager::{Zombie, ZombieKind};
use chrono_rs::synchrono::messages::*;
use chrono_rs::synchrono::zombie::ZombiePart;

const CSV: &str = include_str!("synchrono-zombies.csv");
const HEX: &str = include_str!("synchrono-zombies.hex");
/// The C++ body composes the COM and reference frames with a rotation matrix,
/// this port with quaternion products: 1e-13 absolute, as in core-frame.
const TOL: f64 = 1e-13;

fn bytes(hex: &str) -> Vec<u8> {
    (0..hex.len())
        .step_by(2)
        .map(|k| u8::from_str_radix(&hex[k..k + 2], 16).unwrap())
        .collect()
}

#[test]
fn zombies_match_the_cpp_agents() {
    let packets: Vec<Vec<Envelope>> = HEX
        .lines()
        .map(|l| decode_buffer(&bytes(l.split_once(' ').unwrap().1)).unwrap())
        .collect();
    assert_eq!(packets.len(), 4);
    let mut zombies: Vec<Zombie> = packets[0]
        .iter()
        .map(|d| Zombie::create(d).unwrap())
        .collect();
    let kinds: Vec<ZombieKind> = zombies.iter().map(|z| z.kind).collect();
    use ZombieKind::*;
    assert_eq!(kinds, [Wheeled, Tracked, Copter, Scm, Environment, Tracked]);

    // The empty entries of odd pair lists.
    let parts = [
        ZombiePart::TrackShoe,
        ZombiePart::Sprocket,
        ZombiePart::Idler,
        ZombiePart::RoadWheel,
    ];
    let mut empty = Vec::new();
    for (k, part) in parts.iter().enumerate() {
        for b in zombies[5].part(*part) {
            if b.meshes.is_empty() {
                empty.push(format!("null,5,{k},{}", b.index));
            }
        }
    }
    let nulls: Vec<&str> = CSV.lines().filter(|l| l.starts_with("null,")).collect();
    assert_eq!(empty, nulls);

    let mut worst = 0f64;
    let mut rows = 0;
    let mut step = 0;
    let mut check = |zombies: &[Zombie], step: usize| {
        for row in CSV
            .lines()
            .filter(|l| l.starts_with(&format!("body,{step},")))
        {
            let f: Vec<&str> = row.split(',').collect();
            let (z, k) = (
                f[2].parse::<usize>().unwrap(),
                f[3].parse::<usize>().unwrap(),
            );
            let body = &zombies[z].bodies[k];
            let names: Vec<&str> = body.meshes.iter().map(|m| m.name.as_str()).collect();
            assert_eq!(names.join(";"), f[4], "{row}");
            let n: Vec<f64> = f[5..].iter().map(|x| x.parse().unwrap()).collect();
            let mine = [body.reference, body.com].map(|fr| {
                let (p, q) = (fr.position, fr.rotation);
                [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
            });
            for (a, b) in mine.concat().iter().zip(&n) {
                let e = (a - b).abs();
                assert!(e <= TOL, "{row}: {a} vs {b}");
                worst = worst.max(e);
            }
            rows += 1;
        }
    };
    check(&zombies, step);
    for packet in &packets[1..] {
        step += 1;
        // SynChronoManager::DistributeMessages: each message to the zombie of its source.
        for m in packet {
            let z = zombies.iter_mut().find(|z| z.key == m.source).unwrap();
            assert!(z.synchronize(m));
        }
        if step == 3 {
            // A message of another kind changes nothing.
            for (z, m) in [(0, 2), (1, 0), (2, 1)] {
                let before = zombies[z].clone();
                assert!(!zombies[z].synchronize(&packet[m]));
                assert_eq!(zombies[z], before);
            }
        }
        check(&zombies, step);
    }
    assert_eq!(rows, CSV.lines().count() - nulls.len());
    // The SCM zombie keeps the last level of each node.
    let levels: Vec<_> = zombies[3].nodes.iter().map(|(k, v)| (*k, *v)).collect();
    assert_eq!(levels, [((-3, 4), 0.125), ((1, 2), -0.75)]);
    println!("synchrono-zombies: {rows} bodies, largest error {worst:e}");
}
