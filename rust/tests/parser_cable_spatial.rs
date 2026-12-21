use chrono_rs::{math::Vec3, mbs_yaml::cable::Motion};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("../../data/yaml/fea/mbs.yaml");
const MODEL: &str = include_str!("parser-cable-spatial.yaml");
const SOLVER: &str = include_str!("../../data/yaml/fea/solver.yaml");

fn parse(model: &str) -> Option<Motion> {
    let scene = SCENE.replace(
        "end_time: 100",
        "end_time: 100\n  gravity: [0.125, -0.25, -9.8]",
    );
    let solver = SOLVER
        .replace("max_iterations: 200", "max_iterations: 2000")
        .replace("tolerance: 1e-10", "tolerance: 1e-13");
    let docs = BTreeMap::from([
        ("model_cables.yaml", model),
        ("solver.yaml", solver.as_str()),
    ]);
    assert!(Motion::parse(&scene, &docs).is_none());
    Motion::parse_spatial(&scene, &docs)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn snapshot(m: &Motion) -> Vec<f64> {
    let mut a = vec![];
    for n in m.nodes() {
        for v in [n.position, n.slope, n.velocity, n.slope_rate] {
            a.extend(xyz(v));
        }
    }
    for (b, &spin) in m.bodies().iter().zip(m.local_spin()) {
        a.extend(xyz(b.position));
        let q = b.rotation;
        a.extend([q.w, q.x, q.y, q.z]);
        a.extend(xyz(b.velocity));
        a.extend(xyz(q.rotate(spin)));
    }
    for i in [0, 5, 6, 9] {
        a.extend(xyz(m.reactions()[i].local_force));
        a.extend(xyz(m.local_torques()[i]));
    }
    a
}

#[test]
fn off_center_attachments() {
    let mut m = parse(MODEL).unwrap();
    assert_eq!(m.gravity(), Vec3::new(0.125, -0.25, -9.8));
    let mut rows = include_str!("parser-cable-spatial.csv").lines();
    let mut peak = [0_f64; 10];
    for step in 0..=96 {
        let mut loads = [Vec3::ZERO; 10];
        if (33..=64).contains(&step) {
            loads[9] = Vec3::new(0.5, -1.5, 2.);
        }
        if step > 0 {
            m.step(&loads).unwrap();
        }
        if step % 8 != 0 && !matches!(step, 1 | 33 | 65) {
            continue;
        }
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 188);
        assert_eq!(row[0], step as f64);
        assert!((row[1] - m.time()).abs() < 1e-14);
        assert_eq!(row[2..5], xyz(loads[9]));
        let actual = snapshot(&m);
        assert_eq!(actual.len(), 183);
        for (i, (v, w)) in actual.iter().zip(&row[5..]).enumerate() {
            let group = if i < 120 {
                i % 12 / 3
            } else if i < 159 {
                match (i - 120) % 13 {
                    0..=2 => 4,
                    3..=6 => 5,
                    7..=9 => 6,
                    _ => 7,
                }
            } else {
                8 + (i - 159) % 6 / 3
            };
            peak[group] = peak[group].max((v - w).abs());
            assert!(v.is_finite());
        }
    }
    assert!(rows.next().is_none());
    // Nodes p, slope, v, slope rate. Supports p, q, v, world spin.
    // Node-frame force and node-slope torque, each in link coordinates.
    let limits = [
        5e-11, 5e-10, 2e-8, 5e-7, 2e-11, 2e-10, 1e-8, 2e-7, 2e-6, 3e-9,
    ];
    for (error, limit) in peak.into_iter().zip(limits) {
        assert!(error < limit, "peak errors {peak:?}");
    }
}

#[test]
fn invalid_profile_and_load_rollback() {
    for (from, to) in [
        ("orientation: [0, 0, 0]", "orientation: [5, 0, 0]"),
        ("body_direction: [4, 3, 0]", "body_direction: [1, 0, 0]"),
    ] {
        assert!(parse(&MODEL.replace(from, to)).is_none());
    }
    let mut m = parse(MODEL).unwrap();
    m.step(&[]).unwrap();
    let before = snapshot(&m);
    let t = m.time();
    for load in [Vec3::Y * f64::MAX, Vec3::Z * f64::NAN] {
        assert!(m.step(&[load; 10]).is_none());
    }
    assert!(m.step(&[Vec3::Y; 9]).is_none());
    assert_eq!(snapshot(&m), before);
    assert_eq!(m.time(), t);
    m.step(&[]).unwrap();
}
