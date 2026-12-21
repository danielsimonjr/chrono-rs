use chrono_rs::{math::Vec3, mbs_yaml::cable::Motion};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("../../data/yaml/fea/mbs.yaml");
const MODEL: &str = include_str!("../../data/yaml/fea/model_cables.yaml");
const SOLVER: &str = include_str!("../../data/yaml/fea/solver.yaml");

fn parse(wrapper: &str, model: &str, solver: &str) -> Option<Motion> {
    Motion::parse(
        wrapper,
        &BTreeMap::from([("model_cables.yaml", model), ("solver.yaml", solver)]),
    )
}

fn snapshot(m: &Motion) -> Vec<f64> {
    let mut a = vec![];
    for n in m.nodes() {
        for v in [n.position, n.slope, n.velocity, n.slope_rate] {
            a.extend([v.x, v.z]);
        }
    }
    for b in m.bodies() {
        a.extend([
            b.position.x,
            b.position.z,
            b.rotation.w,
            b.rotation.y,
            b.velocity.x,
            b.velocity.z,
            b.omega_y,
        ]);
    }
    for i in [0, 5, 6, 9] {
        let r = m.reactions()[i];
        a.extend([r.local_force.x, r.local_force.z, r.torque_y]);
    }
    a
}

#[test]
fn moving_supports() {
    let mut m = parse(SCENE, MODEL, SOLVER).unwrap();
    let mut rows = include_str!("parser-cable-motion.csv").lines();
    let mut peak = [0_f64; 10];
    for step in 0..=128 {
        let mut loads = [Vec3::ZERO; 10];
        if (65..=96).contains(&step) {
            loads[9] = Vec3::new(0.5, 0., 2.);
        }
        if step > 0 {
            m.step(&loads).unwrap();
        }
        if step % 8 != 0 && !matches!(step, 1 | 65 | 97) {
            continue;
        }
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|s| s.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 117);
        assert_eq!(row[0], step as f64);
        assert!((row[1] - m.time()).abs() < 1e-14);
        assert_eq!(&row[2..4], &[loads[9].x, loads[9].z]);
        let snapshots = snapshot(&m);
        assert_eq!(snapshots.len(), 113);
        for (i, (actual, expected)) in snapshots.iter().zip(&row[4..]).enumerate() {
            let group = if i < 80 {
                i % 8 / 2
            } else if i < 101 {
                4 + (i - 80) % 7 / 2
            } else if (i - 101) % 3 == 2 {
                9
            } else {
                8
            };
            peak[group] = peak[group].max((actual - expected).abs());
        }
        if step == 128 {
            assert!(m.nodes()[9].position.z < -0.07 && m.nodes()[9].position.x < 0.995);
            let axis = m.bodies()[2].rotation.rotate(Vec3::X);
            assert!((m.nodes()[9].slope.dot(axis) - 1.).abs() > 1e-5);
        }
    }
    assert!(rows.next().is_none());
    // Node p, slope, v, slope rate. Support p, q, v, spin. Force and torque.
    // Sparse LU vs MINRES, with finite-difference element tangents on each step.
    let limits = [
        5e-11, 5e-10, 2e-8, 5e-7, 2e-11, 1e-10, 1e-8, 3e-8, 2e-6, 2e-9,
    ];
    for (error, limit) in peak.into_iter().zip(limits) {
        assert!(error < limit, "peak errors {peak:?}");
    }
}

#[test]
fn invalid_loads_and_unsupported_profiles() {
    let mut m = parse(SCENE, MODEL, SOLVER).unwrap();
    m.step(&[]).unwrap();
    let before = snapshot(&m);
    let t = m.time();
    for load in [Vec3::Y, Vec3::Z * f64::NAN, Vec3::X * f64::MAX] {
        assert!(m.step(&[load; 10]).is_none());
    }
    assert!(m.step(&[Vec3::ZERO; 9]).is_none());
    assert_eq!(m.time(), t);
    assert_eq!(snapshot(&m), before);
    m.step(&[]).unwrap();
    assert_eq!(m.time(), 2. * t);
    for (from, to) in [
        ("NODE_FRAME", "NODE_NODE"),
        ("NODESLOPE_FRAME", "NODE_FACE"),
        ("body_direction: [1, 0, 0]", "body_direction: [0, 0, 1]"),
        ("Rayleigh_damping: 0", "Rayleigh_damping: 0.1"),
        ("end_point: [0.5, 0, 0]", "end_point: [0.5, 0, 1]"),
        ("location: [0.6, 0, 0]", "location: [0.6, 1, 0]"),
    ] {
        assert!(
            parse(SCENE, &MODEL.replace(from, to), SOLVER).is_none(),
            "{to}"
        );
    }
    assert!(parse(SCENE, MODEL, &SOLVER.replace("MINRES", "PSOR")).is_none());
    assert!(parse(
        &SCENE.replace("end_time: 100", "end_time: 100\n  gravity: [0,1,0]"),
        MODEL,
        SOLVER
    )
    .is_none());
}

#[test]
fn unconstrained_translation_in_free_fall() {
    let scene = MODEL.replace("body: ground", "body: mid_body");
    let mut m = parse(SCENE, &scene, SOLVER).unwrap();
    for _ in 0..8 {
        m.step(&[]).unwrap();
    }
    for (n, initial) in m.nodes().iter().zip(&m.model().nodes) {
        assert!((n.velocity.z - m.time() * m.model().gravity_z).abs() < 1e-10);
        assert!((n.position.x - initial.position.x).abs() < 1e-10);
    }
}
