//! Floating ChSystemNSC assemblies from archive-free.sh.
use chrono_rs::chrono_archive::{Simulation, SystemArchive};
use chrono_rs::math::Vec3;
const INITIAL: [&str; 4] = [
    include_str!("archive-free-0.json"),
    include_str!("archive-free-1.json"),
    include_str!("archive-free-2.json"),
    include_str!("archive-free-3.json"),
];
const RESUME: [&str; 4] = [
    include_str!("archive-free-resume-0.json"),
    include_str!("archive-free-resume-1.json"),
    include_str!("archive-free-resume-2.json"),
    include_str!("archive-free-resume-3.json"),
];
const CSV: &str = include_str!("archive-free.csv");
const MOVING_INITIAL: [&str; 4] = [
    include_str!("archive-moving-0.json"),
    include_str!("archive-moving-1.json"),
    include_str!("archive-moving-2.json"),
    include_str!("archive-moving-3.json"),
];
const MOVING_RESUME: [&str; 4] = [
    include_str!("archive-moving-resume-0.json"),
    include_str!("archive-moving-resume-1.json"),
    include_str!("archive-moving-resume-2.json"),
    include_str!("archive-moving-resume-3.json"),
];
const MOVING_CSV: &str = include_str!("archive-moving.csv");
const DT: f64 = 1. / 128.;

fn advance(sim: &mut Simulation, id: usize, resume: bool, step: usize, csv: &str, initial_p: Vec3) {
    sim.step(DT).unwrap();
    let line = id * 24 + if resume { step + 7 } else { step - 1 };
    let expected = csv
        .lines()
        .nth(line)
        .unwrap()
        .split(',')
        .map(|s| s.parse::<f64>().unwrap())
        .collect::<Vec<_>>();
    let mut actual = vec![id as f64, f64::from(resume), step as f64, sim.time()];
    let mut momentum = Vec3::ZERO;
    let mut mass = 0.;
    for b in sim.bodies() {
        assert!(!b.fixed);
        let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        actual.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
        momentum += v * b.mass();
        mass += b.mass();
    }
    // Gravity plus the ramped world force sampled at the incoming clock.
    // All joint and spring loads are internal and cancel pairwise.
    let t = step as f64 * DT;
    let expected_p = initial_p
        + Vec3::new(0.25, -0.5, -2.) * (mass * t)
        + Vec3::Y * (12. * t * (1. - 2. * (t - DT)));
    assert!((momentum - expected_p).norm() < 1e-12);
    let mut vector = |v: Vec3| actual.extend([v.x, v.y, v.z]);
    let load = sim.applied_load(sim.bodies().len() - 1).unwrap();
    vector(load.force);
    vector(load.torque);
    if id != 0 {
        let s = sim.linear_spring_state(0).unwrap();
        vector(Vec3::new(s.length, s.speed, s.force));
    }
    for i in 1..id {
        let reaction = sim.spherical_reaction(i - 1).unwrap();
        vector(reaction.force);
        vector(reaction.torque);
    }
    assert_eq!(actual.len(), expected.len());
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (a - e).abs() < 1e-10,
            "case {id}, resume {resume}, step {step}, field {i}: {a} vs {e}"
        );
    }
}

#[test]
fn free_body_spring_and_floating_spherical_joints() {
    replay("free", CSV, INITIAL, RESUME);
}

#[test]
fn moving_bodies_start_with_linear_velocity_and_quaternion_rates() {
    replay("moving", MOVING_CSV, MOVING_INITIAL, MOVING_RESUME);
}

fn replay(mode: &str, csv: &str, initial: [&str; 4], resume: [&str; 4]) {
    assert_eq!(csv.lines().count(), 96);
    for (id, input) in initial.iter().enumerate() {
        let archive = SystemArchive::parse(input).unwrap();
        assert_eq!(archive.body_ids().len(), [1, 2, 2, 3][id]);
        assert_eq!(archive.motor_count(), 0);
        assert_eq!(archive.linear_spring_count(), usize::from(id > 0));
        assert_eq!(archive.spherical_count(), id.saturating_sub(1));
        let mut sim = archive.simulation().unwrap();
        let mut initial_p = Vec3::ZERO;
        for (i, b) in sim.bodies().iter().enumerate() {
            if mode == "moving" {
                let spin = Vec3::new(0.75, -1.25, 0.5);
                let stretch = if id == 1 { 0.125 * i as f64 } else { 0. };
                let v = Vec3::new(0.5 + stretch, 0.25, -0.125) + spin.cross(b.position);
                assert!((b.angular_velocity - spin).norm() < 1e-14);
                assert!((b.velocity - v).norm() < 1e-14);
                initial_p += v * b.mass();
            }
        }
        for step in 1..=16 {
            advance(&mut sim, id, false, step, csv, initial_p);
            if step != 8 {
                continue;
            }
            let saved = sim.checkpoint_json().unwrap();
            if let Some(dir) = std::env::var_os("ARCHIVE_FREE_OUT") {
                std::fs::write(
                    std::path::PathBuf::from(dir).join(format!("archive-{mode}-resume-{id}.json")),
                    &saved,
                )
                .unwrap();
            }
            for checkpoint in [resume[id], &saved] {
                assert!(SystemArchive::parse(checkpoint).is_none());
                let model = SystemArchive::from_checkpoint(checkpoint).unwrap();
                assert_eq!(model.body_ids(), archive.body_ids());
                let mut restored = model.simulation().unwrap();
                for i in 9..=16 {
                    advance(&mut restored, id, true, i, csv, initial_p);
                }
                assert!(restored.checkpoint_json().is_some());
            }
            assert!(sim.step(0.).is_none());
            assert_eq!(sim.checkpoint_json(), Some(saved));
        }
    }
}

#[test]
fn free_bodies_still_require_complete_motion_records() {
    let text = RESUME[0].split_whitespace().collect::<String>();
    for (from, to) in [
        (r#""offset":0"#, r#""offset":6"#),
        (r#""links":[]"#, r#""links":null"#),
        (
            r#""disable_gyrotorque":false"#,
            r#""disable_gyrotorque":true"#,
        ),
    ] {
        let bad = text.replacen(from, to, 1);
        assert_ne!(bad, text);
        assert!(SystemArchive::from_checkpoint(&bad).is_none());
    }
}

#[test]
fn initial_rotation_rate_must_be_tangent_and_cached_motion_valid() {
    let text = MOVING_INITIAL[0].split_whitespace().collect::<String>();
    for (from, to) in [
        (r#""e0":0.07546941857522857"#, r#""e0":0.5"#),
        (r#""gyro":{"x":0"#, r#""gyro":{"x":1"#),
        (
            r#""m_csys_dtdt":{"pos":{"x":0"#,
            r#""m_csys_dtdt":{"pos":{"x":1"#,
        ),
    ] {
        let bad = text.replacen(from, to, 1);
        assert_ne!(text, bad);
        assert!(SystemArchive::parse(&bad).is_none());
    }
}
