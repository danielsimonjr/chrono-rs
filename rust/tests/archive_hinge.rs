//! Passive revolute mates and a driven pendulum from archive-hinge.sh.
use chrono_rs::chrono_archive::{Simulation, SystemArchive};
use chrono_rs::math::Wrench;

const DT: f64 = 1. / 128.;
const INITIAL: [&str; 3] = [
    include_str!("archive-hinge-0.json"),
    include_str!("archive-hinge-1.json"),
    include_str!("archive-hinge-2.json"),
];
const RESUME: [&str; 3] = [
    include_str!("archive-hinge-resume-0.json"),
    include_str!("archive-hinge-resume-1.json"),
    include_str!("archive-hinge-resume-2.json"),
];

fn compare(sim: &Simulation, case: usize, restart: bool, step: usize) {
    let line = case * 12 + if restart { step + 3 } else { step - 1 };
    let row = include_str!("archive-hinge.csv")
        .lines()
        .nth(line)
        .unwrap()
        .split(',')
        .map(|s| s.parse::<f64>().unwrap())
        .collect::<Vec<_>>();
    assert_eq!(row.len(), 37);
    let mut values = vec![case as f64, f64::from(restart), step as f64, sim.time()];
    for b in &sim.bodies()[usize::from(case != 0)..] {
        let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        values.extend([
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]);
    }
    let Wrench {
        force: f,
        torque: t,
    } = sim.hinge_reaction(0).unwrap();
    values.extend([sim.torque(0).unwrap_or(0.), f.x, f.y, f.z, t.x, t.y, t.z]);
    assert_eq!(values.len(), row.len());
    for (field, (x, y)) in values.into_iter().zip(row).enumerate() {
        assert!(
            (x - y).abs() < 1e-10,
            "case {case}, restart {restart}, step {step}, field {field}: {x} vs {y}"
        );
    }
}

#[test]
fn passive_hinge_trajectory_and_marker_reaction() {
    assert_eq!(include_str!("archive-hinge.csv").lines().count(), 36);
    for (case, text) in INITIAL.iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        assert_eq!(model.motor_count(), usize::from(case != 0));
        assert_eq!(model.hinge_count(), 1);
        let ids = model.hinge_ids(0).unwrap();
        let bodies = model.body_ids();
        let order = if case == 2 {
            [1, 2]
        } else if case == 1 {
            [2, 1]
        } else {
            [1, 0]
        };
        assert_eq!(ids[1..], order.map(|i| bodies[i]));
        assert!(model.hinge_ids(1).is_none());
        let mut sim = model.simulation().unwrap();
        assert_eq!(sim.hinge_reaction(0), Some(Wrench::default()));
        assert!(sim.hinge_reaction(1).is_none());
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, case, false, step);
            if step != 4 {
                continue;
            }
            let saved = sim.checkpoint_json().unwrap();
            if let Some(dir) = std::env::var_os("ARCHIVE_HINGE_OUT") {
                std::fs::write(
                    std::path::PathBuf::from(dir).join(format!("archive-hinge-resume-{case}.json")),
                    &saved,
                )
                .unwrap();
            }
            for checkpoint in [RESUME[case], &saved] {
                assert!(SystemArchive::parse(checkpoint).is_none());
                let restored = SystemArchive::from_checkpoint(checkpoint).unwrap();
                assert_eq!(restored.hinge_ids(0), Some(ids));
                let mut resumed = restored.simulation().unwrap();
                assert_eq!(resumed.hinge_reaction(0), Some(Wrench::default()));
                for k in 5..=8 {
                    resumed.step(DT).unwrap();
                    compare(&resumed, case, true, k);
                }
                assert!(resumed.checkpoint_json().is_some());
            }
            let previous = sim.hinge_reaction(0);
            assert!(sim.step(-DT).is_none());
            assert_eq!(sim.hinge_reaction(0), previous);
            assert_eq!(sim.checkpoint_json().unwrap(), saved);
        }
    }
}

#[test]
fn passive_mate_masks_and_motor_fields_are_strict() {
    for (old, new) in [
        ("\"c_rz\":false", "\"c_rz\":true"),
        ("\"c_ry\":true", "\"c_ry\":false"),
        ("\"c_z\":true", "\"c_z\":false"),
        ("\"c_rz\":false", "\"c_rz\":false,\"mrot\":0"),
        (
            "\"c_rz\":false",
            "\"c_rz\":false,\"avoid_angle_drift\":true",
        ),
        ("\"_version_ChLinkMateGeneric\":0,", ""),
    ] {
        let doc = INITIAL[0].split_whitespace().collect::<String>();
        let invalid = doc.replacen(old, new, 1);
        assert_ne!(invalid, doc);
        assert!(SystemArchive::parse(&invalid).is_none());
    }
}

#[test]
fn free_pendulum_reacts_on_the_support_without_a_drive() {
    let mut sim = SystemArchive::parse(INITIAL[0])
        .unwrap()
        .simulation()
        .unwrap();
    sim.step(DT).unwrap();
    let b = &sim.bodies()[1];
    let reaction = sim.hinge_reaction(0).unwrap();
    let gravity = -9.8;
    // A unit mass, a half-metre arm and Izz = 0.25 put half the
    // weight on the support at the first, horizontal configuration.
    assert!((reaction.force.y - gravity / 2.).abs() < 1e-12);
    assert!((b.velocity.y / DT + reaction.force.y - gravity).abs() < 1e-12);
    assert!((0.25 * b.angular_velocity.z / DT - 0.5 * reaction.force.y).abs() < 1e-12);
    assert!(sim.torque(0).is_none());
}

#[test]
fn edits_and_metadata_follow_the_correct_link() {
    let text = INITIAL[2]
        .split_whitespace()
        .collect::<String>()
        .replace("ChFunctionRamp", "ChFunctionConst")
        .replace("\"m_y0\":0.5,\"m_ang_coeff\":-24", "\"m_constant\":0.5");
    let mut doc = SystemArchive::parse(&text).unwrap();
    let hinge = doc.hinge_ids(0).unwrap()[0];
    let [motor, _, _, function] = doc.motor_ids(0).unwrap();
    assert!(doc.set_tag(hinge, -12));
    assert!(doc.set_tag(motor, 39));
    assert!(doc.set_constant(function, -0.75));
    assert_eq!(doc.item(hinge).unwrap().tag, -12);
    assert_eq!(doc.item(motor).unwrap().tag, 39);
    let mut sim = doc.simulation().unwrap();
    sim.step(DT).unwrap();
    assert!((sim.bodies()[1].angular_velocity.z + 0.75).abs() < 1e-10);
}
