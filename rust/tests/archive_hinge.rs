//! Passive revolute mates and a driven pendulum from archive-hinge.sh.
use chrono_rs::chrono_archive::{inspect_archive, Simulation, SystemArchive};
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

const TILTED: [&str; 3] = [
    include_str!("archive-tilted-0.json"),
    include_str!("archive-tilted-1.json"),
    include_str!("archive-tilted-2.json"),
];
const TILTED_RESUME: [&str; 3] = [
    include_str!("archive-tilted-resume-0.json"),
    include_str!("archive-tilted-resume-1.json"),
    include_str!("archive-tilted-resume-2.json"),
];

const LOADS: [&str; 3] = [
    include_str!("archive-loads-0.json"),
    include_str!("archive-loads-1.json"),
    include_str!("archive-loads-2.json"),
];
const LOADS_RESUME: [&str; 3] = [
    include_str!("archive-loads-resume-0.json"),
    include_str!("archive-loads-resume-1.json"),
    include_str!("archive-loads-resume-2.json"),
];

const SPRING: [&str; 3] = [
    include_str!("archive-spring-0.json"),
    include_str!("archive-spring-1.json"),
    include_str!("archive-spring-2.json"),
];
const SPRING_RESUME: [&str; 3] = [
    include_str!("archive-spring-resume-0.json"),
    include_str!("archive-spring-resume-1.json"),
    include_str!("archive-spring-resume-2.json"),
];

fn compare(sim: &Simulation, case: usize, restart: bool, step: usize, data: &str, name: &str) {
    let line = case * 12 + if restart { step + 3 } else { step - 1 };
    let row = data
        .lines()
        .nth(line)
        .unwrap()
        .split(',')
        .map(|s| s.parse::<f64>().unwrap())
        .collect::<Vec<_>>();
    assert_eq!(
        row.len(),
        match name {
            "hinge" => 37,
            "tilted" => 43,
            "loads" => 49,
            "spring" => 53,
            _ => unreachable!(),
        }
    );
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
    if name != "hinge" {
        for b in &sim.bodies()[usize::from(case != 0)..] {
            let w = b.orientation.conjugate().rotate(b.angular_velocity);
            let i = b.inertia;
            values.extend([
                (i.z - i.y) * w.y * w.z,
                (i.x - i.z) * w.z * w.x,
                (i.y - i.x) * w.x * w.y,
            ]);
        }
    }
    assert_eq!(sim.applied_load(0), Some(Wrench::default()));
    assert!(sim.applied_load(sim.bodies().len()).is_none());
    if matches!(name, "loads" | "spring") {
        let load = sim.applied_load(sim.bodies().len() - 1).unwrap();
        let (f, t) = (load.force, load.torque);
        values.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
    }
    if name == "spring" {
        let s = sim.spring_state(0).unwrap();
        values.extend([s.angle, s.deformation, s.speed, s.torque]);
    }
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
    replay(
        "hinge",
        &INITIAL,
        &RESUME,
        include_str!("archive-hinge.csv"),
    );
}

#[test]
fn oblique_hinge_and_motor_with_gyroscopic_torques() {
    replay(
        "tilted",
        &TILTED,
        &TILTED_RESUME,
        include_str!("archive-tilted.csv"),
    );
}

#[test]
fn applied_force_torque_and_moving_point() {
    replay(
        "loads",
        &LOADS,
        &LOADS_RESUME,
        include_str!("archive-loads.csv"),
    );
}

#[test]
fn spring_acts_on_mate_or_motor_and_preserves_turns() {
    replay(
        "spring",
        &SPRING,
        &SPRING_RESUME,
        include_str!("archive-spring.csv"),
    );
    let mut model = SystemArchive::parse(SPRING[2]).unwrap();
    let [link, a, b] = model.spring_ids(0).unwrap();
    assert_eq!([a, b], model.body_ids()[..2]);
    assert_eq!(model.item(link).unwrap().class.name, "ChLinkRSDA");
    let motor = model.motor_ids(0).unwrap()[0];
    assert!(model.set_tag(link, 77));
    assert_eq!(model.item(link).unwrap().tag, 77);
    assert_eq!(
        model.item(motor).unwrap().class.name,
        "ChLinkMotorRotationSpeed"
    );
    let mut sim = model.simulation().unwrap();
    let initial = sim.spring_state(0).unwrap();
    assert!((initial.angle + std::f64::consts::TAU).abs() < 1e-13);
    assert!(initial.torque > 2.);
    assert!(sim.step(-DT).is_none());
    assert_eq!(sim.spring_state(0), Some(initial));
    for _ in 0..8 {
        sim.step(DT).unwrap();
    }
    let restored = SystemArchive::from_checkpoint(&sim.checkpoint_json().unwrap()).unwrap();
    let state = restored.simulation().unwrap().spring_state(0).unwrap();
    assert!(state.angle < -std::f64::consts::TAU);
    assert_eq!(state, sim.spring_state(0).unwrap());
}

#[test]
fn reject_stiff_and_inconsistent_spring_records() {
    let raw = SPRING[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""m_stiff":false"#, r#""m_stiff":true"#),
        (r#""m_r":0.375"#, r#""m_r":-0.375"#),
        (r#""m_k":16"#, r#""m_k":-16"#),
        (r#""m_angle_dt":0"#, r#""m_angle_dt":1"#),
        (r#""m_turns":0"#, r#""m_turns":1.5"#),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
}

#[test]
fn validate_force_records_and_load_caches() {
    let classes = inspect_archive(LOADS_RESUME[1]).unwrap();
    let force = classes.iter().find(|c| c.class.name == "ChForce").unwrap();
    assert_eq!((force.definitions, force.references), (2, 0));
    let raw = LOADS_RESUME[1].split_whitespace().collect::<String>();
    for (key, value) in [
        (r#""force_type":"TORQUE""#, r#""force_type":"UNKNOWN""#),
        (
            r#""alignment_frame_type":"WORLD_DIR""#,
            r#""alignment_frame_type":"WORLD""#,
        ),
        (
            r#""reference_frame_type":"BODY""#,
            r#""reference_frame_type":"WORLD""#,
        ),
        (r#""force_magnitude":12"#, r#""force_magnitude":11"#),
        (r#""m_ang_coeff":0.75"#, r#""m_ang_coeff":0.5"#),
        (r#""_version_ChForce":0,"#, ""),
        (r#""_version_ChFunctionConst":0,"#, ""),
    ] {
        let invalid = raw.replacen(key, value, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::from_checkpoint(&invalid).is_none(), "{key}");
    }
}

#[test]
fn failed_outgoing_load_is_atomic() {
    let raw = LOADS[0].split_whitespace().collect::<String>();
    // Finite at t=0. A large slope overflows only after applying magnitude.
    let raw = raw.replacen(r#""m_ang_coeff":-24"#, r#""m_ang_coeff":1e308"#, 1);
    let mut sim = SystemArchive::parse(&raw).unwrap().simulation().unwrap();
    let before = sim.applied_load(1).unwrap();
    assert!(sim.step(0.25).is_none());
    assert_eq!(sim.time(), 0.);
    assert_eq!(sim.hinge_reaction(0), Some(Wrench::default()));
    assert_eq!(sim.applied_load(1), Some(before));
    assert!(sim.checkpoint_json().is_none());
}

fn replay(name: &str, initial: &[&str], snapshots: &[&str], data: &str) {
    assert_eq!(data.lines().count(), 36);
    for (case, text) in initial.iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        assert_eq!(model.motor_count(), usize::from(case != 0));
        assert_eq!(model.hinge_count(), 1);
        assert_eq!(model.spring_count(), usize::from(name == "spring"));
        assert!(model.spring_ids(model.spring_count()).is_none());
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
        assert!(sim.spring_state(model.spring_count()).is_none());
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, case, false, step, data, name);
            if step != 4 {
                continue;
            }
            let saved = sim.checkpoint_json().unwrap();
            if let Some(dir) = std::env::var_os("ARCHIVE_HINGE_OUT") {
                std::fs::write(
                    std::path::PathBuf::from(dir)
                        .join(format!("archive-{name}-resume-{case}.json")),
                    &saved,
                )
                .unwrap();
            }
            for checkpoint in [snapshots[case], &saved] {
                assert!(SystemArchive::parse(checkpoint).is_none());
                let restored = SystemArchive::from_checkpoint(checkpoint).unwrap();
                assert_eq!(restored.hinge_ids(0), Some(ids));
                let mut resumed = restored.simulation().unwrap();
                assert_eq!(resumed.hinge_reaction(0), Some(Wrench::default()));
                for k in 5..=8 {
                    resumed.step(DT).unwrap();
                    compare(&resumed, case, true, k, data, name);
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

#[test]
fn stale_gyro_is_not_an_external_load() {
    let text = TILTED_RESUME[0].split_whitespace().collect::<String>();
    let (before, last) = text.rsplit_once(r#""gyro":{"#).unwrap();
    let (_, after) = last.split_once('}').unwrap();
    let stale = format!(r#"{before}"gyro":{{"x":0,"y":0,"z":0}}{after}"#);
    assert_ne!(text, stale);
    assert!(SystemArchive::from_checkpoint(&stale).is_none());
}

#[test]
fn centered_oblique_motor_uses_projected_inertia() {
    use std::f64::consts::PI;
    let text = include_str!("core-archive-0.json")
        .split_whitespace()
        .collect::<String>()
        .replace(
            r#""inertia":{"rows":3,"columns":3,"data":[1,0,0,0,1,0,0,0,1]"#,
            r#""inertia":{"rows":3,"columns":3,"data":[1,0,0,0,1.25,0,0,0,0.875]"#,
        );
    let (bodies, links) = text.split_once("\"links\":").unwrap();
    let tilted = links.replace(r#""e0":1,"e1":0"#, r#""e0":0.8,"e1":0.6"#);
    let text = format!("{bodies}\"links\":{tilted}");
    let mut sim = SystemArchive::parse(&text).unwrap().simulation().unwrap();
    sim.step(DT).unwrap();
    let inertia = 1.25 * 0.96 * 0.96 + 0.875 * 0.28 * 0.28;
    assert!((sim.torque(0).unwrap() - PI * inertia / DT).abs() < 1e-10);
    let spin = sim.bodies()[1].angular_velocity;
    assert!((spin.y - 0.96 * PI).abs() < 1e-12);
    assert!((spin.z + 0.28 * PI).abs() < 1e-12);
    let saved = sim.checkpoint_json().unwrap();
    let mut resumed = SystemArchive::from_checkpoint(&saved)
        .unwrap()
        .simulation()
        .unwrap();
    resumed.step(DT).unwrap();
    assert!(resumed.torque(0).unwrap().abs() < 1e-10);
}
