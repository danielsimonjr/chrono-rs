//! Passive revolute mates and a driven pendulum from archive-hinge.sh.
use chrono_rs::chrono_archive::{
    inspect_archive, MotorKind, Simulation, SystemArchive, SystemSettingsArchive,
};
use chrono_rs::math::{Vec3, Wrench};
use chrono_rs::physics::{Body, ContactLoad, Smc, SmcAdhesion, SmcModel, System};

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

const TSDA: [&str; 3] = [
    include_str!("archive-tsda-0.json"),
    include_str!("archive-tsda-1.json"),
    include_str!("archive-tsda-2.json"),
];
const TSDA_RESUME: [&str; 3] = [
    include_str!("archive-tsda-resume-0.json"),
    include_str!("archive-tsda-resume-1.json"),
    include_str!("archive-tsda-resume-2.json"),
];

const SMC: [&str; 3] = [
    include_str!("archive-smc-0.json"),
    include_str!("archive-smc-1.json"),
    include_str!("archive-smc-2.json"),
];
const SMC_RESUME: [&str; 3] = [
    include_str!("archive-smc-resume-0.json"),
    include_str!("archive-smc-resume-1.json"),
    include_str!("archive-smc-resume-2.json"),
];

const AUXREF: [&str; 3] = [
    include_str!("archive-auxref-0.json"),
    include_str!("archive-auxref-1.json"),
    include_str!("archive-auxref-2.json"),
];
const AUXREF_RESUME: [&str; 3] = [
    include_str!("archive-auxref-resume-0.json"),
    include_str!("archive-auxref-resume-1.json"),
    include_str!("archive-auxref-resume-2.json"),
];

const MARKER: [&str; 3] = [
    include_str!("archive-marker-0.json"),
    include_str!("archive-marker-1.json"),
    include_str!("archive-marker-2.json"),
];
const MARKER_RESUME: [&str; 3] = [
    include_str!("archive-marker-resume-0.json"),
    include_str!("archive-marker-resume-1.json"),
    include_str!("archive-marker-resume-2.json"),
];

const REVOLUTE: [&str; 3] = [
    include_str!("archive-revolute-0.json"),
    include_str!("archive-revolute-1.json"),
    include_str!("archive-revolute-2.json"),
];
const REVOLUTE_RESUME: [&str; 3] = [
    include_str!("archive-revolute-resume-0.json"),
    include_str!("archive-revolute-resume-1.json"),
    include_str!("archive-revolute-resume-2.json"),
];

const LOCK: [&str; 3] = [
    include_str!("archive-lock-0.json"),
    include_str!("archive-lock-1.json"),
    include_str!("archive-lock-2.json"),
];
const LOCK_RESUME: [&str; 3] = [
    include_str!("archive-lock-resume-0.json"),
    include_str!("archive-lock-resume-1.json"),
    include_str!("archive-lock-resume-2.json"),
];
const SLIDER: [&str; 3] = [
    include_str!("archive-slider-0.json"),
    include_str!("archive-slider-1.json"),
    include_str!("archive-slider-2.json"),
];
const SLIDER_RESUME: [&str; 3] = [
    include_str!("archive-slider-resume-0.json"),
    include_str!("archive-slider-resume-1.json"),
    include_str!("archive-slider-resume-2.json"),
];
const SPHERICAL: [&str; 3] = [
    include_str!("archive-spherical-0.json"),
    include_str!("archive-spherical-1.json"),
    include_str!("archive-spherical-2.json"),
];
const SPHERICAL_RESUME: [&str; 3] = [
    include_str!("archive-spherical-resume-0.json"),
    include_str!("archive-spherical-resume-1.json"),
    include_str!("archive-spherical-resume-2.json"),
];

const TORQUE: [&str; 3] = [
    include_str!("archive-torque-0.json"),
    include_str!("archive-torque-1.json"),
    include_str!("archive-torque-2.json"),
];
const TORQUE_RESUME: [&str; 3] = [
    include_str!("archive-torque-resume-0.json"),
    include_str!("archive-torque-resume-1.json"),
    include_str!("archive-torque-resume-2.json"),
];

fn reaction(sim: &Simulation, case: usize, name: &str) -> Wrench {
    if name == "torque" {
        sim.torque_motor_state(usize::from(case == 1))
            .unwrap()
            .reaction
    } else if name == "slider" {
        sim.slider_reaction(0).unwrap()
    } else if name == "spherical" {
        sim.spherical_reaction(0).unwrap()
    } else {
        sim.hinge_reaction(0).unwrap()
    }
}

// Feed the effective archive law to a separate pair with known kinematics.
// The C++ reference evaluates the original force algorithm on the loaded sys.
fn sphere_probe(smc: Smc, step: usize) -> ContactLoad {
    let mut world = System::new(Vec3::ZERO);
    // This test checks the analytic contact path, not the Bullet default.
    world.mesh_contact_mode = chrono_rs::physics::MeshContactMode::Auto;
    assert!(world.set_smc(Some(smc)));
    for i in 0..2 {
        let mut sphere = Body::new(
            if i == 0 { 2. } else { 6. },
            Vec3::Z * (i as f64 * 63. / 64.),
        )
        .unwrap();
        sphere.radius = 0.5;
        sphere.fixed = i == 0;
        sphere.smc_material.adhesion = 2.;
        sphere.smc_material.adhesion_dmt = 3.;
        if i == 1 {
            sphere.velocity = Vec3::new(0.125, step as f64 / 32., -0.25);
        }
        world.add_body(sphere);
    }
    world.step(DT).unwrap();
    world.contact_load(1).unwrap()
}

fn compare(
    sim: &Simulation,
    case: usize,
    restart: bool,
    step: usize,
    data: &str,
    name: &str,
    settings: Option<Smc>,
) {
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
            "torque" => 56,
            "tsda" | "revolute" => 63,
            "lock" | "slider" => 139,
            "spherical" => 135,
            "smc" => 69,
            "auxref" => 101,
            "marker" => 177,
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
    } = reaction(sim, case, name);
    let speed_motor = usize::from(case == 2 && name == "torque");
    let drive = if case == 0 {
        0.
    } else {
        sim.torque(speed_motor).unwrap()
    };
    values.extend([drive, f.x, f.y, f.z, t.x, t.y, t.z]);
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
    if matches!(
        name,
        "loads"
            | "spring"
            | "torque"
            | "tsda"
            | "smc"
            | "auxref"
            | "marker"
            | "revolute"
            | "lock"
            | "slider"
            | "spherical"
    ) {
        let load = sim.applied_load(sim.bodies().len() - 1).unwrap();
        let (f, t) = (load.force, load.torque);
        values.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
    }
    if matches!(
        name,
        "spring" | "torque" | "tsda" | "smc" | "auxref" | "marker" | "revolute" | "lock" | "slider"
    ) {
        let s = sim.spring_state(0).unwrap();
        values.extend([s.angle, s.deformation, s.speed, s.torque]);
    }
    if name == "torque" {
        let i = usize::from(case == 1);
        let motor = sim.torque_motor_state(i).unwrap();
        assert_eq!(sim.torque(i), Some(motor.torque));
        values.extend([motor.torque, motor.angle, motor.speed]);
    }
    if matches!(
        name,
        "tsda" | "smc" | "auxref" | "marker" | "revolute" | "lock" | "slider" | "spherical"
    ) {
        let s = sim.linear_spring_state(0).unwrap();
        values.extend([s.length, s.deformation, s.speed, s.force]);
        for p in s.points {
            values.extend([p.x, p.y, p.z]);
        }
    }
    let mut push_motion = |motion: chrono_rs::kinematics::MovingFrame| {
        let p = motion.frame.position;
        let q = motion.frame.rotation;
        values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        for v in [
            motion.velocity,
            motion.angular_velocity,
            motion.acceleration,
            motion.angular_acceleration,
        ] {
            values.extend([v.x, v.y, v.z]);
        }
    };
    if name == "auxref" {
        for index in sim.bodies().len() - 2..sim.bodies().len() {
            push_motion(sim.reference_frame(index).unwrap());
        }
    }
    if matches!(name, "marker" | "lock" | "slider" | "spherical") {
        for i in 0..if name == "marker" { 3 } else { 2 } {
            let (local, world) = sim.marker_frame(i).unwrap();
            push_motion(local);
            push_motion(world);
        }
    }
    if let Some(settings) = settings {
        let ContactLoad {
            force: f,
            torque: t,
        } = sphere_probe(settings, step);
        values.extend([f.x, f.y, f.z, t.x, t.y, t.z]);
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

#[test]
fn torque_drive_spindle_and_outgoing_command() {
    replay(
        "torque",
        &TORQUE,
        &TORQUE_RESUME,
        include_str!("archive-torque.csv"),
    );
}

#[test]
fn reject_inconsistent_torque_motor_records() {
    let raw = TORQUE[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""c_rz":false"#, r#""c_rz":true"#),
        (r#""c_z":true"#, r#""c_z":false"#),
        (r#""mrot":0"#, r#""rot_offset":0,"mrot":0"#),
        (r#""mrot":0"#, r#""avoid_angle_drift":false,"mrot":0"#),
        (r#""_version_ChLinkMotorRotationTorque":0,"#, ""),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
}

fn replay(name: &str, initial: &[&str], snapshots: &[&str], data: &str) {
    assert_eq!(data.lines().count(), 36);
    for (case, text) in initial.iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        let torque = name == "torque";
        let index = usize::from(case == 1);
        assert_eq!(
            model.motor_count(),
            usize::from(case != 0) + usize::from(torque)
        );
        let slider = name == "slider";
        let spherical = name == "spherical";
        assert_eq!(
            model.hinge_count(),
            usize::from(!torque && !slider && !spherical)
        );
        assert_eq!(model.spherical_count(), usize::from(spherical));
        assert!(model.spherical_ids(model.spherical_count()).is_none());
        assert!(model
            .spherical_marker_ids(model.spherical_count())
            .is_none());
        assert_eq!(model.slider_count(), usize::from(slider));
        assert!(model.slider_ids(model.slider_count()).is_none());
        assert!(model.slider_marker_ids(model.slider_count()).is_none());
        assert_eq!(
            model.spring_count(),
            usize::from(matches!(
                name,
                "spring"
                    | "torque"
                    | "tsda"
                    | "smc"
                    | "auxref"
                    | "marker"
                    | "revolute"
                    | "lock"
                    | "slider"
            ))
        );
        assert!(model.spring_ids(model.spring_count()).is_none());
        assert_eq!(
            model.linear_spring_count(),
            usize::from(matches!(
                name,
                "tsda" | "smc" | "auxref" | "marker" | "revolute" | "lock" | "slider" | "spherical"
            ))
        );
        assert!(model
            .linear_spring_ids(model.linear_spring_count())
            .is_none());
        let endpoints = |m: &SystemArchive| {
            if torque {
                assert_eq!(m.motor_kind(index), Some(MotorKind::Torque));
                let [id, a, b, _] = m.motor_ids(index).unwrap();
                [id, a, b]
            } else if slider {
                m.slider_ids(0).unwrap()
            } else if spherical {
                m.spherical_ids(0).unwrap()
            } else {
                m.hinge_ids(0).unwrap()
            }
        };
        let ids = endpoints(&model);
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
        assert_eq!(reaction(&sim, case, name), Wrench::default());
        if torque {
            assert_eq!(sim.torque(index), Some(1.5));
            assert!(sim.hinge_reaction(0).is_none());
        }
        if case != 0 {
            assert!(sim
                .torque_motor_state(usize::from(torque && case == 2))
                .is_none());
        }
        assert!(sim.hinge_reaction(model.hinge_count()).is_none());
        assert!(sim.slider_reaction(model.slider_count()).is_none());
        assert!(sim.spherical_reaction(model.spherical_count()).is_none());
        assert!(sim.spring_state(model.spring_count()).is_none());
        assert!(sim
            .linear_spring_state(model.linear_spring_count())
            .is_none());
        for step in 1..=8 {
            sim.step(DT).unwrap();
            compare(&sim, case, false, step, data, name, model.smc());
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
                assert_eq!(endpoints(&restored), ids);
                assert_eq!(restored.slider_marker_ids(0), model.slider_marker_ids(0));
                assert_eq!(
                    restored.spherical_marker_ids(0),
                    model.spherical_marker_ids(0)
                );
                assert_eq!(restored.smc(), model.smc());
                assert_eq!(restored.linear_spring_ids(0), model.linear_spring_ids(0));
                let mut resumed = restored.simulation().unwrap();
                assert_eq!(reaction(&resumed, case, name), Wrench::default());
                if torque {
                    assert_eq!(resumed.torque(index), Some(-0.5));
                }
                for k in 5..=8 {
                    resumed.step(DT).unwrap();
                    compare(&resumed, case, true, k, data, name, restored.smc());
                }
                assert!(resumed.checkpoint_json().is_some());
            }
            let previous = reaction(&sim, case, name);
            assert!(sim.step(-DT).is_none());
            assert_eq!(reaction(&sim, case, name), previous);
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

#[test]
fn off_center_axial_loads_preserve_endpoints_and_rest_lengths() {
    replay(
        "tsda",
        &TSDA,
        &TSDA_RESUME,
        include_str!("archive-tsda.csv"),
    );
    for (case, text) in TSDA.into_iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        let [link, a, b] = model.linear_spring_ids(0).unwrap();
        let bodies = model.body_ids();
        let order = [[0, 1], [2, 1], [0, 2]][case];
        assert_eq!([a, b], order.map(|i| bodies[i]));
        assert_eq!(model.item(link).unwrap().class.name, "ChLinkTSDA");
        let mut sim = model.simulation().unwrap();
        let initial = sim.linear_spring_state(0).unwrap();
        if case == 0 {
            assert!(initial.deformation.abs() < 1e-14);
        }
        assert_eq!(initial.force > 0., case != 2);
        sim.step(DT).unwrap();
        let s = sim.linear_spring_state(0).unwrap();
        assert!((s.length - s.deformation - (initial.length - initial.deformation)).abs() < 1e-14);
        assert!((s.force - (1.5 - 24. * s.deformation - 2. * s.speed)).abs() < 1e-14);
        assert!(sim.step(-DT).is_none());
        assert_eq!(sim.linear_spring_state(0), Some(s));
    }
}

#[test]
fn reject_stiff_and_inconsistent_translational_springs() {
    let raw = TSDA[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""m_stiff":false"#, r#""m_stiff":true"#),
        (r#""m_length_dt":0"#, r#""m_length_dt":1"#),
        (r#""m_k":24"#, r#""m_k":-24"#),
        (r#""m_aloc1":{"x":-0.125"#, r#""m_aloc1":{"x":1"#),
        (r#""_version_ChLinkTSDA":0,"#, ""),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
}

#[test]
fn outgoing_axial_load_overflow_rolls_back_the_entire_step() {
    let raw = TSDA[0].split_whitespace().collect::<String>().replacen(
        r#""m_f":1.5"#,
        r#""m_f":32000"#,
        1,
    );
    let simulation = |text| SystemArchive::parse(text).unwrap().simulation().unwrap();
    let mut reference = simulation(&raw);
    reference.step(DT).unwrap();
    assert!(reference.linear_spring_state(0).unwrap().speed > 2.);
    // Incoming length rate is zero, so the same trial velocity is reached.
    // Only the subsequent damping force overflows.
    let mut sim = simulation(&raw.replacen(r#""m_r":2"#, r#""m_r":1.79e308"#, 1));
    let initial = sim.linear_spring_state(0).unwrap();
    assert_eq!(initial.speed, 0.);
    assert!(sim.step(DT).is_none());
    assert_eq!(sim.time(), 0.);
    assert_eq!(sim.linear_spring_state(0), Some(initial));
    assert_eq!(sim.hinge_reaction(0), Some(Wrench::default()));
    assert!(sim.checkpoint_json().is_none());
}

#[test]
fn smc_system_roundtrip_and_contact_force_probe() {
    replay("smc", &SMC, &SMC_RESUME, include_str!("archive-smc.csv"));
    for (id, text) in SMC.into_iter().enumerate() {
        let source = SystemArchive::parse(text).unwrap();
        let mut doc = SystemSettingsArchive::from_json(text).unwrap();
        let law = source.smc().unwrap();
        assert_eq!(Some(law), doc.smc());
        assert_eq!(
            law.model,
            [SmcModel::Hooke, SmcModel::Hertz, SmcModel::PlainCoulomb][id]
        );
        assert_eq!(
            law.adhesion,
            [SmcAdhesion::Dmt, SmcAdhesion::Constant, SmcAdhesion::Perko][id]
        );
        assert_eq!(law.one_step, id != 2);
        assert_eq!(law.use_material_properties, id == 0);
        assert_eq!(law.impact_velocity, 1.5 + id as f64);
        let edited = Smc {
            model: SmcModel::Flores,
            use_material_properties: !law.use_material_properties,
            adhesion: [SmcAdhesion::Constant, SmcAdhesion::Perko, SmcAdhesion::Dmt][id],
            one_step: id != 0,
            slip_threshold: 1. / 16.,
            impact_velocity: 2.,
            effective_radius: None,
        };
        assert!(doc.set_smc(edited));
        let saved = doc.to_json().unwrap();
        if let Some(dir) = std::env::var_os("ARCHIVE_HINGE_OUT") {
            std::fs::write(
                std::path::PathBuf::from(dir).join(format!("archive-smc-settings-{id}.json")),
                &saved,
            )
            .unwrap();
        }
        assert_eq!(saved.contains("MultiStep"), id == 1);
        let reloaded = SystemArchive::parse(&saved).unwrap();
        assert_eq!(reloaded.smc(), Some(edited));
        assert_eq!(reloaded.body_ids(), source.body_ids());
        assert!(!doc.set_smc(Smc {
            effective_radius: Some(1.),
            ..edited
        }));
        assert_eq!(doc.to_json().unwrap(), saved);
    }
    let mut nsc = SystemSettingsArchive::from_json(INITIAL[1]).unwrap();
    assert_eq!(nsc.smc(), None);
    assert!(!nsc.set_smc(Smc::default()));
}

#[test]
fn reject_mixed_or_invalid_system_kinds() {
    let raw = SMC[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (
            r#""_version_ChSystemSMC":0"#,
            r#""_version_ChSystemSMC":0,"_version_ChSystemNSC":0"#,
        ),
        ("_version_ChSystemSMC", "_version_ChSystemNSC"),
        ("Hooke", "Unknown"),
        (
            r#""m_minSlipVelocity":0.03125"#,
            r#""m_minSlipVelocity":-1"#,
        ),
        (r#""m_use_mat_props":true,"#, ""),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
        assert!(SystemSettingsArchive::from_json(&invalid).is_none());
    }
}

#[test]
fn auxiliary_motion_tracks_chrono_scatter_order() {
    replay(
        "auxref",
        &AUXREF,
        &AUXREF_RESUME,
        include_str!("archive-auxref.csv"),
    );
    let archive = SystemArchive::parse(AUXREF[1]).unwrap();
    for (i, &id) in archive.body_ids().iter().enumerate() {
        assert_eq!(
            archive.item(id).unwrap().class.name,
            if i == 0 { "ChBody" } else { "ChBodyAuxRef" }
        );
    }
    let mut live = archive.simulation().unwrap();
    assert!(live.reference_frame(3).is_none());
    assert_eq!(
        live.reference_frame(0),
        Some(live.bodies()[0].moving_frame())
    );
    assert_eq!(
        live.bodies()[2].reference_to_com.position,
        Vec3::new(0.125, -0.25, 0.5)
    );
    live.step(DT).unwrap();
    let cached = live.reference_frame(2).unwrap();
    let fresh = live.bodies()[2].reference_moving_frame();
    assert_eq!(cached.frame, fresh.frame);
    assert_eq!(cached.velocity, fresh.velocity);
    assert_eq!(cached.angular_acceleration, Vec3::ZERO);
    assert!(fresh.angular_acceleration.norm() > 1.);
    for _ in 1..4 {
        live.step(DT).unwrap();
    }
    let saved = live.checkpoint_json().unwrap();
    let restored = SystemArchive::from_checkpoint(&saved)
        .unwrap()
        .simulation()
        .unwrap();
    let now = live.reference_frame(2).unwrap();
    let after = restored.reference_frame(2).unwrap();
    assert!((now.acceleration - after.acceleration).norm() < 1e-11);
    assert!((now.angular_acceleration - after.angular_acceleration).norm() < 1e-11);
    assert!(live.step(-DT).is_none());
    assert_eq!(live.reference_frame(2), Some(now));
}

#[test]
fn auxiliary_frames_cannot_move_relative_to_the_com() {
    let raw = AUXREF[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""_version_ChBodyAuxRef":0,"#, ""),
        (
            r#""ref_to_com":{"m_csys":{"pos":{"x":-0.25"#,
            r#""ref_to_com":{"m_csys":{"pos":{"x":0.125"#,
        ),
        (
            r#""ref_to_abs":{"m_csys":{"pos":{"x":-0.25"#,
            r#""ref_to_abs":{"m_csys":{"pos":{"x":0.25"#,
        ),
        (
            r#""ChBodyAuxRef","_reference_ID""#,
            r#""ChBody","_reference_ID""#,
        ),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(raw, invalid, "{old}");
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
}

#[test]
fn body_markers_recover_shared_laws_and_moving_frames() {
    replay(
        "marker",
        &MARKER,
        &MARKER_RESUME,
        include_str!("archive-marker.csv"),
    );
    let model = SystemArchive::parse(MARKER[0]).unwrap();
    assert_eq!(model.marker_count(), 3);
    for (i, id) in [1000000002, 1000000008, 1000000013].into_iter().enumerate() {
        assert_eq!(
            model.marker_ids(i),
            Some([id, model.body_ids()[usize::from(i > 0)]])
        );
    }
    assert_eq!(model.marker_ids(3), None);
    let mut sim = model.simulation().unwrap();
    assert_eq!(sim.marker_frame(3), None);
    assert_eq!(sim.marker_frame(0).unwrap().0.velocity, Vec3::ZERO);
    sim.step(DT).unwrap();
    let carrier = sim.marker_frame(0).unwrap();
    let bob = sim.marker_frame(2).unwrap();
    assert_eq!(carrier.0.velocity.x, -0.625);
    assert_eq!(bob.0.velocity.z, carrier.0.velocity.x);
    assert!(bob.0.angular_velocity.y > 11.);
    assert_eq!(sim.marker_frame(1).unwrap().0.velocity, Vec3::ZERO);
    assert!(sim.step(-DT).is_none());
    assert_eq!(sim.marker_frame(2), Some(bob));
}

#[test]
fn reject_inconsistent_marker_owner_motion_or_rotation_rate() {
    let raw = MARKER[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""_version_ChMarker":0,"#, ""),
        (
            r#""m_motion_type":"FUNCTIONS""#,
            r#""m_motion_type":"EXTERNAL""#,
        ),
        (
            r#""m_motion_axis":{"x":0,"y":0,"z":1}"#,
            r#""m_motion_axis":{"x":0,"y":0,"z":0}"#,
        ),
        (
            r#""m_body":{"_type":"ChBody","_reference_ID":1000000001}"#,
            r#""m_body":{"_type":"ChBody","_reference_ID":1000000007}"#,
        ),
        (
            r#""m_motion_Z":{"_type":"ChFunctionRamp","_reference_ID":1000000003}"#,
            r#""m_motion_Z":{"_type":"ChFunctionRamp","_reference_ID":1000000004}"#,
        ),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
    let saved = MARKER_RESUME[0].split_whitespace().collect::<String>();
    let (before, after) = saved.split_once(r#""m_name":"carrier""#).unwrap();
    let after = after.replacen(r#""e0":0,"#, r#""e0":1,"#, 1);
    let broken = format!(r#"{before}"m_name":"carrier"{after}"#);
    assert_ne!(broken, saved);
    assert!(SystemArchive::from_checkpoint(&broken).is_none());
}

#[test]
fn direct_revolute_uses_world_rows_and_the_second_marker_reaction() {
    replay(
        "revolute",
        &REVOLUTE,
        &REVOLUTE_RESUME,
        include_str!("archive-revolute.csv"),
    );
    let model = SystemArchive::parse(REVOLUTE[2]).unwrap();
    let [hinge, _, _] = model.hinge_ids(0).unwrap();
    assert_eq!(model.item(hinge).unwrap().class.name, "ChLinkRevolute");
    let mut sim = model.simulation().unwrap();
    for _ in 0..8 {
        sim.step(DT).unwrap();
        // The application point is frame 2 even at nonzero drift. There
        // is no axial torque from a force applied at a different point.
        let reaction = sim.hinge_reaction(0).unwrap();
        assert!(reaction.torque.z.abs() < 1e-12);
    }
}

#[test]
fn direct_revolute_rejects_masks_and_inconsistent_orbits() {
    let raw = REVOLUTE[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""_version_ChLinkRevolute":0,"#, ""),
        (
            r#""_version_ChLinkRevolute":0,"#,
            r#""_version_ChLinkRevolute":0,"c_rz":false,"#,
        ),
        (
            r#""_version_ChLinkRevolute":0,"#,
            r#""_version_ChLinkRevolute":0,"mrot":0,"#,
        ),
        (
            r#""_type":"ChLinkRevolute""#,
            r#""_type":"ChLinkMateGeneric""#,
        ),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
    let saved = REVOLUTE_RESUME[0].split_whitespace().collect::<String>();
    let invalid = saved.replacen(
        r#""m_frame1":{"m_csys":{"pos":{"x":-0.375"#,
        r#""m_frame1":{"m_csys":{"pos":{"x":-0.25"#,
        1,
    );
    assert_ne!(invalid, saved);
    assert!(SystemArchive::from_checkpoint(&invalid).is_none());
}

#[test]
fn lock_revolute_preserves_marker_order_and_mask() {
    replay(
        "lock",
        &LOCK,
        &LOCK_RESUME,
        include_str!("archive-lock.csv"),
    );
    for (case, text) in LOCK.iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        assert_eq!(model.marker_count(), 2);
        let [id, a, b] = model.hinge_ids(0).unwrap();
        assert_eq!(model.item(id).unwrap().class.name, "ChLinkLockRevolute");
        let markers = model.hinge_marker_ids(0).unwrap();
        let first = usize::from(case != 2);
        assert_eq!(model.marker_ids(first), Some([markers[0], a]));
        assert_eq!(model.marker_ids(1 - first), Some([markers[1], b]));
        assert_eq!(model.hinge_marker_ids(1), None);
        let mut sim = model.simulation().unwrap();
        sim.step(DT).unwrap();
        let saved = SystemArchive::from_checkpoint(&sim.checkpoint_json().unwrap()).unwrap();
        assert_eq!(saved.hinge_marker_ids(0), Some(markers));
        let uses = inspect_archive(text).unwrap();
        let count = |name: &str| {
            uses.iter()
                .find(|u| u.class.name == name)
                .unwrap()
                .definitions
        };
        assert_eq!(count("ChConstraintTwoBodies"), 7);
        assert_eq!(count("ChLinkLockRevolute"), 1);
        assert_eq!(count("ChMarker"), 2);
    }
    for text in [REVOLUTE[0], INITIAL[0]] {
        assert!(SystemArchive::parse(text)
            .unwrap()
            .hinge_marker_ids(0)
            .is_none());
    }
}

#[test]
fn lock_revolute_rejects_moving_reparented_or_nonstandard_constraints() {
    let raw = LOCK[0].split_whitespace().collect::<String>();
    for (old, new) in [
        (r#""_version_ChLinkLock":0,"#, ""),
        (r#""_version_ChLinkMaskLF":0,"#, ""),
        (r#""_version_ChConstraintTwoBodies":0,"#, ""),
        (
            r#""marker1":{"_type":"ChMarker","_reference_ID":1000000008}"#,
            r#""marker1":{"_type":"ChMarker","_reference_ID":1000000002}"#,
        ),
        (r#""link_type":"REVOLUTE""#, r#""link_type":"SPHERICAL""#),
        (r#""cfm_i":0"#, r#""cfm_i":0.25"#),
        (r#""redundant":false"#, r#""redundant":true"#),
        (r#""mode":"FREE""#, r#""mode":"LOCK""#),
        (r#""mode":"LOCK""#, r#""mode":"FREE""#),
        (r#""m_constant":0"#, r#""m_constant":0.125"#),
        (r#""d_restlength":0"#, r#""d_restlength":1"#),
    ] {
        let invalid = raw.replacen(old, new, 1);
        assert_ne!(invalid, raw);
        assert!(SystemArchive::parse(&invalid).is_none(), "{old}");
    }
}

#[test]
fn inclined_slider_with_free_travel_and_locked_rotation() {
    replay(
        "slider",
        &SLIDER,
        &SLIDER_RESUME,
        include_str!("archive-slider.csv"),
    );
    for (case, text) in SLIDER.iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        let [id, a, b] = model.slider_ids(0).unwrap();
        assert_eq!(model.item(id).unwrap().class.name, "ChLinkLockPrismatic");
        let [m1, m2] = model.slider_marker_ids(0).unwrap();
        let first = usize::from(case != 2);
        assert_eq!(model.marker_ids(first), Some([m1, a]));
        assert_eq!(model.marker_ids(1 - first), Some([m2, b]));
        let mut sim = model.simulation().unwrap();
        for _ in 0..8 {
            sim.step(DT).unwrap();
            assert!(sim.checkpoint_json().is_some());
        }
        let a = sim.marker_frame(first).unwrap().1;
        let b = sim.marker_frame(1 - first).unwrap().1;
        let gap = b
            .frame
            .rotation
            .conjugate()
            .rotate(a.frame.position - b.frame.position);
        assert!(gap.z.abs() > 1e-6);
        assert!(gap.x.hypot(gap.y) < 1e-4);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-11);
        let reaction = sim.slider_reaction(0).unwrap();
        assert_eq!(reaction.force.z, 0.);
        assert!(reaction.torque.z.abs() > 1e-3);
    }
    for (a, b) in [
        ("PRISMATIC", "REVOLUTE"),
        ("ChLinkLockPrismatic", "ChLinkLockRevolute"),
        (r#""mode":"FREE""#, r#""mode":"LOCK""#),
    ] {
        let input = SLIDER[0].split_whitespace().collect::<String>();
        let invalid = input.replacen(a, b, 1);
        assert_ne!(invalid, input);
        assert!(SystemArchive::parse(&invalid).is_none());
    }
}

#[test]
fn spherical_joint_has_free_spin_and_only_a_force_moment() {
    replay(
        "spherical",
        &SPHERICAL,
        &SPHERICAL_RESUME,
        include_str!("archive-spherical.csv"),
    );
    for (case, text) in SPHERICAL.iter().enumerate() {
        let model = SystemArchive::parse(text).unwrap();
        let [id, a, b] = model.spherical_ids(0).unwrap();
        assert_eq!(model.item(id).unwrap().class.name, "ChLinkLockSpherical");
        let [m1, m2] = model.spherical_marker_ids(0).unwrap();
        let first = usize::from(case != 2);
        assert_eq!(model.marker_ids(first), Some([m1, a]));
        assert_eq!(model.marker_ids(1 - first), Some([m2, b]));
        let mut sim = model.simulation().unwrap();
        for _ in 0..8 {
            sim.step(DT).unwrap();
            assert!(sim.checkpoint_json().is_some());
        }
        let a = sim.marker_frame(first).unwrap().1;
        let b = sim.marker_frame(1 - first).unwrap().1;
        let local = b.frame.rotation.conjugate();
        let gap = local.rotate(a.frame.position - b.frame.position);
        let spin = local.rotate(a.angular_velocity - b.angular_velocity);
        assert!(spin.x.hypot(spin.y) > 1e-3);
        assert!(spin.z.abs() > 1e-3);
        let reaction = sim.spherical_reaction(0).unwrap();
        assert!(reaction.torque.norm() > 1e-8);
        assert!((gap.cross(reaction.force) - reaction.torque).norm() < 1e-12);
    }
    for (a, b) in [
        ("SPHERICAL", "PRISMATIC"),
        ("ChLinkLockSpherical", "ChLinkLockRevolute"),
        (r#""mode":"FREE""#, r#""mode":"LOCK""#),
    ] {
        let input = SPHERICAL[0].split_whitespace().collect::<String>();
        let invalid = input.replacen(a, b, 1);
        assert_ne!(invalid, input);
        assert!(SystemArchive::parse(&invalid).is_none());
    }
}
