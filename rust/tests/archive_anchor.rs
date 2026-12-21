//! Offset rotation motor anchors from ChArchiveOutJSON with C++ pose and reaction traces.
use chrono_rs::chrono_archive::{MotorKind, SystemArchive};
use chrono_rs::math::Vec3;

#[path = "common/archive_angle.rs"]
mod fixture;
use fixture::{check_step, DT};

const MODELS: [&str; 4] = [
    include_str!("archive-anchor-0.json"),
    include_str!("archive-anchor-1.json"),
    include_str!("archive-anchor-2.json"),
    include_str!("archive-anchor-3.json"),
];

#[test]
fn displaced_rotors_follow_chrono_with_both_body_orders() {
    let mut rows = include_str!("archive-anchor.csv").lines();
    for (case, text) in MODELS.iter().enumerate() {
        let original = SystemArchive::parse(text).unwrap();
        let rewritten = original.to_json().unwrap();
        let assembly = SystemArchive::parse(&rewritten).unwrap();
        assert_eq!(assembly.body_ids(), original.body_ids());
        let mut sim = assembly.simulation().unwrap();
        let rotor = usize::from(case != 1);
        let start = sim.bodies()[rotor].position;
        assert_eq!(sim.torque(0), Some(0.));
        for step in 1..=12 {
            sim.step(DT).unwrap();
            check_step(&sim, case, step, &mut rows);
        }
        assert!((sim.bodies()[rotor].position - start).norm() > 1e-4);
        let saved = SystemArchive::from_checkpoint(&sim.checkpoint_json().unwrap()).unwrap();
        let resumed = saved.simulation().unwrap();
        assert_eq!(resumed.time(), sim.time());
        assert_eq!(
            resumed.bodies()[rotor].position,
            sim.bodies()[rotor].position
        );
        assert_eq!(
            resumed.bodies()[rotor].velocity,
            sim.bodies()[rotor].velocity
        );
        assert_eq!(assembly.to_json().unwrap(), rewritten);
    }
    assert!(rows.next().is_none());
}

#[test]
fn orbital_inertia_and_gravity_change_the_reaction() {
    let model = SystemArchive::parse(MODELS[0]).unwrap();
    let centered = SystemArchive::parse(fixture::MODELS[0]).unwrap();
    let mut direct = centered.simulation().unwrap();
    let mut orbit = model.simulation().unwrap();
    direct.step(DT).unwrap();
    orbit.step(DT).unwrap();
    let rotor = &orbit.bodies()[1];
    let r = Vec3::new(0.25, -0.125, 0.);
    assert!((rotor.velocity - rotor.angular_velocity.cross(r)).norm() < 1e-12);
    assert!((orbit.torque(0).unwrap() - direct.torque(0).unwrap()).abs() > 10.);
    assert_eq!(model.motor_kind(0), Some(MotorKind::Angle));
}

#[test]
fn separated_markers_and_singular_targets_do_not_advance() {
    let mut archive = SystemArchive::parse(MODELS[0]).unwrap();
    let text = archive.to_json().unwrap();
    let separated = text.replacen(r#""x":0.375"#, r#""x":0.625"#, 1);
    assert_ne!(separated, text);
    assert!(SystemArchive::parse(&separated).is_none());
    let command = archive.motor_ids(0).unwrap()[3];
    assert!(archive.set_constant(command, std::f64::consts::PI - 0.125));
    let mut sim = archive.simulation().unwrap();
    let p = sim.bodies()[1].position;
    assert!(sim.step(DT).is_none());
    assert_eq!(sim.time(), 0.);
    assert_eq!(sim.bodies()[1].position, p);
    assert_eq!(sim.torque(0), Some(0.));
}

#[test]
fn singular_second_offset_motor_rolls_back_the_first() {
    let mut archive = SystemArchive::parse(MODELS[3]).unwrap();
    // The shared product evaluates to pi minus the second motor's angle
    // offset. The first motor's offset differs, so its solve succeeds.
    assert!(archive.set_constant(1_000_000_007, std::f64::consts::PI - 0.0625));
    let mut sim = archive.simulation().unwrap();
    let initial = sim.bodies()[1].position;
    assert!(sim.step(DT).is_none());
    assert_eq!(sim.time(), 0.);
    assert_eq!(sim.bodies()[1].position, initial);
    assert_eq!(sim.bodies()[1].velocity, Vec3::ZERO);
    assert_eq!(sim.torque(0), Some(0.));
    assert_eq!(sim.torque(1), Some(0.));
}

#[test]
fn local_moment_arm_survives_a_large_world_translation() {
    // At 2^53 m both centers round to the same world X coordinate.
    let shifted = MODELS[0]
        .split_whitespace()
        .collect::<String>()
        .replace(r#""x":-0.375"#, r#""x":9007199254740992"#)
        .replace(r#""x":0.25"#, r#""x":9007199254740992"#);
    let mut orbit = SystemArchive::parse(&shifted)
        .unwrap()
        .simulation()
        .unwrap();
    assert_eq!(orbit.bodies()[0].position.x, orbit.bodies()[1].position.x);
    orbit.step(DT).unwrap();
    let rotor = &orbit.bodies()[1];
    assert!(rotor.velocity.y < -0.25);
    assert!((rotor.velocity.y - 0.25 * rotor.angular_velocity.z).abs() < 1e-12);
}
