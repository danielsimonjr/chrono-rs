//! Differential replay of ChLinkMotorRotationAngle and mixed command graphs.
use chrono_rs::chrono_archive::{MotorKind, SystemArchive};
use std::f64::consts::PI;

const DT: f64 = 1. / 128.;
const MODELS: [&str; 4] = [
    include_str!("archive-angle-0.json"),
    include_str!("archive-angle-1.json"),
    include_str!("archive-angle-2.json"),
    include_str!("archive-angle-3.json"),
];

#[test]
fn signed_angle_constraints_and_reactions_match_chrono() {
    let mut rows = include_str!("archive-angle.csv").lines();
    for (case, text) in MODELS.iter().enumerate() {
        let archive = SystemArchive::parse(text).unwrap();
        let count = if case < 2 { 1 } else { 2 };
        assert_eq!(archive.motor_count(), count);
        assert_eq!(archive.motor_kind(count), None);
        assert_eq!(archive.motor_kind(0), Some(MotorKind::Angle));
        if count == 2 {
            let second = if case == 2 {
                MotorKind::Speed
            } else {
                MotorKind::Angle
            };
            assert_eq!(archive.motor_kind(1), Some(second));
            assert_eq!(
                archive.motor_ids(0).unwrap()[3],
                archive.motor_ids(1).unwrap()[3]
            );
        }
        let output = archive.to_json().unwrap();
        let read = SystemArchive::parse(&output).unwrap();
        let mut sim = read.simulation().unwrap();
        assert_eq!(sim.torque(0), Some(0.));
        for step in 1..=12 {
            sim.step(DT).unwrap();
            assert_eq!(sim.time(), f64::from(step) * DT);
            for (id, body) in sim.bodies().iter().enumerate() {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 19);
                assert_eq!(
                    row[..4],
                    [case as f64, f64::from(step), id as f64, sim.time()]
                );
                let (p, q, v, w) = (
                    body.position,
                    body.orientation,
                    body.velocity,
                    body.angular_velocity,
                );
                let actual = [
                    p.x,
                    p.y,
                    p.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                    v.x,
                    v.y,
                    v.z,
                    w.x,
                    w.y,
                    w.z,
                    sim.torque(0).unwrap(),
                    sim.torque(1).unwrap_or_default(),
                ];
                for (field, (&a, &b)) in actual.iter().zip(&row[4..]).enumerate() {
                    assert!(
                        (a - b).abs() < 1e-10,
                        "case {case} step {step} body {id} field {field}: {a} vs {b}"
                    );
                }
            }
        }
        assert_eq!(read.to_json().unwrap(), output);
        assert!(sim.checkpoint_json().is_none());
    }
    assert!(rows.next().is_none());
}

#[test]
fn signed_jacobian_and_atomic_command_changes() {
    let mut archive = SystemArchive::parse(MODELS[0]).unwrap();
    let function = archive.motor_ids(0).unwrap()[3];
    let mut initial = archive.simulation().unwrap();
    // The fixed first body means positive relative angle gives negative rotor speed.
    assert!(archive.set_constant(function, -0.25));
    let mut edited = archive.simulation().unwrap();
    initial.step(DT).unwrap();
    edited.step(DT).unwrap();
    let expected = 1.2 / (0.125_f64 / 2.).cos();
    assert!(initial.bodies()[1].angular_velocity.z < 0.);
    assert!((edited.bodies()[1].angular_velocity.z - expected).abs() < 1e-12);

    // Half a turn makes the angular Jacobian singular, even with the
    // position recovery clamped. No velocity, time or torque may leak out.
    assert!(archive.set_constant(function, PI - 0.125));
    let mut singular = archive.simulation().unwrap();
    assert!(singular.step(DT).is_none());
    assert_eq!(singular.time(), 0.);
    assert_eq!(singular.bodies()[1].angular_velocity.z, 0.);
    assert_eq!(singular.torque(0), Some(0.));

    // Positive ramp slope on a target shifted by 2π. The signed residual
    // reverses Cq, while Chrono's explicit Ct does not change sign.
    let mut reversed = SystemArchive::parse(MODELS[1])
        .unwrap()
        .simulation()
        .unwrap();
    reversed.step(DT).unwrap();
    let w = (1.5 - 2. * 0.375) / (PI + 0.0625 / 2.).cos();
    assert!((reversed.bodies()[0].angular_velocity.x - w).abs() < 1e-12);
}

#[test]
fn reject_inconsistent_records_and_undefined_outgoing_target() {
    let s = MODELS[0].split_whitespace().collect::<String>();
    for (key, invalid) in [
        (r#""mrot":0"#, r#""mrot":0.1"#),
        (
            r#""rot_offset":0.125"#,
            r#""rot_offset":0.125,"avoid_angle_drift":true"#,
        ),
        (r#""c_rz":true"#, r#""c_rz":false"#),
        (
            "_version_ChLinkMotorRotationAngle",
            "_version_ChLinkMotorRotationSpeed",
        ),
    ] {
        let bad = s.replacen(key, invalid, 1);
        assert_ne!(bad, s);
        assert!(SystemArchive::parse(&bad).is_none());
    }
    let checkpoint = include_str!("core-resume-0.json")
        .split_whitespace()
        .collect::<String>()
        .replace("ChLinkMotorRotationSpeed", "ChLinkMotorRotationAngle")
        .replace(r#","avoid_angle_drift":true"#, "");
    assert!(SystemArchive::from_checkpoint(&checkpoint).is_none());

    // Swap operand roles to create .125 / (1 - 64t) with a pole at 2*DT.
    let s = MODELS[3]
        .split_whitespace()
        .collect::<String>()
        .replace("MUL", "DIV")
        .replace("m_first_fun", "second")
        .replace("m_second_fun", "m_first_fun")
        .replace(r#""second""#, r#""m_second_fun""#);
    let mut sim = SystemArchive::parse(&s).unwrap().simulation().unwrap();
    sim.step(DT).unwrap();
    let before = sim.clone();
    assert!(sim.step(DT).is_none());
    assert_eq!(sim.time(), DT);
    for (a, b) in sim.bodies().iter().zip(before.bodies()) {
        assert_eq!(a.orientation, b.orientation);
        assert_eq!(a.angular_velocity, b.angular_velocity);
    }
    for i in 0..2 {
        assert_eq!(sim.torque(i), before.torque(i));
    }
    sim.step(DT / 2.).unwrap();
}
