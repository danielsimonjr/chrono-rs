//! Torque motor feedback and ChLinkMateRevolute reactions from robot-torque.sh.
use chrono_rs::{
    industrial_arm::IndustrialArm,
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::TAU;

const LENGTHS: [f64; 4] = [0.180, 0.250, 0.317, 0.258];
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

#[test]
fn feedback_through_reversal() {
    let base = Frame::new(
        Vec3::new(0.125, -0.5, 1.25),
        Quat::from_axis_angle(Vec3::X, 0.5) * Quat::from_axis_angle(Vec3::Y, -0.375),
    );
    let arm = IndustrialArm::new(LENGTHS, base)
        .unwrap()
        .with_masses([0.5, 0.75, 1., 1.25, 1.5, 1.75])
        .unwrap()
        .with_payload(
            2.75,
            Vec3::new(-0.12, 0.08, 0.155),
            Vec3::new(0.04, 0.065, 0.085),
        )
        .unwrap();
    let mut drive = arm.torque_drive(GRAVITY).unwrap();
    let mut rows = include_str!("robot-torque.csv").lines();
    let mut reversals = [0; 6];
    for step in 1..=128 {
        let before = drive.state();
        let amplitude = [0.5, 0.25, -0.375, 0.625, 0.375, -0.5];
        let mut error = [0.; 6];
        let command = std::array::from_fn(|i| {
            let w = if i == 2 || i == 3 { 2. * TAU } else { TAU };
            let theta = w * before.time;
            error[i] = amplitude[i] * theta.sin() - before.joints[i];
            let rate = amplitude[i] * w * theta.cos() - before.rates[i];
            100. * error[i] + 12. * rate
        });
        let state = drive.step(1. / 128., command).unwrap();
        for (i, changes) in reversals.iter_mut().enumerate() {
            if before.rates[i] * state.rates[i] < 0. {
                *changes += 1;
            }
        }
        let p = state.tool.position;
        let q = state.tool.rotation;
        let mut actual = vec![step as f64, state.time];
        for values in [state.joints, state.rates, command, error, state.drift] {
            actual.extend(values);
        }
        for v in state.reactions {
            actual.extend([v.x, v.y, v.z]);
        }
        actual.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        let expected: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(expected.len(), 57);
        for (j, (a, b)) in actual.into_iter().zip(expected).enumerate() {
            let tolerance = if (32..50).contains(&j) { 1e-9 } else { 1e-11 };
            assert!(
                (a - b).abs() < tolerance,
                "step {step} field {j}: {a} vs {b}"
            );
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(reversals, [2, 4, 4, 4, 2, 2]);
}

#[test]
fn feedback_rejects_invalid_steps_and_preserves_drive() {
    let arm = IndustrialArm::new(LENGTHS, Frame::IDENTITY).unwrap();
    let mut drive = arm.torque_drive(GRAVITY).unwrap();
    let hold = arm.sample([0.; 6], GRAVITY).unwrap().compensation;
    let state = drive.step(0.01, hold).unwrap();
    assert!(state.rates.iter().all(|x| x.abs() < 1e-12));
    let mut reference = drive.clone();
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(drive.step(bad, hold).is_none());
    }
    assert!(drive.step(0.01, [f64::NAN; 6]).is_none());
    assert!(drive.step(8., [f64::MAX; 6]).is_none());
    assert_eq!(drive.state(), state);
    assert_eq!(
        drive.step(0.01, [1.; 6]).unwrap(),
        reference.step(0.01, [1.; 6]).unwrap()
    );
    assert!(arm.torque_drive(Vec3::new(f64::NAN, 0., 0.)).is_none());
    let point = arm.with_payload(1., Vec3::ZERO, Vec3::ZERO).unwrap();
    assert!(point.torque_drive(GRAVITY).is_none());
}

#[test]
fn tool_spin_unwraps_past_two_revolutions() {
    // Joint six spins about the tool COM. Use inverse dynamics once to
    // accelerate just that joint, then coast without gravity or torques.
    let arm = IndustrialArm::new(LENGTHS, Frame::IDENTITY).unwrap();
    let mut drive = arm.torque_drive(Vec3::ZERO).unwrap();
    let impulse = arm
        .inverse_dynamics([0.; 6], [0.; 6], [0., 0., 0., 0., 0., 128.], Vec3::ZERO)
        .unwrap();
    for step in 1..=128 {
        let s = drive
            .step(1. / 32., if step == 1 { impulse } else { [0.; 6] })
            .unwrap();
        assert!((s.joints[5] - step as f64 / 8.).abs() < 1e-11);
        assert!((s.rates[5] - 4.).abs() < 1e-11);
        assert!(s.joints[..5].iter().all(|x| x.abs() < 1e-11));
    }
}
