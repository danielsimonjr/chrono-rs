//! Replay src/tests/rust/core-setpoint.sh, including edits to previous samples.
use chrono_rs::{
    math::{Quat, Vec3},
    setpoint::{PositionSetpoint, RotationSetpoint, Setpoint, SetpointMode},
};

const MODES: [SetpointMode; 4] = [
    SetpointMode::ZeroOrderHold,
    SetpointMode::FirstOrderHold,
    SetpointMode::SecondOrderHold,
    SetpointMode::Override,
];

fn check(actual: &[f64], expected: &[f64], line: usize) {
    for (i, (&a, &b)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (a - b).abs() < 2e-13,
            "line {line}, component {i}: {a} != {b}"
        );
    }
}

#[test]
fn scalar_position_and_local_rotation_match_chrono() {
    let mut scalar = Setpoint::default();
    let mut position = PositionSetpoint::default();
    let mut rotation = RotationSetpoint::default();
    let mut counts = [0; 3];
    for (i, line) in include_str!("core-setpoint.csv").lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 25);
        let kind = row[0] as usize;
        let op = row[1] as usize;
        let s = row[2];
        let t = row[3];
        let mode = MODES[row[4] as usize];
        let v = Vec3::new(row[9], row[10], row[11]);
        let a = Vec3::new(row[12], row[13], row[14]);
        counts[kind] += 1;
        let values = match kind {
            0 => {
                assert!(match op {
                    0 => true,
                    1 => scalar.set(row[5], s),
                    2 => scalar.set_with_derivatives(row[5], v.x, a.x),
                    5 => scalar.update(s, |x| (x - 0.25) * x + 0.125),
                    _ => panic!(),
                });
                let [y, d, dd] = scalar.sample(t).unwrap();
                [y, 0., 0., 0., d, 0., 0., dd, 0., 0.]
            }
            1 => {
                let p = Vec3::new(row[5], row[6], row[7]);
                assert!(match op {
                    0 => true,
                    1 => position.set(p, s),
                    2 => position.set_with_derivatives(p, v, a),
                    3 => position.reset(s),
                    4 => position.set_mode(MODES[s as usize]),
                    _ => panic!(),
                });
                assert_eq!(position.mode(), mode);
                let (p, v, a) = position.sample(t).unwrap();
                [p.x, p.y, p.z, 0., v.x, v.y, v.z, a.x, a.y, a.z]
            }
            2 => {
                let q = Quat::new(row[5], row[6], row[7], row[8]);
                assert!(match op {
                    0 => true,
                    1 => rotation.set(q, s),
                    2 => rotation.set_with_derivatives(q, v, a),
                    3 => rotation.reset(s),
                    4 => rotation.set_mode(MODES[s as usize]),
                    _ => panic!(),
                });
                assert_eq!(rotation.mode(), mode);
                let (q, v, a) = rotation.sample(t).unwrap();
                [q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]
            }
            _ => panic!(),
        };
        check(&values, &row[15..], i + 1);
    }
    assert_eq!(counts, [13, 29, 28]);
    // The last rotation lies below the small-angle branch threshold.
    let (q, w, _) = rotation.sample(0.5).unwrap();
    assert_eq!(q.x, 2e-18);
    assert_eq!(w.x, 8e-18);
}

#[test]
fn invalid_updates_and_overflow_preserve_the_full_history() {
    let mut scalar = Setpoint::default();
    assert!(scalar.set(0.5, 1.));
    let before = scalar;
    assert!(!scalar.update(f64::NAN, |_| panic!()));
    assert!(!scalar.update(2., |_| f64::INFINITY));
    assert!(!scalar.set(f64::MAX, 1.5));
    assert!(!scalar.set_with_derivatives(1., f64::NAN, 0.));
    assert!(scalar.sample(f64::NAN).is_none());
    assert_eq!(scalar, before);
    assert!(scalar.reset(3.));
    assert!(scalar.set(2., 3.5));
    assert_eq!(scalar.sample(0.), Some([2., 4., 8.]));

    let mut position = PositionSetpoint::default();
    assert!(position.set_mode(SetpointMode::SecondOrderHold));
    assert!(position.set(Vec3::X, 1.));
    let before = position;
    let invalid = Vec3::new(0., f64::NAN, 0.);
    assert!(!position.set(Vec3::X * f64::MAX, 1.5));
    assert!(!position.set_with_derivatives(Vec3::Z, Vec3::Y, invalid));
    assert!(!position.reset(f64::INFINITY));
    assert!(position.sample(f64::MAX).is_none());
    assert_eq!(before, position);
    assert!(position.set(Vec3::Y, 1.));
    assert_eq!(
        position.sample(2.),
        Some((3. * Vec3::Y, 2. * Vec3::Y, Vec3::Y))
    );

    let mut rotation = RotationSetpoint::default();
    let q = Quat::new(0., 1., 0., 0.);
    assert!(rotation.set(q, 0.));
    let before = rotation;
    assert!(!rotation.set_mode(SetpointMode::SecondOrderHold));
    assert!(!rotation.set(Quat::new(2., 0., 0., 0.), 1.));
    assert!(!rotation.set(Quat::IDENTITY, f64::from_bits(1)));
    assert!(!rotation.set_with_derivatives(q, invalid, Vec3::ZERO));
    assert!(rotation.sample(f64::NAN).is_none());
    assert_eq!(rotation, before);
    assert!(rotation.set(Quat::IDENTITY, 1.));
    assert_eq!(
        rotation.sample(1.).unwrap().1,
        -std::f64::consts::PI * Vec3::X
    );
}
