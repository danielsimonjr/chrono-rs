//! Local rates and signed quaternions for scalar-defined rotations.
use chrono_rs::{
    functions::{polynomial, ramp, sine},
    math::{Quat, Vec3},
    rotation::AngleSequence::{CardanXyz, CardanZxy, CardanZyx, EulerZxz},
    rotation_law::{RotationAngles, RotationAxis, RotationSample},
};

fn sample(id: usize, t: f64) -> RotationSample {
    if (4..=6).contains(&id) {
        let axis = if id == 4 {
            Vec3::Z
        } else {
            Vec3::new(0.36, -0.48, 0.8)
        };
        let law = RotationAxis::new(axis, |x| match id {
            4 => ramp(x, -0.375, 5.25),
            5 => polynomial(x, &[0.125, -2., 0.375, 0.25]),
            _ => sine(x, 1.375, 0.625, 0.125, -0.25),
        })
        .unwrap();
        let result = law.evaluate(t).unwrap();
        assert_eq!(law.orientation(t), Some(result.rotation));
        result
    } else if id == 7 {
        RotationAngles::new(EulerZxz, |x| -2.0943451023931953 - x, |_| 0., |_| 0.)
            .evaluate(t)
            .unwrap()
    } else {
        let law = RotationAngles::new(
            [EulerZxz, CardanZxy, CardanZyx, CardanXyz][id],
            |x| ramp(x, -0.125, 0.875)[0],
            |x| sine(x, 0.625, 0.5, 0.125, -0.25)[0],
            |x| polynomial(x, &[0.125, 0.75, -0.25])[0],
        );
        let result = law.evaluate(t).unwrap();
        assert_eq!(law.orientation(t), Some(result.rotation));
        result
    }
}

#[test]
fn matches_chrono_angles_and_axis() {
    let csv = include_str!("core-angles.csv");
    assert_eq!(csv.lines().count(), 96);
    for (i, line) in csv.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        let id = i / 12;
        assert_eq!(row.len(), 12);
        assert_eq!(row[0], id as f64);
        let t = row[1];
        let RotationSample {
            rotation: q,
            angular_velocity: v,
            angular_acceleration: a,
        } = sample(id, t);
        for (j, value) in [q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]
            .into_iter()
            .enumerate()
        {
            // The second quaternion difference amplifies roundoff by 1e8.
            let tolerance = if (4..=6).contains(&id) || j < 4 {
                1e-13
            } else if j < 7 {
                1e-10
            } else {
                1e-6
            };
            let expected = row[j + 2];
            assert!(
                (value - expected).abs() < tolerance,
                "case {id} at {t}, field {j}: {value} vs {expected}"
            );
        }
    }
}

#[test]
fn defaults_and_signed_quaternion_rates() {
    let identity = RotationSample {
        rotation: Quat::IDENTITY,
        angular_velocity: Vec3::ZERO,
        angular_acceleration: Vec3::ZERO,
    };
    assert_eq!(RotationAngles::default().evaluate(1.), Some(identity));
    assert_eq!(RotationAxis::default().evaluate(-1.), Some(identity));
    let crossing = sample(7, 0.);
    assert!((crossing.angular_velocity.z + 1.).abs() < 1e-8);
    assert!(crossing.angular_acceleration.z > 19_999.);
    // The scalar law supplies exact derivatives at the requested instant.
    let axis = RotationAxis::new(Vec3::Y, |t| {
        assert_eq!(t, 1.);
        [0., -3., 7., 0.]
    })
    .unwrap();
    let result = axis.evaluate(1.).unwrap();
    assert_eq!(result.angular_velocity, -3. * Vec3::Y);
    assert_eq!(result.angular_acceleration, 7. * Vec3::Y);
}

#[test]
fn reject_invalid_axes_times_and_functions() {
    for bad in [Vec3::ZERO, Vec3::Z * 2., Vec3::new(1., f64::NAN, 0.)] {
        assert!(RotationAxis::new(bad, |_| [0.; 4]).is_none());
    }
    assert!(RotationAxis::default().evaluate(f64::NAN).is_none());
    assert!(RotationAngles::default().evaluate(f64::INFINITY).is_none());
    for k in 0..3 {
        let mut value = [0.; 4];
        value[k] = f64::NAN;
        assert!(RotationAxis::new(Vec3::Z, |_| value)
            .unwrap()
            .evaluate(1.)
            .is_none());
    }
    let boundary = RotationAngles::new(
        CardanXyz,
        |x| if x >= 0. { x } else { f64::NAN },
        |_| 0.,
        |_| 0.,
    );
    assert_eq!(boundary.orientation(0.), Some(Quat::IDENTITY));
    assert!(boundary.evaluate(0.).is_none());
}

#[test]
fn quarter_turn_driven_by_a_jerk_limited_profile() {
    use chrono_rs::constant_jerk::ConstantJerk;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_8};
    let turn = ConstantJerk::limited(0., FRAC_PI_2, 0., 0., 2., 4., 16.).unwrap();
    let drive = RotationAxis::new(Vec3::Z, |t| turn.sample(t)).unwrap();
    let mid = drive.evaluate(turn.duration() / 2.).unwrap();
    assert!((mid.rotation.w - FRAC_PI_8.cos()).abs() < 1e-14);
    assert!((mid.rotation.z - FRAC_PI_8.sin()).abs() < 1e-14);
    assert_eq!(mid.angular_velocity, Vec3::Z * 2.);
    assert_eq!(mid.angular_acceleration, Vec3::ZERO);
    let end = drive.evaluate(turn.duration()).unwrap();
    assert!((end.rotation.rotate(Vec3::X) - Vec3::Y).norm() < 1e-14);
    assert_eq!(end.angular_velocity, Vec3::ZERO);
}
