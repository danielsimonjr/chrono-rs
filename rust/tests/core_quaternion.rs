use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

fn close(q: Quat, expected: Quat) {
    for (a, b) in [q.w, q.x, q.y, q.z]
        .into_iter()
        .zip([expected.w, expected.x, expected.y, expected.z])
    {
        assert!((a - b).abs() < 1e-12, "{q:?} vs {expected:?}");
    }
}

#[test]
fn chrono_angular_motion() {
    let mut count = 0;
    for line in include_str!("core-quaternion.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 43);
        let vec = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let quat = |i: usize| Quat::new(row[i], row[i + 1], row[i + 2], row[i + 3]);
        let q = quat(1);
        let state = if row[0] == 1. {
            QuaternionRate::from_local(q, vec(5), vec(8))
        } else {
            QuaternionRate::from_parent(q, vec(5), vec(8))
        }
        .unwrap();
        assert_eq!(state.rotation(), q);
        close(state.dt(), quat(11));
        close(state.dt2(), quat(15));
        let frame = MovingFrame {
            frame: Frame {
                position: Vec3::ZERO,
                rotation: q,
            },
            angular_velocity: vec(19),
            angular_acceleration: vec(22),
            ..MovingFrame::default()
        };
        let moving = frame.quaternion_rate().unwrap();
        close(moving.dt(), quat(11));
        close(moving.dt2(), quat(15));
        let input = QuaternionRate::from_derivatives(q, quat(11), quat(15)).unwrap();
        for rate in [state, input] {
            let (p, a) = rate.parent();
            let (v, b) = rate.local();
            for (actual, expected) in [
                (p, vec(19)),
                (a, vec(22)),
                (v, vec(25)),
                (b, vec(28)),
                (q.rotate(v), p),
                (q.rotate(b), a),
            ] {
                assert!((actual - expected).norm() < 1e-12);
            }
        }
        close(Quat::from_imaginary(q.vector()).unwrap(), quat(31));
        let recovered = QuaternionRate::from_imaginary(q, vec(12), vec(16));
        if q.w == 0. {
            assert!(recovered.is_none());
        } else {
            let recovered = recovered.unwrap();
            close(recovered.dt(), quat(35));
            close(recovered.dt2(), quat(39));
        }
        count += 1;
    }
    assert_eq!(count, 36);
}

#[test]
fn constant_spin_and_constraints() {
    let q = Quat::IDENTITY;
    let zero = Quat::new(0., 0., 0., 0.);
    let motion = QuaternionRate::from_parent(q, 2. * Vec3::X, Vec3::ZERO).unwrap();
    assert_eq!(motion.dt(), Quat::new(0., 1., 0., 0.));
    assert_eq!(motion.dt2(), Quat::new(-1., 0., 0., 0.));
    // Constant angular velocity requires a nonzero radial second derivative.
    assert!(QuaternionRate::from_derivatives(q, motion.dt(), zero).is_none());
    assert!(QuaternionRate::from_derivatives(q, q, motion.dt2()).is_none());
    assert!(QuaternionRate::from_derivatives(zero, zero, zero).is_none());
    assert!(QuaternionRate::from_local(q, Vec3::X * f64::MAX, Vec3::ZERO).is_none());
    assert!(QuaternionRate::from_parent(q, Vec3::ZERO, Vec3::Z * f64::NAN).is_none());
    assert!(Quat::from_imaginary(Vec3::Y * 1.1).is_none());
}
