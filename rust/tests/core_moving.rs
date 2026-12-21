//! Bidirectional ChFrameMoving transforms for frames, points and derivatives.
use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

fn motion(input: &[f64]) -> MovingFrame {
    let v = |i: usize| Vec3::new(input[i], input[i + 1], input[i + 2]);
    MovingFrame {
        frame: Frame {
            position: v(0),
            rotation: Quat::new(input[3], input[4], input[5], input[6]),
        },
        velocity: v(7),
        angular_velocity: v(10),
        acceleration: v(13),
        angular_acceleration: v(16),
    }
}

fn operation(op: usize, mut a: MovingFrame, b: MovingFrame) -> MovingFrame {
    match op {
        0 => a,
        1 => b,
        2 => {
            let result = a * b;
            a *= b;
            assert_eq!(a, result);
            a
        }
        3 => a.to_local(b),
        4 => a.inverse(),
        5 => b * a,
        6 => {
            a.assign_pose(b.frame);
            a
        }
        7 => b.frame * a,
        8 => (a * b.frame).into(),
        9 => b.frame.position * a,
        10 => b.frame.rotation * a,
        11 => b.frame.into(),
        _ => unreachable!(),
    }
}

#[test]
fn frames_points_and_rotation_derivatives_match_cpp() {
    let rows = include_str!("core-moving.csv");
    assert_eq!(rows.lines().count(), 60);
    let mut peak = 0f64;
    for (i, line) in rows.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 115);
        assert_eq!(row[0], (i / 12) as f64);
        assert_eq!(row[1], (i % 12) as f64);
        let a = motion(&row[2..21]);
        let b = motion(&row[21..40]);
        let f = operation(i % 12, a, b);
        let rate = f.quaternion_rate().unwrap();
        let (local_w, local_alpha) = rate.local();
        let (dt, dt2) = f.rotation_matrix_derivatives().unwrap();
        let xyz = |v: Vec3| [v.x, v.y, v.z];
        let wxyz = |q: Quat| [q.w, q.x, q.y, q.z];
        let mut out = xyz(f.frame.position).to_vec();
        out.extend(wxyz(f.frame.rotation));
        for v in [
            f.velocity,
            f.angular_velocity,
            f.acceleration,
            f.angular_acceleration,
        ] {
            out.extend(xyz(v));
        }
        out.extend(wxyz(rate.dt()));
        out.extend(wxyz(rate.dt2()));
        out.extend(xyz(local_w));
        out.extend(xyz(local_alpha));
        out.extend(dt.0.into_iter().flatten());
        out.extend(dt2.0.into_iter().flatten());
        let (p, v, acc) = (b.frame.position, b.velocity, b.acceleration);
        for x in [
            f.point_velocity(p),
            f.point_acceleration(p),
            f.frame.transform_point(p),
            f.velocity_to_world(p, v),
            f.acceleration_to_world(p, v, acc),
            f.frame.inverse_transform_point(p),
            f.velocity_to_local(p, v),
            f.acceleration_to_local(p, v, acc),
        ] {
            out.extend(xyz(x));
        }
        assert_eq!(out.len(), 75);
        for (j, (&x, &y)) in out.iter().zip(&row[40..]).enumerate() {
            let err = (x - y).abs();
            assert!(err < 1e-12, "row {i}, result {j}: {x} vs {y}");
            peak = peak.max(err);
        }
        let from_local = MovingFrame::from_local_rates(
            f.frame,
            f.velocity,
            local_w,
            f.acceleration,
            local_alpha,
        )
        .unwrap();
        let from_derivatives = MovingFrame::from_derivatives(
            f.frame,
            f.velocity,
            rate.dt(),
            f.acceleration,
            rate.dt2(),
        )
        .unwrap();
        assert!(f.equals_within(from_local, 1e-12));
        assert!(f.equals_within(from_derivatives, 1e-12));
        assert!(a.to_local(a * b).equals_within(b, 1e-12));
        assert!((f * f.inverse()).equals_within(MovingFrame::default(), 1e-12));
        let wp = f.frame.transform_point(p);
        let wv = f.velocity_to_world(p, v);
        let wa = f.acceleration_to_world(p, v, acc);
        assert!((f.velocity_at(wp) - f.point_velocity(p)).norm() < 1e-12);
        assert!((f.acceleration_at(wp) - f.point_acceleration(p)).norm() < 1e-12);
        assert!((f.velocity_to_local(wp, wv) - v).norm() < 1e-12);
        assert!((f.acceleration_to_local(wp, wv, wa) - acc).norm() < 1e-12);
    }
    eprintln!("Maximum absolute ChFrameMoving error {peak:e}");
}

#[test]
fn equality_checks_signed_derivatives_with_strict_tolerance() {
    let fixed = MovingFrame::default();
    let spin = MovingFrame {
        angular_velocity: 2. * Vec3::X,
        ..fixed
    };
    assert_ne!(fixed, spin);
    assert!(!fixed.equals_within(fixed, 0.));
    // Both q' and q'' have a single unit component.
    assert!(!fixed.equals_within(spin, 1.));
    assert!(fixed.equals_within(spin, 1.001));
    let opposite = MovingFrame::from(Frame::new(Vec3::ZERO, Quat::new(-1., 0., 0., 0.)));
    assert!(!fixed.equals_within(opposite, 1.));
    assert!(!fixed.equals_within(fixed, f64::INFINITY));
    assert!(MovingFrame::from_derivatives(
        Frame::IDENTITY,
        Vec3::ZERO,
        Quat::IDENTITY,
        Vec3::ZERO,
        Quat::IDENTITY
    )
    .is_none());
    let fast = MovingFrame {
        angular_velocity: 1e300 * Vec3::X,
        ..fixed
    };
    assert!(fast.rotation_matrix_derivatives().is_none());
}
