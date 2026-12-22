//! Direct ChQuaternion member conventions including the two scalar poles.
use chrono_rs::{
    math::{Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn chrono_member_operations() {
    let rows = include_str!("core-quaternion-ops.csv").lines();
    assert_eq!(rows.clone().count(), 12);
    for (case, row) in rows.enumerate() {
        let data: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(data.len(), 130);
        let v = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
        let q = Quat::from_scalar_vector(data[0], v(1));
        let p = Quat::from_scalar_vector(data[4], v(5));
        let (direction, axis) = (v(8), v(11));
        let (angle, speed, accel, scale) = (data[14], data[15], data[16], data[17]);
        let mut values = Vec::new();
        for r in [
            -q,
            q + p,
            q - p,
            q * p,
            q.then(p),
            q.component_div(p).unwrap(),
            p * scale,
            p / scale,
        ] {
            values.extend(r.components());
        }
        values.extend([q.dot(p), p.norm(), p.norm_squared(), p.norm_inf()]);
        for r in [p.normalized(), p.conjugate(), p.inverse().unwrap()] {
            values.extend(r.components());
        }
        let comparisons = [
            q == p,
            q.all_less(p),
            q.all_less_equal(p),
            p.all_less(q),
            p.all_less_equal(q),
            q.equals_within(p, 0.5),
        ];
        values.extend(comparisons.map(|x| f64::from(u8::from(x))));
        values.extend(xyz(q.rotate(direction)));
        values.extend(xyz(q.rotate_back(direction)));
        values.extend(q.axes().unwrap().into_iter().flat_map(xyz));
        values.extend(Quat::from_rotation_vector(direction).unwrap().components());
        values.extend(xyz(q.rotation_vector().unwrap()));
        values.extend(Quat::from_axis_angle(axis, angle).components());
        let (theta, unit) = q.angle_axis().unwrap();
        values.push(theta);
        values.extend(xyz(unit));
        values.extend(Quat::from_cardan_xyz(direction).unwrap().components());
        values.extend(xyz(q.cardan_xyz().unwrap()));
        values.extend(Quat::from_cardan_zyx(direction).unwrap().components());
        values.extend(xyz(q.cardan_zyx().unwrap()));
        let rates = QuaternionRate::from_angle_axis(q, axis, speed, accel).unwrap();
        values.extend(rates.dt().components());
        values.extend(rates.dt2().components());
        values.extend(xyz(rates.parent().0));
        values.extend(xyz(rates.local().0));
        assert_eq!(values.len(), data.len() - 18);
        for (j, (&x, &expected)) in values.iter().zip(&data[18..]).enumerate() {
            assert!(
                (x - expected).abs() < 1e-13,
                "case {case}, output {j}: {x} vs {expected}"
            );
        }
    }
}

#[test]
fn coefficient_arithmetic_and_scaled_inverse() {
    let p = Quat::new(0.5, -0.25, 1., 2.);
    let mut q = Quat::ZERO;
    q += p;
    q -= Quat::IDENTITY;
    q *= 2.;
    q /= 4.;
    assert_eq!(q, Quat::new(-0.25, -0.125, 0.5, 1.));
    q = q * p;
    assert_eq!(q, (p - Quat::IDENTITY) * 0.5 * p);
    assert!(!p.equals_within(p + Quat::IDENTITY, 1.));
    assert!(!p.equals_within(-p, 0.5));
    for scale in [1e-280, 1., 1e280] {
        let a = p * scale;
        assert!((a * a.inverse().unwrap()).equals_within(Quat::IDENTITY, 1e-15));
    }
    assert_eq!(Quat::ZERO.normalized(), Quat::IDENTITY);
    assert!(Quat::ZERO.inverse().is_none());
    assert!(p.component_div(Quat::IDENTITY).is_none());
    assert!(p
        .component_div(Quat::new(f64::INFINITY, 1., 1., 1.))
        .is_none());
}

#[test]
fn signed_turns_and_invalid_rotations() {
    for q in [Quat::IDENTITY, -Quat::IDENTITY] {
        assert_eq!(q.angle_axis(), Some((0., Vec3::X)));
        assert_eq!(q.rotation_vector(), Some(Vec3::ZERO));
    }
    let long = Quat::from_axis_angle(Vec3::Z, 5.);
    let (angle, axis) = long.angle_axis().unwrap();
    assert!(angle < 0.);
    assert_eq!(axis, Vec3::Z);
    assert!((long.rotation_vector().unwrap().z - 5.).abs() < 1e-14);
    let angles = Vec3::new(2.7, -0.8, -2.9);
    let q = Quat::from_cardan_xyz(angles).unwrap();
    assert!((q.cardan_xyz().unwrap() - angles).norm() < 1e-14);
    let swapped = Vec3::new(angles.y, angles.x, angles.z);
    assert!((q.cardan_zyx().unwrap() - swapped).norm() < 1e-14);
    for q in [
        Quat::ZERO,
        Quat::IDENTITY * 2.,
        Quat::new(f64::NAN, 0., 0., 0.),
    ] {
        assert!(q.angle_axis().is_none());
        assert!(q.rotation_vector().is_none());
        assert!(q.cardan_xyz().is_none());
        assert!(q.cardan_zyx().is_none());
        assert!(q.axes().is_none());
    }
    assert!(Quat::from_rotation_vector(Vec3::X * f64::MAX).is_none());
    assert!(QuaternionRate::from_angle_axis(q, Vec3::ZERO, 1., 0.).is_none());
}

#[test]
fn scalar_and_vector_replacement_leave_copies_independent() {
    let mut q = Quat::new(3., 3., 3., 3.);
    let original = q;
    q.w = -1.;
    assert_eq!(q.vector(), original.vector());
    q = Quat::from_scalar_vector(q.w, Vec3::new(1., 2., 3.));
    assert_eq!(q.components(), [-1., 1., 2., 3.]);
    assert_eq!(original.components(), [3.; 4]);
    assert_ne!(Quat::ZERO, Quat::IDENTITY);
    assert_eq!(Quat::default(), Quat::IDENTITY);
}

#[test]
fn named_rotations_preserve_chrono_coefficient_rounding() {
    let expected = include_str!("core-quaternion-constants.csv").lines();
    let actual = [
        Quat::ZERO,
        Quat::IDENTITY,
        Quat::ROTATE_Y_TO_X,
        Quat::ROTATE_Y_TO_Z,
        Quat::ROTATE_X_TO_Y,
        Quat::ROTATE_X_TO_Z,
        Quat::ROTATE_Z_TO_Y,
        Quat::ROTATE_Z_TO_X,
        Quat::FLIP_AROUND_X,
        Quat::FLIP_AROUND_Y,
        Quat::FLIP_AROUND_Z,
    ];
    assert_eq!(actual.len(), expected.clone().count());
    for (q, line) in actual.into_iter().zip(expected) {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(q.components().as_slice(), row);
    }
}

#[test]
fn indexed_components_use_scalar_first_order_and_copy_independently() {
    let identity = Quat::default();
    let mut q = identity;
    for i in 0..4 {
        q[i] = (i as f64 + 1.) * -2.;
    }
    assert_eq!(q, Quat::new(-2., -4., -6., -8.));
    assert_eq!([q[0], q[1], q[2], q[3]], q.components());
    assert_eq!(identity, Quat::IDENTITY);
}

/// ChQuaternion::GetCardanAnglesXYZ writes the pitch as `-asin(2 (x z - w y))` and
/// GetCardanAnglesZYX as `asin(-2 (x z - y w))`. The sign of a zero pitch follows these
/// expressions: -0 for the identity, +0 when `x z` is -0 and `w y` is +0.
#[test]
fn cardan_pitch_keeps_the_cxx_sign_of_zero() {
    let cases = [
        (Quat::IDENTITY, -0.0_f64),
        (Quat::from_axis_angle(Vec3::X, 0.3), -0.0),
        (Quat::new(0.8, 0., 0., -0.6), 0.0),
    ];
    for (q, pitch) in cases {
        let xyz = q.cardan_xyz().unwrap();
        let zyx = q.cardan_zyx().unwrap();
        assert_eq!(xyz.y.to_bits(), pitch.to_bits(), "{q:?}");
        assert_eq!(zyx.x.to_bits(), pitch.to_bits(), "{q:?}");
    }
    // A nonzero pitch keeps its value and sign.
    let q = Quat::from_axis_angle(Vec3::Y, 0.4);
    assert!((q.cardan_xyz().unwrap().y - 0.4).abs() < 1e-15);
    assert!((q.cardan_zyx().unwrap().x - 0.4).abs() < 1e-15);
}
