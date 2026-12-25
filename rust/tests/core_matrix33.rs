//! Match Chrono ChMatrix33 constructors, rotation extraction and tensor transforms.
use chrono_rs::{
    eigen3::symmetric_eigen,
    math::{Quat, Vec3},
    mbd_matrix::{star33, Matrix, Matrix33},
    rotation::AngleSequence,
};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn constructors_and_rotations_match_chrono() {
    let rows = include_str!("core-matrix33.csv").lines();
    assert_eq!(rows.clone().count(), 8);
    for (case, row) in rows.enumerate() {
        let data: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(data.len(), 174);
        let v = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
        let (a, b, axis, angle) = (v(0), v(3), v(6), data[9]);
        let q = Quat::new(data[10], data[11], data[12], data[13]);
        let columns = Matrix33::from_columns(a, b, axis);
        let inertia = Matrix33::symmetric(a, b);
        let r = Matrix33::from_quaternion(q).unwrap();
        let world = r * inertia * r.transpose();
        let mut actual = Vec::new();
        for m in [
            Matrix33::scale(angle),
            Matrix33::diagonal(a),
            inertia,
            Matrix33::tensor_product(a, b),
            columns,
            star33(a),
            Matrix33::from_angle_axis(angle, axis).unwrap(),
            r,
            world,
        ] {
            actual.extend(m.0.into_iter().flatten());
        }
        let signed = r.quaternion().unwrap();
        actual.extend([signed.w, signed.x, signed.y, signed.z]);
        actual.extend(columns.columns().into_iter().flat_map(xyz));
        actual.extend(xyz(columns.transpose() * a));
        for seq in [
            AngleSequence::EulerZxz,
            AngleSequence::CardanZxy,
            AngleSequence::CardanZyx,
            AngleSequence::CardanXyz,
        ] {
            let m = Matrix33::from_angles(seq, a).unwrap();
            actual.extend(m.0.into_iter().flatten());
            actual.extend(xyz(m.angles(seq).unwrap()));
        }
        let m = Matrix33::from_rodrigues(b).unwrap();
        actual.extend(m.0.into_iter().flatten());
        actual.extend(xyz(m.rodrigues().unwrap()));
        actual.extend(symmetric_eigen(world.0).unwrap().0);
        assert_eq!(actual.len(), data.len() - 14);
        for (j, (&x, &expected)) in actual.iter().zip(&data[14..]).enumerate() {
            assert!(
                (x - expected).abs() < 1e-13,
                "case {case} output {j}: {x} vs {expected}"
            );
        }
    }
}

#[test]
fn preserves_tensor_orientation_and_cross_product_sign() {
    let a = Vec3::new(2., 3., -5.);
    let b = Vec3::new(-2., 7., 4.);
    let v = Vec3::new(0.5, 4., -1.);
    let dyad = Matrix33::tensor_product(a, b);
    assert_eq!(dyad * v, a * b.dot(v));
    assert_eq!(dyad.transpose(), Matrix33::tensor_product(b, a));
    assert_eq!(star33(a) * v, a.cross(v));
    let rotation = Matrix33::from_angle_axis(0.73, Vec3::Z).unwrap();
    let transformed = rotation * dyad * rotation.transpose();
    let direct = Matrix33::tensor_product(rotation * a, rotation * b);
    for (x, y) in transformed.columns().into_iter().zip(direct.columns()) {
        assert!((x - y).norm() < 1e-13);
    }
}

#[test]
fn only_proper_rotations_admit_conversion() {
    // ChMatrix33() leaves its numbers unset; the zero matrix takes its place.
    assert_eq!(Matrix33::scale(0.).columns(), [Vec3::ZERO; 3]);
    for m in [
        Matrix33::scale(0.),
        Matrix33::diagonal(Vec3::new(-1., 1., 1.)),
        Matrix33::from_columns(Vec3::X, Vec3::X, Vec3::Z),
        Matrix33::symmetric(Vec3::new(1., 1., 1.), Vec3::X * 1e-6),
        Matrix([[f64::NAN; 3]; 3]),
        Matrix33::scale(f64::MAX),
    ] {
        assert!(m.quaternion().is_none());
        assert!(m.angles(AngleSequence::CardanXyz).is_none());
        assert!(m.rodrigues().is_none());
    }
    let half = Matrix33::diagonal(Vec3::new(-1., 1., -1.));
    assert_eq!(half.quaternion(), Some(Quat::new(0., 0., 1., 0.)));
    assert!(half.rodrigues().is_none());
    assert!(Matrix33::from_angle_axis(f64::NAN, Vec3::X).is_none());
    assert!(Matrix33::from_angle_axis(0., Vec3::ZERO).is_none());
    assert!(Matrix33::from_quaternion(Quat::new(2., 0., 0., 0.)).is_none());
    assert!(Matrix33::from_rodrigues(Vec3::X * f64::MAX).is_none());
}
