//! Unnormalized ChMatrix33 operations and Eigen's lower-triangle convention.
use chrono_rs::{
    math::{Quat, Vec3},
    mbd_matrix::{Matrix, Matrix33},
    rotation::AngleSequence::*,
};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn row(line: &str) -> Vec<f64> {
    line.split(',').map(|s| s.parse().unwrap()).collect()
}
fn matrix(data: &[f64]) -> Matrix33 {
    Matrix(data[..9].as_chunks::<3>().0.try_into().unwrap())
}
fn near(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (i, (&a, &b)) in actual.iter().zip(expected).enumerate() {
        assert!((a - b).abs() < 1e-13, "output {i}: {a} vs {b}");
    }
}

#[test]
fn raw_matrices_and_principal_directions() {
    let rows = include_str!("core-matrix33-raw.csv").lines();
    assert_eq!(rows.clone().count(), 9);
    for line in rows {
        let r = row(line);
        assert_eq!(r.len(), 68);
        let a = Matrix33::from_raw_quaternion(Quat::new(r[4], r[5], r[6], r[7])).unwrap();
        let b = Matrix33::from_raw_angle_axis(r[0], Vec3::new(r[1], r[2], r[3])).unwrap();
        let m = matrix(&r[8..]);
        near(a.0.as_flattened(), &r[17..26]);
        near(b.0.as_flattened(), &r[26..35]);
        near(&m.raw_quaternion().unwrap().components(), &r[35..39]);
        for (i, result) in [(39, m.raw_rodrigues()), (43, m.raw_angles(EulerZxz))] {
            assert_eq!(result.is_some(), r[i] == 1.);
            near(&xyz(result.unwrap_or(Vec3::ZERO)), &r[i + 1..i + 4]);
        }
        for (i, seq) in [(47, CardanZxy), (50, CardanZyx), (53, CardanXyz)] {
            near(&xyz(m.raw_angles(seq).unwrap()), &r[i..i + 3]);
        }

        // Eigenvectors permit independent signs and arbitrary bases when
        // moments coincide. Compare eigenspaces, not signed columns.
        let (values, axes) = m.self_adjoint_eigen().unwrap();
        near(&values, &r[56..59]);
        near(
            (axes.transpose() * axes).0.as_flattened(),
            Matrix33::scale(1.).0.as_flattened(),
        );
        let expected = matrix(&r[59..]);
        let moments = Matrix33::diagonal(Vec3::new(r[56], r[57], r[58]));
        near(
            (axes * moments * axes.transpose()).0.as_flattened(),
            (expected * moments * expected.transpose()).0.as_flattened(),
        );
    }
}

#[test]
fn raw_axes_preserve_primary_directions_after_cancellation() {
    let rows = include_str!("core-basis3.csv").lines();
    assert_eq!(rows.clone().count(), 57);
    for line in rows {
        let r = row(line);
        let d = Vec3::new(r[2], r[3], r[4]);
        let hint = (r[1] == 0.).then(|| Vec3::new(r[5], r[6], r[7]));
        let m = Matrix33::from_raw_axis(r[0] as usize, d, hint).unwrap();
        near(m.transpose().0.as_flattened(), &r[8..17]);
        near(&m.raw_quaternion().unwrap().components(), &r[17..21]);
        let probe = Vec3::new(0.25, -2., 1.5);
        near(&xyz(m * probe), &r[21..24]);
        near(&xyz(m.transpose() * probe), &r[24..27]);
    }
}

#[test]
fn finite_outputs_and_distinct_rigid_validation() {
    assert!(Matrix33::from_quaternion(Quat::ZERO).is_none());
    assert_eq!(
        Matrix33::from_raw_quaternion(Quat::ZERO),
        Some(Matrix33::scale(-1.))
    );
    assert!(Matrix33::from_raw_quaternion(Quat::new(f64::MAX, 0., 0., 0.)).is_none());
    assert!(Matrix33::from_raw_angle_axis(f64::INFINITY, Vec3::X).is_none());
    assert!(Matrix33::from_raw_axis(3, Vec3::X, None).is_none());
    let mut m = Matrix33::scale(1.);
    m.0[0][2] = f64::NAN;
    assert!(m.raw_quaternion().is_none());
    assert!(m.raw_angles(CardanZxy).is_none());
    assert!(m.self_adjoint_eigen().is_none());
}
