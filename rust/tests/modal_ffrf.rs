//! Evaluate the rotational-boundary component reduced by modal-ffrf.sh.
use chrono_rs::{
    ffrf::Model,
    math::{Quat, Vec3},
};
fn numbers(s: &str) -> Vec<f64> {
    s.split(',').map(|v| v.parse().unwrap()).collect()
}
fn quat(a: &[f64]) -> Quat {
    Quat::new(a[0], a[1], a[2], a[3])
}
fn vec3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}
#[test]
fn slewing_part() {
    let mut lines = include_str!("modal-ffrf.csv").lines();
    let input = numbers(lines.next().unwrap());
    let mut values = input.as_slice();
    let mut take = |n| values.split_off(..n).unwrap();
    let n = take(1)[0] as usize;
    let b = take(1)[0] as usize;
    assert_eq!((n, b), (24, 2));
    let d = n + 6;
    let boundary = take(3 * b)
        .as_chunks::<3>()
        .0
        .iter()
        .map(|v| vec3(v))
        .collect::<Vec<_>>();
    let rotations = take(4 * b)
        .as_chunks::<4>()
        .0
        .iter()
        .map(|v| quat(v))
        .collect::<Vec<_>>();
    let model = Model {
        boundary: &boundary,
        rotations: &rotations,
        stiffness: take(n * n),
        damping: take(n * n),
        gamma: take(6 * n),
        m0: take(d * d),
        c: take(3 * n * d),
        h: take(9 * n * n),
    };
    assert!(values.is_empty());
    assert_eq!(lines.clone().count(), 5);
    for line in lines {
        let row = numbers(line);
        let (q, speed) = (&row[8..8 + n], &row[8 + n..8 + n + d]);
        let e = model
            .evaluate(quat(&row[1..]), vec3(&row[5..]), q, speed)
            .unwrap();
        let output = e
            .elastic_rate
            .iter()
            .chain(&e.convective)
            .chain(&e.local_mass)
            .chain(&e.mass)
            .chain(&e.force)
            .chain(&e.constraint)
            .chain(&e.constraint_rate)
            .chain(&e.jacobian);
        let expected = &row[8 + n + d..];
        assert_eq!(output.clone().count(), expected.len());
        for (i, (&x, &y)) in output.zip(expected).enumerate() {
            assert!(
                (x - y).abs() < 2e-9 * (1. + y.abs()),
                "time {}, field {i}: {x} != {y}",
                row[0]
            );
        }
        let mut bad = q.to_vec();
        bad[3] = std::f64::consts::PI;
        assert!(model
            .evaluate(Quat::IDENTITY, Vec3::ZERO, &bad, speed)
            .is_none());
    }
}

#[test]
fn xyz_rigid_motion_and_dependent_axes() {
    // Three points with no deformation rate, a rotating frame and a
    // common world velocity. The derivative of every mean axis vanishes.
    let boundary = [Vec3::ZERO, Vec3::X, Vec3::Y];
    let mut gamma = [0.; 54];
    for i in 0..6 {
        gamma[6 * i + i] = 1.;
    }
    let mut m = [0.; 225];
    for i in 0..15 {
        m[i * 15 + i] = 1.;
    }
    let model = Model {
        boundary: &boundary,
        rotations: &[],
        stiffness: &[0.; 81],
        damping: &[],
        gamma: &gamma,
        m0: &m,
        c: &[0.; 405],
        h: &[0.; 729],
    };
    let v = [1., 2., 3., 1., 3., 3., 0., 2., 3., 1., 2., 3., 0., 0., 1.];
    let e = model
        .evaluate(Quat::IDENTITY, Vec3::ZERO, &[0.; 9], &v)
        .unwrap();
    assert_eq!(e.elastic_rate, [0.; 9]);
    assert_eq!(e.constraint_rate, [0.; 6]);
    assert_eq!(&e.convective[9..15], &[1., 0., 0., 0., 1., 0.]);
    let mut dependent = gamma;
    dependent[1] = 1.;
    dependent[7] = 0.;
    let bad = Model {
        gamma: &dependent,
        ..model
    };
    assert!(bad
        .evaluate(Quat::IDENTITY, Vec3::ZERO, &[0.; 9], &v)
        .is_none());
}
