//! Compare degree elevation and inverse insertion with original Chrono curves.
use chrono_rs::{math::Vec3, nurbs::Nurbs};
use std::f64::consts::FRAC_1_SQRT_2;

fn curves() -> [Nurbs; 3] {
    let p = Vec3::new;
    [
        Nurbs::new(
            2,
            vec![
                Vec3::X,
                Vec3::X + Vec3::Y,
                Vec3::Y,
                Vec3::Y - Vec3::X,
                -Vec3::X,
            ],
            Some(vec![-2., -2., -2., 0., 0., 6., 6., 6.]),
            Some(vec![1., FRAC_1_SQRT_2, 1., FRAC_1_SQRT_2, 1.]),
        )
        .unwrap(),
        Nurbs::new(
            3,
            vec![
                Vec3::ZERO,
                p(1., 1., 0.),
                p(1., 2., 1.),
                p(2., 1., 3.),
                p(4., 2., -1.),
                p(5., 0., 1.),
            ],
            Some(vec![-2., -2., -2., -2., 0., 2., 6., 6., 6., 6.]),
            Some(vec![1., 2., 0.75, 1.5, 0.5, 1.]),
        )
        .unwrap(),
        Nurbs::new(
            2,
            vec![
                Vec3::ZERO,
                p(0.4, 0.8, 0.),
                p(8. / 7., 12. / 7., 2. / 7.),
                p(2., 0., 2.),
            ],
            Some(vec![-2., -2., -2., 0., 6., 6., 6.]),
            Some(vec![1., 1.25, 1.75, 1.]),
        )
        .unwrap(),
    ]
}

#[test]
fn knots_and_derivatives_follow_original_chrono_curves() {
    let mut rows = include_str!("nurbs-elevate.csv").lines();
    for (id, source) in curves().iter().enumerate() {
        let elevated = source.elevate_degree().unwrap();
        let knots = source.basis().knots();
        let mut expected = Vec::new();
        for group in knots.chunk_by(|a, b| a == b) {
            expected.extend_from_slice(group);
            expected.push(group[0]);
        }
        assert_eq!(elevated.basis().knots(), expected);
        assert_eq!(elevated.basis().degree(), source.basis().degree() + 1);
        let mut variants = vec![source.clone(), elevated.elevate_degree().unwrap(), elevated];
        if id == 2 {
            let reduced = source.remove_knot(0.).unwrap();
            assert_eq!(reduced.basis().knots(), [-2., -2., -2., 6., 6., 6.]);
            assert_eq!(reduced.weights(), [1., 2., 1.]);
            variants.push(reduced);
        } else {
            assert!(source.remove_knot(0.).is_none());
        }
        for _ in 0..15 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 11);
            assert_eq!(row[0], id as f64);
            let t = row[1];
            for curve in &variants {
                let values = [
                    curve.evaluate(t),
                    curve.tangent(t),
                    curve.second_derivative(t),
                ];
                for (value, xyz) in values.into_iter().zip(row[2..].as_chunks::<3>().0) {
                    let err = (value.unwrap() - Vec3::new(xyz[0], xyz[1], xyz[2])).norm();
                    assert!(err < 2e-12, "curve {id}, t={t}, error={err}");
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn jump_and_invalid_edits() {
    let curve = Nurbs::new(
        1,
        vec![Vec3::ZERO, Vec3::X, Vec3::Z, Vec3::Y],
        Some(vec![-2., -2., 0., 0., 6., 6.]),
        None,
    )
    .unwrap();
    let elevated = curve.elevate_degree().unwrap();
    assert_eq!(
        elevated.basis().knots(),
        [-2., -2., -2., 0., 0., 0., 6., 6., 6.]
    );
    for t in [0., 0.125, 0.25, 0.75, 1.] {
        assert!((curve.evaluate(t).unwrap() - elevated.evaluate(t).unwrap()).norm() < 1e-14);
    }
    for u in [-2., 6., 0., 0.25, f64::NAN, f64::INFINITY] {
        assert!(curve.remove_knot(u).is_none());
    }
    let line = Nurbs::new(
        1,
        vec![Vec3::ZERO, Vec3::X, Vec3::X, Vec3::X * 2.],
        Some(vec![0., 0., 1., 1., 2., 2.]),
        None,
    )
    .unwrap();
    assert_eq!(
        line.remove_knot(1.)
            .unwrap()
            .remove_knot(1.)
            .unwrap()
            .points(),
        [Vec3::ZERO, Vec3::X * 2.]
    );
    let unclamped = Nurbs::new(
        1,
        vec![Vec3::ZERO, Vec3::X],
        Some(vec![-1., 0., 1., 2.]),
        None,
    )
    .unwrap();
    assert!(unclamped.elevate_degree().is_none());
    let limit = Nurbs::new(128, vec![Vec3::Y; 129], None, None).unwrap();
    assert!(limit.elevate_degree().is_none());
    let long = Nurbs::new(2, vec![Vec3::Y; 5000], None, None).unwrap();
    assert!(long.elevate_degree().is_none());
}
