//! ChLineNurbs positions, knot derivatives and independent chord length estimates.
use chrono_rs::{math::Vec3, nurbs::Nurbs};
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};

fn circle() -> Nurbs {
    Nurbs::new(
        2,
        vec![Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        None,
        Some(vec![1., FRAC_1_SQRT_2, 1.]),
    )
    .unwrap()
}

#[test]
fn matches_chrono_on_uniform_and_nonuniform_knots() {
    let p = Vec3::new;
    let curves = [
        Nurbs::new(1, vec![-Vec3::X, Vec3::X], None, None).unwrap(),
        circle(),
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
            Some(vec![-2., -2., -2., -2., 1., 1., 4., 4., 4., 4.]),
            Some(vec![1., 2., 0.75, 1.5, 0.5, 1.]),
        )
        .unwrap(),
        Nurbs::new(
            1,
            vec![p(1., 2., 3.), p(4., 2., 3.), p(4., 6., 3.)],
            Some(vec![2., 2., 3., 6., 6.]),
            None,
        )
        .unwrap(),
        Nurbs::new(
            3,
            vec![
                Vec3::X,
                p(1., 2., 0.),
                p(0., 3., 4.),
                p(-1., 2., 1.),
                p(-2., 1., 2.),
            ],
            None,
            None,
        )
        .unwrap(),
    ];
    let mut rows = include_str!("core-nurbs.csv").lines();
    for (id, curve) in curves.iter().enumerate() {
        let length = curve.arc_length().unwrap();
        for i in 0..=16 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            let t = f64::from(i) / 16.;
            assert_eq!(row.len(), 9);
            assert_eq!(row[..2], [id as f64, t]);
            let pos = curve.evaluate(t).unwrap();
            let tangent = curve.tangent(t).unwrap();
            assert!((pos - p(row[2], row[3], row[4])).norm() < 1e-12);
            assert!((tangent - p(row[5], row[6], row[7])).norm() < 1e-12);
            // Length(16384) is a dense sum of chords, hence a lower bound.
            assert!(length >= row[8] - 1e-12 && length - row[8] < 3e-9);
        }
    }
    assert!(rows.next().is_none());
    // At the corner u=3 the right derivative in knot coordinates is 4/3.
    assert!((curves[3].tangent(0.25).unwrap() - Vec3::Y * (4. / 3.)).norm() < 1e-14);
}

#[test]
fn quarter_circle_has_orthogonal_derivatives_and_exact_length() {
    let c = circle();
    for i in 0..=100 {
        let t = f64::from(i) / 100.;
        let p = c.evaluate(t).unwrap();
        assert!((p.norm() - 1.).abs() < 1e-14);
        assert!(p.dot(c.tangent(t).unwrap()).abs() < 1e-14);
    }
    assert!((c.arc_length().unwrap() - FRAC_PI_2).abs() < 1e-13);
}

#[test]
fn validates_control_data_and_normalized_parameters() {
    let points = vec![Vec3::ZERO, Vec3::X];
    for degree in [0, 2, usize::MAX] {
        assert!(Nurbs::new(degree, points.clone(), None, None).is_none());
    }
    for weights in [
        vec![1.],
        vec![0., 1.],
        vec![-1., 1.],
        vec![f64::INFINITY, 1.],
    ] {
        assert!(Nurbs::new(1, points.clone(), None, Some(weights)).is_none());
    }
    for knots in [vec![0., 1.], vec![0., 0., 1., 0.], vec![0.; 4]] {
        assert!(Nurbs::new(1, points.clone(), Some(knots), None).is_none());
    }
    assert!(Nurbs::new(1, vec![Vec3::X, Vec3::Y * f64::NAN], None, None).is_none());
    let c = circle();
    for t in [-0.001, 1.001, f64::INFINITY, f64::NAN] {
        assert!(c.evaluate(t).is_none());
        assert!(c.tangent(t).is_none());
    }
    for w in [1e-300, 1e300] {
        let line = Nurbs::new(1, points.clone(), None, Some(vec![w, w])).unwrap();
        assert_eq!(line.tangent(0.5), Some(Vec3::X));
    }
}

#[test]
fn inactive_control_points_cannot_cancel_the_endpoint() {
    let c = Nurbs::new(
        1,
        vec![Vec3::X * 1e30, Vec3::X],
        None,
        Some(vec![1e300, 1e-300]),
    )
    .unwrap();
    assert_eq!(c.evaluate(1.), Some(Vec3::X));
}
