//! Compare exact control polygon subdivision with original Chrono curves.
use chrono_rs::{math::Vec3, nurbs::Nurbs};
use std::f64::consts::{FRAC_1_SQRT_2, PI};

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
            Some(vec![-2., -2., -2., -2., 0., 0., 6., 6., 6., 6.]),
            Some(vec![1., 2., 0.75, 1.5, 0.5, 1.]),
        )
        .unwrap(),
        Nurbs::new(
            1,
            vec![Vec3::ZERO, p(2., 0., 0.), p(3., 1., 1.), p(3., 4., 1.)],
            Some(vec![-2., -2., 0., 0., 6., 6.]),
            None,
        )
        .unwrap(),
    ]
}

#[test]
fn compare_pieces_with_untrimmed_chrono_curves() {
    let mut rows = include_str!("nurbs-split.csv").lines();
    for (id, original) in curves().iter().enumerate() {
        let (l, r) = original.split(0.25).unwrap();
        let (a, b) = original.split(0.625).unwrap();
        let pieces = [
            l,
            r,
            a,
            b,
            original.trim(0.125, 0.875).unwrap(),
            original.trim(0.25, 0.625).unwrap(),
            original.trim(0.125, 0.25).unwrap(),
        ];
        for (i, piece) in pieces.iter().enumerate() {
            for j in 0..=8 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 12);
                assert_eq!(row[..2], [id as f64, i as f64]);
                assert_eq!(piece.basis().domain(), [8. * row[2] - 2., 8. * row[3] - 2.]);
                let t = f64::from(j) / 8.;
                assert_eq!(row[4], t);
                let expected = |k: usize| Vec3::new(row[k], row[k + 1], row[k + 2]);
                assert!((piece.evaluate(t).unwrap() - expected(6)).norm() < 1e-13);
                assert!((piece.tangent(t).unwrap() - expected(9)).norm() < 1e-13);
            }
        }
        for pair in pieces[..4].as_chunks::<2>().0 {
            let total = pair[0].arc_length().unwrap() + pair[1].arc_length().unwrap();
            assert!((total - original.arc_length().unwrap()).abs() < 1e-12);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn semicircle_preserves_projective_weights_and_knot_derivatives() {
    let [arc, ..] = curves();
    let (first, second) = arc.split(0.25).unwrap();
    assert_eq!(first.weights(), &arc.weights()[..3]);
    assert_eq!(second.weights(), &arc.weights()[2..]);
    assert_eq!(first.points(), &arc.points()[..3]);
    assert_eq!(second.points(), &arc.points()[2..]);
    assert!((first.tangent(1.).unwrap() - second.tangent(0.).unwrap() * 3.).norm() < 1e-14);
    let (a, b) = second.split(0.5).unwrap();
    let w = (1. + FRAC_1_SQRT_2) / 2.;
    assert_eq!(a.weights(), &[1., w, w]);
    assert_eq!(b.weights(), &[w, w, 1.]);
    assert_eq!(a.basis().knots(), &[0., 0., 0., 3., 3., 3.]);
    assert_eq!(b.basis().knots(), &[3., 3., 3., 6., 6., 6.]);
    let middle = arc.trim(0.125, 0.625).unwrap();
    assert!((middle.arc_length().unwrap() - PI / 2.).abs() < 1e-13);
    for j in 0..=64 {
        let t = f64::from(j) / 64.;
        let original = 0.125 + t * 0.5;
        assert!((middle.evaluate(t).unwrap().norm() - 1.).abs() < 1e-14);
        assert!((middle.curvature(t).unwrap() - 1.).abs() < 1e-13);
        assert!(
            (middle.second_derivative(t).unwrap() - arc.second_derivative(original).unwrap())
                .norm()
                < 1e-13
        );
    }
}

#[test]
fn nonclamped_curves_scale_weights_before_subdivision() {
    for w in [f64::MAX, 1e-280] {
        let curve = Nurbs::new(
            2,
            vec![Vec3::X * 3., Vec3::Y, Vec3::Z, -Vec3::Y],
            Some(vec![-4., -2., 0., 1., 2., 3., 5.]),
            Some(vec![w; 4]),
        )
        .unwrap();
        let cut = curve.trim(0.125, 0.75).unwrap();
        assert!(cut.weights().iter().all(|&x| x == w));
        for i in 0..=32 {
            let t = f64::from(i) / 32.;
            assert!(
                (cut.evaluate(t).unwrap() - curve.evaluate(0.125 + t * 0.625).unwrap()).norm()
                    < 1e-13
            );
        }
    }
}

#[test]
fn reject_invalid_or_unrepresentable_ranges() {
    let [arc, ..] = curves();
    for t in [-1., 0., 1., 2., f64::NAN, f64::INFINITY, f64::MIN_POSITIVE] {
        assert!(arc.split(t).is_none());
    }
    for (a, b) in [
        (0.5, 0.5),
        (0.8, 0.2),
        (-0.5, 1.),
        (0., 2.),
        (0., f64::NAN),
        (f64::MIN_POSITIVE, 1.),
    ] {
        assert!(arc.trim(a, b).is_none());
    }
    assert_eq!(arc.trim(0., 1.).unwrap(), arc);
}
