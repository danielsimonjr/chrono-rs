//! Replay ChLine's bounded projection and ChBasisToolsNurbs derivatives.
use chrono_rs::{line_spline::Line, math::Vec3, nurbs::Nurbs};
use std::f64::consts::FRAC_1_SQRT_2;

fn cubic() -> Nurbs {
    let p = Vec3::new;
    Nurbs::new(
        3,
        vec![
            p(1., 2., -1.),
            p(1., 3., -1.),
            p(1., 3., -2.),
            p(1., 4., -2.),
            p(1., 5., -2.),
            p(2., 5., -1.),
            p(3., 5., -2.),
        ],
        Some(vec![-2., -2., -2., -2., 1., 1., 1., 6., 6., 6., 6.]),
        Some(vec![1., 1., 1., 1., 5. / 3., 0.625, 1.25]),
    )
    .unwrap()
}

fn semicircle(radius: f64, weight: f64) -> Nurbs {
    let x = radius * Vec3::X;
    let y = radius * Vec3::Y;
    let w = weight * FRAC_1_SQRT_2;
    Nurbs::new(
        2,
        vec![x, x + y, y, y - x, -x],
        Some(vec![0., 0., 0., 0.5, 0.5, 1., 1., 1.]),
        Some(vec![weight, w, weight, w, weight]),
    )
    .unwrap()
}

#[test]
fn projected_points_and_one_sided_curvature_match_chrono() {
    let mut rows = include_str!("nurbs-projection.csv").lines();
    for (id, c) in [cubic(), semicircle(1., 1.)].iter().enumerate() {
        for i in 0..22 {
            let r: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 17);
            assert_eq!(r[0], id as f64);
            let v = |j: usize| Vec3::new(r[j], r[j + 1], r[j + 2]);
            let t = r[1];
            assert!((c.second_derivative(t).unwrap() - v(2)).norm() < 1e-12);
            assert!((c.curvature(t).unwrap() - r[5]).abs() < 1e-12);
            let p = c.project(v(6), r[9]).unwrap();
            assert!(
                (p.parameter - r[10]).abs() < 1e-14,
                "curve {id}, row {i}: {p:?}"
            );
            assert_eq!(p.converged, r[11] == 1.);
            assert!((p.point - v(12)).norm() < 1e-12);
            assert!((p.distance - r[15]).abs() < 1e-12);
            assert!((p.curvature.unwrap() - r[16]).abs() < 1e-12);
            let nearest = c.nearest(v(6), r[9]).unwrap();
            assert_eq!(nearest.parameter, p.parameter);
            assert_eq!(nearest.converged, p.converged);
        }
    }
    assert!(rows.next().is_none());
    let c = cubic();
    assert!((c.tangent(0.375).unwrap() - Vec3::Y).norm() < 1e-14);
    assert!((c.curvature(0.375).unwrap() - 0.15 * 2f64.sqrt()).abs() < 1e-14);
    assert!((c.curvature(0.375 - 1e-10).unwrap() - 2. / 3.).abs() < 1e-9);
}

#[test]
fn curvature_scales_with_radius_and_is_invariant_under_weight_scaling() {
    for r in [1e-150, 1., 1e150] {
        for w in [1e-300, 1e300] {
            let curve = semicircle(r, w);
            for i in 0..=32 {
                assert!((curve.curvature(f64::from(i) / 32.).unwrap() * r - 1.).abs() < 1e-13);
            }
        }
    }
    // A weighted line has nonconstant speed and zero curvature.
    let line = Nurbs::new(1, vec![Vec3::ZERO, Vec3::X], None, Some(vec![1., 2.])).unwrap();
    assert_eq!(line.second_derivative(0.), Some(-4. * Vec3::X));
    assert_eq!(line.curvature(0.), Some(0.));
}

#[test]
fn stationary_points_keep_the_projection_without_a_curvature() {
    let point = Nurbs::new(2, vec![Vec3::ZERO; 3], None, Some(vec![1., 2., 3.])).unwrap();
    let p = point.project(Vec3::Y, 0.).unwrap();
    assert!(p.converged);
    assert_eq!(p.point, Vec3::ZERO);
    assert_eq!(p.distance, 1.);
    assert_eq!(p.curvature, None);
    let cusp = Nurbs::new(2, vec![Vec3::X, Vec3::ZERO, Vec3::X], None, None).unwrap();
    assert_eq!(cusp.second_derivative(0.5), Some(Vec3::X * 4.));
    assert_eq!(cusp.curvature(0.5), None);
    for t in [-1., 1.1, f64::NAN, f64::INFINITY] {
        assert!(cusp.second_derivative(t).is_none());
        assert!(cusp.curvature(t).is_none());
    }
    for tol in [-1., f64::NAN, f64::INFINITY] {
        assert!(cusp.project(Vec3::X, tol).is_none());
    }
    assert!(cusp.project(Vec3::X * f64::NAN, 0.).is_none());
}
