//! ChSurfaceNurbs samples and independent normalized partial derivatives.
use chrono_rs::{
    math::Vec3,
    nurbs_surface::{Axis, NurbsSurface},
};
use std::f64::consts::FRAC_1_SQRT_2;

fn cylinder() -> NurbsSurface {
    let points = [Vec3::X, Vec3::X + Vec3::Y, Vec3::Y]
        .into_iter()
        .flat_map(|p| [p, p + Vec3::Z * 2.])
        .collect();
    NurbsSurface::new(
        [2, 1],
        [3, 2],
        points,
        [None, None],
        Some(vec![1., 1., FRAC_1_SQRT_2, FRAC_1_SQRT_2, 1., 1.]),
    )
    .unwrap()
}

#[test]
fn matches_chrono_patches() {
    let p = Vec3::new;
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for i in 0..3 {
        for j in 0..5 {
            points.push(p(
                i as f64,
                0.5 * j as f64,
                0.25 * (i * j) as f64 + 0.125 * (j * j) as f64,
            ));
            weights.push(1. + 0.125 * ((i + 2 * j) % 4) as f64);
        }
    }
    let mut extrusion = Vec::new();
    let mut ew = Vec::new();
    for (x, z, a) in [
        (0., 0., 1.),
        (0.4, 0.8, 1.25),
        (8. / 7., 12. / 7., 1.75),
        (2., 0., 1.),
    ] {
        for (y, b) in [(0., 1.), (12. / 11., 1.375), (2., 2.)] {
            extrusion.push(p(x, y, z));
            ew.push(a * b);
        }
    }
    let patches = [
        NurbsSurface::new(
            [1, 1],
            [2, 2],
            vec![
                p(-1., -1., 0.),
                p(-1., 1., 0.),
                p(1., -1., 0.),
                p(1., 1., 0.),
            ],
            [None, None],
            None,
        )
        .unwrap(),
        cylinder(),
        NurbsSurface::new(
            [1, 3],
            [3, 5],
            points,
            [
                Some(vec![-1., -1., 2., 7., 7.]),
                Some(vec![2., 2., 2., 2., 7., 10., 10., 10., 10.]),
            ],
            Some(weights),
        )
        .unwrap(),
        NurbsSurface::new(
            [2, 1],
            [4, 3],
            extrusion,
            [
                Some(vec![-2., -2., -2., 0., 6., 6., 6.]),
                Some(vec![2., 2., 5., 10., 10.]),
            ],
            Some(ew),
        )
        .unwrap(),
    ];
    let mut variants = patches.each_ref().map(|p| {
        let u = p.elevate_degree(Axis::U).unwrap();
        let v = p.elevate_degree(Axis::V).unwrap();
        let uv = u.elevate_degree(Axis::V).unwrap();
        let vu = v.elevate_degree(Axis::U).unwrap();
        for axis in [Axis::U, Axis::V] {
            assert_eq!(uv.basis(axis).degree(), p.basis(axis).degree() + 1);
        }
        vec![p.clone(), u, v, uv, vu]
    });
    for (a, b) in [(Axis::U, Axis::V), (Axis::V, Axis::U)] {
        let knot = |axis| if axis == Axis::U { 0. } else { 5. };
        let first = patches[3].remove_knot(a, knot(a)).unwrap();
        let both = first.remove_knot(b, knot(b)).unwrap();
        assert_eq!(both.size(), [3, 2]);
        assert_eq!(both.weights(), [1., 2., 2., 4., 1., 2.]);
        variants[3].extend([first, both]);
    }
    assert!(patches[2].remove_knot(Axis::U, 2.).is_none());
    assert!(patches[2].remove_knot(Axis::V, 7.).is_none());
    let mut count = 0;
    for line in include_str!("core-surface.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 24);
        for patch in &variants[row[0] as usize] {
            let (u, v) = (row[1], row[2]);
            let d = patch.derivatives(u, v).unwrap();
            let actual = [
                patch.evaluate(u, v).unwrap(),
                patch.normal(u, v).unwrap(),
                d.du,
                d.dv,
                d.duu,
                d.duv,
                d.dvv,
            ];
            // Chrono GetNormal and the first/second derivative oracle use finite differences.
            for ((x, tol), r) in actual
                .into_iter()
                .zip([1e-13, 1e-7, 3e-9, 3e-9, 6e-6, 6e-6, 6e-6])
                .zip(row[3..].as_chunks::<3>().0)
            {
                assert!(
                    (x - p(r[0], r[1], r[2])).norm() < tol,
                    "row {count}: {x:?} vs {r:?}"
                );
            }
        }
        count += 1;
    }
    assert_eq!(count, 100);
}

#[test]
fn quarter_cylinder_curvature_and_axial_derivative() {
    let patch = cylinder();
    for i in 0..=32 {
        let u = i as f64 / 32.;
        let d = patch.derivatives(u, 0.75).unwrap();
        let radial = patch.evaluate(u, 0.75).unwrap() - Vec3::Z * 1.5;
        assert!((radial.norm() - 1.).abs() < 1e-14);
        assert!((patch.normal(u, 0.75).unwrap() - radial).norm() < 1e-14);
        assert!((d.duu.dot(radial) + d.du.norm_squared()).abs() < 1e-13);
        assert!((d.dv - Vec3::Z * 2.).norm() < 1e-14);
        assert!(d.duv.norm() + d.dvv.norm() < 1e-14);
    }
}

#[test]
fn malformed_grids_and_collapsed_patch() {
    let flat = vec![Vec3::X; 4];
    for (degree, size) in [
        ([0, 1], [2, 2]),
        ([1, 2], [2, 2]),
        ([1, 1], [2, 3]),
        ([1, 1], [usize::MAX, 2]),
    ] {
        assert!(NurbsSurface::new(degree, size, flat.clone(), [None, None], None).is_none());
    }
    let make =
        |points, knots, weights| NurbsSurface::new([1, 1], [2, 2], points, [None, knots], weights);
    assert!(make(vec![Vec3::X * f64::NAN; 4], None, None).is_none());
    assert!(make(flat.clone(), Some(vec![0., 1., 0., 1.]), None).is_none());
    for w in [
        vec![1.; 3],
        vec![0.; 4],
        vec![-1.; 4],
        vec![f64::INFINITY; 4],
    ] {
        assert!(make(flat.clone(), None, Some(w)).is_none());
    }
    let patch = make(flat, None, None).unwrap();
    assert_eq!(patch.evaluate(0.5, 0.5), Some(Vec3::X));
    assert!(patch.normal(0.5, 0.5).is_none());
    assert!(patch.evaluate(-0.1, 1.).is_none());
    assert!(patch.derivatives(0., f64::NAN).is_none());
}

#[test]
fn removing_a_knot_requires_every_row_to_agree() {
    // A line on the first row, a shallow kink out of plane on the second.
    let mut points = vec![
        Vec3::ZERO,
        Vec3::Y,
        Vec3::Y * 2.,
        Vec3::X,
        Vec3::X + Vec3::Y,
        Vec3::X + Vec3::Y * 2.,
    ];
    points[4].z = 1e-12;
    let patch = NurbsSurface::new([1, 1], [2, 3], points, [None, None], None).unwrap();
    let prior = patch.clone();
    assert!(patch.remove_knot(Axis::V, 0.5).is_none());
    assert_eq!(patch, prior);
    assert_eq!(patch.evaluate(1., 0.5).unwrap(), patch.points()[4]);
}
