//! ChIrrNodeShape surface mesh buffers recorded by irrlicht-surface.sh.
use chrono_rs::{color::Color, math::Vec3, nurbs_surface::NurbsSurface};

fn patch() -> NurbsSurface {
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            points.push(Vec3::new(
                i as f64 - 0.75,
                j as f64 - 0.5,
                (i * j - 1) as f64 / 8.,
            ));
            weights.push(if i == 1 && j == 1 { 2.5 } else { 1. });
        }
    }
    NurbsSurface::new([2, 2], [3, 3], points, [None, None], Some(weights)).unwrap()
}

#[test]
fn filled_grid_and_wireframe_after_edit() {
    let mut patch = patch();
    let rows = include_str!("irrlicht-surface.csv").lines();
    assert_eq!(rows.clone().count(), 4);
    for (k, row) in rows.enumerate() {
        let a: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        if k == 2 {
            assert!(patch.set_control(1, 1, Vec3::new(0.25, 0.5, 2.), None));
        }
        let (resolution, color) = if k < 2 {
            ([2, 1], Color::new(0.25, 0.5, 0.75))
        } else {
            ([3, 3], Color::new(0.125, 0.375, 1.))
        };
        let view = patch
            .irrlicht_surface(resolution, k == 1 || k == 2, color)
            .unwrap();
        let count = view.positions.len();
        assert_eq!(view.normals.len(), count);
        assert_eq!(
            &a[..8],
            &[
                k as f64,
                view.resolution[0] as f64,
                view.resolution[1] as f64,
                f64::from(view.wireframe),
                f64::from(!view.wireframe),
                0.,
                count as f64,
                view.indices.len() as f64
            ]
        );
        for (&expected, value) in a[8..14].iter().zip(view.bounds.into_iter().flatten()) {
            assert_eq!(f64::from(value), expected);
        }
        let mut offset = 14;
        for (p, n) in view.positions.iter().zip(view.normals) {
            assert_eq!(p.map(f64::from), a[offset..offset + 3]);
            assert_eq!(n.map(f64::from), a[offset + 3..offset + 6]);
            assert_eq!(f64::from(view.argb), a[offset + 6]);
            offset += 7;
        }
        assert_eq!(
            view.indices.into_iter().map(f64::from).collect::<Vec<_>>(),
            a[offset..]
        );
    }
}

#[test]
fn edits_and_sampling_limits() {
    let mut patch = patch();
    let p = Vec3::new(0.25, 0.5, 2.);
    let original = patch.clone();
    assert!(!patch.set_control(1, 1, p, Some(0.)));
    assert!(!patch.set_control(0, 3, p, None));
    assert!(!patch.set_control(2, 2, p * f64::NAN, Some(1.)));
    assert_eq!(patch, original);
    assert!(patch.set_control(1, 1, p, Some(1.)));
    assert_eq!(patch.evaluate(0.5, 0.5).unwrap().z, 0.5);
    for size in [[0, 1], [65536, 65536], [1, usize::MAX]] {
        for wire in [true, false] {
            assert!(patch.irrlicht_surface(size, wire, Color::WHITE).is_none());
        }
    }
    let flat = NurbsSurface::new([1, 1], [2, 2], vec![Vec3::ZERO; 4], [None, None], None).unwrap();
    assert!(flat.normal(0., 0.).is_none());
    assert_eq!(flat.display_normal(0., 0.), Some(Vec3::X));
    assert!(flat.display_normal(-0.1, 0.).is_none());
}
