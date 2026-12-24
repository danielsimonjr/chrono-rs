//! Chrono ChSurfaceNurbs plus ChTriangleMeshConnected::RefineMeshEdges.
use chrono_rs::{math::Vec3, nurbs_surface::NurbsSurface};
use std::f64::consts::FRAC_1_SQRT_2;

fn patch(id: usize) -> NurbsSurface {
    if id == 0 {
        return NurbsSurface::default();
    }
    let mut points = Vec::new();
    let mut weights = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            if id == 1 {
                points.push(Vec3::new(
                    f64::from(i != 2),
                    f64::from(i != 0),
                    j as f64 * 0.5,
                ));
                weights.push(if i == 1 { FRAC_1_SQRT_2 } else { 1. });
            } else {
                let corner = i == 2 && j == 2;
                points.push(Vec3::new(i as f64 * 0.5, j as f64 * 0.5, f64::from(corner)));
                weights.push(if corner { 1.5 } else { 1. });
            }
        }
    }
    NurbsSurface::new([2, 2], [3, 3], points, [None, None], Some(weights)).unwrap()
}

fn hole() -> Vec<Vec<[f64; 2]>> {
    vec![
        vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.]],
        vec![
            [0.375, 0.375],
            [0.375, 0.625],
            [0.625, 0.625],
            [0.625, 0.375],
        ],
    ]
}

#[test]
fn matches_cpp_bisections_and_sampled_error() {
    let mut cases = 0;
    for row in include_str!("nurbs-adaptive.csv").lines() {
        let a: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        let (id, tol, n, m) = (a[0] as usize, a[1], a[5] as usize, a[6] as usize);
        let loops = if id == 3 { hole() } else { Vec::new() };
        let p = patch(id);
        assert!(p.tessellate_adaptive(&loops, tol, m - 1, false).is_none());
        let result = p.tessellate_adaptive(&loops, tol, m, false).unwrap();
        assert_eq!(result.passes, a[2] as usize);
        assert!(result.max_deviation <= tol && (result.max_deviation - a[3]).abs() < 2e-15);
        let view = result.surface;
        assert!((view.mesh.area() - a[4]).abs() < 1e-13);
        assert_eq!(view.uv.len(), n);
        assert_eq!(view.mesh.faces().len(), m);
        assert_eq!(a.len(), 7 + 5 * n + 3 * m);
        for (i, v) in view.mesh.vertices().iter().enumerate() {
            let k = 7 + 5 * i;
            assert_eq!(view.uv[i], [a[k], a[k + 1]]);
            assert!((*v - Vec3::new(a[k + 2], a[k + 3], a[k + 4])).norm() < 2e-15);
            assert!((view.normals[i].norm() - 1.).abs() < 1e-14);
        }
        for (face, expected) in view
            .mesh
            .faces()
            .iter()
            .zip(a[7 + 5 * n..].as_chunks::<3>().0)
        {
            assert_eq!(face.map(|i| i as f64), *expected);
        }
        // Every interior edge is shared; no orphan segments at adaptive joins.
        let mut boundary = 0.;
        for ([i, j], adj) in view.mesh.edge_faces() {
            if adj.len() == 1 {
                let [x, y] = view.uv[i];
                let [u, v] = view.uv[j];
                boundary += (u - x).hypot(v - y);
            } else {
                assert_eq!(adj.len(), 2);
            }
        }
        assert_eq!(boundary, if id == 3 { 5. } else { 4. });
        cases += 1;
    }
    assert_eq!(cases, 10);
}

#[test]
fn reverse_and_failure_limits() {
    let p = patch(2);
    let loops = hole();
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(p.tessellate_adaptive(&loops, bad, 128, false).is_none());
    }
    assert!(p.tessellate_adaptive(&loops, 1e-15, 24, false).is_none());
    assert!(p.tessellate_adaptive(&loops, 0.01, 65537, false).is_none());
    let front = p
        .tessellate_adaptive(&loops, 0.025, 128, false)
        .unwrap()
        .surface;
    let back = p
        .tessellate_adaptive(&loops, 0.025, 128, true)
        .unwrap()
        .surface;
    assert_eq!(front.uv, back.uv);
    assert_eq!(front.mesh.vertices(), back.mesh.vertices());
    for (&[a, b, c], &other) in front.mesh.faces().iter().zip(back.mesh.faces()) {
        assert_eq!([a, c, b], other);
    }
    for (n, r) in front.normals.iter().zip(back.normals) {
        assert_eq!(-*n, r);
    }
}
