//! Replay ChTriangleMeshConnected::RefineMeshEdges, including propagation.
use chrono_rs::{math::Vec3, surface::TriangleMesh};

fn patch(width: f64) -> TriangleMesh {
    TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X * width + Vec3::Y],
        vec![[0, 1, 2], [1, 3, 2]],
    )
    .unwrap()
}

#[test]
fn chrono_passes_match_topology_fields_and_quality() {
    let rows = include_str!("mesh-refine.csv");
    assert_eq!(rows.lines().count(), 9);
    let mut mesh = patch(2.);
    let mut marks = vec![];
    let mut field = vec![];
    for line in rows.lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let id = row[0] as usize;
        if row[1] == 0. {
            mesh = patch(if id == 1 { 1. } else { 2. });
            marks = match id {
                0 => vec![1],
                1 | 4 => vec![0, 1],
                _ => vec![0],
            };
            field = vec![0., 1., 4., 9.];
        }
        let result = if id == 4 {
            mesh.refine_edges_by(&marks, row[2], 64, |a, b, m| {
                assert!(a < b);
                let p = m.vertices()[b] - m.vertices()[a];
                Vec3::new(2. * p.x + p.y, 0.25 * p.y, p.z).norm()
            })
        } else {
            mesh.refine_edges(&marks, row[2], 64)
        }
        .unwrap();
        assert_eq!(
            result.splits().len() + mesh.vertices().len(),
            row[3] as usize
        );
        result.interpolate(&mut field).unwrap();
        mesh = result.mesh;
        marks = result.marked;
        assert_eq!(mesh.faces().len(), row[4] as usize);
        assert_eq!(marks.len(), row[5] as usize);
        assert!(mesh.connectivity(true).edge_manifold);
        assert_eq!(mesh.area(), row[6]);
        let mut angle = std::f64::consts::PI;
        for p in mesh.face_vertices() {
            for i in 0..3 {
                let a = p[(i + 1) % 3] - p[i];
                let b = p[(i + 2) % 3] - p[i];
                let n = a.cross(b);
                assert!(n.z > 0.);
                angle = angle.min(n.norm().atan2(a.dot(b)));
            }
        }
        assert!((angle - row[7]).abs() < 1e-14);
        let mut values: Vec<_> = mesh
            .vertices()
            .iter()
            .flat_map(|p| [p.x, p.y, p.z])
            .collect();
        values.extend(
            mesh.faces()
                .iter()
                .flatten()
                .chain(&marks)
                .map(|&i| i as f64),
        );
        values.extend_from_slice(&field);
        assert_eq!(values, row[8..], "case {id} pass {}", row[1]);
    }
}

#[test]
fn propagation_is_bounded_and_retryable() {
    let mesh = patch(2.);
    assert!(mesh.refine_edges(&[0], 0.4, 1).is_none());
    let result = mesh.refine_edges(&[0], 0.4, 2).unwrap();
    assert_eq!(result.splits(), &[[2, 3], [1, 2]]);
    assert_eq!(mesh.vertices().len(), 4);
    let mut invalid = vec![0., f64::MAX, f64::MAX, 0.];
    let before = invalid.clone();
    assert!(result.interpolate(&mut invalid).is_none());
    assert_eq!(invalid, before);
    for cost in [f64::NAN, -1., f64::INFINITY] {
        assert!(mesh.refine_edges_by(&[0], 1., 2, |_, _, _| cost).is_none());
    }
    assert!(mesh.refine_edges(&[2], 1., 2).is_none());
    assert!(mesh.refine_edges(&[0], 0., 2).is_none());
    assert!(mesh.refine_edges(&[], 1., 65537).is_none());
    assert!(mesh.refine_edges(&[1], 2., 0).unwrap().marked.is_empty());
    let cycle = TriangleMesh::new(
        vec![Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO],
        vec![[3, 1, 0], [3, 2, 1], [3, 0, 2]],
    )
    .unwrap();
    assert!(cycle.refine_edges_by(&[0], 0.5, 42, |_, _, _| 1.).is_none());
    let fork = TriangleMesh::new(
        vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Y],
        vec![[0, 1, 2], [0, 1, 3], [0, 1, 4]],
    )
    .unwrap();
    assert!(fork.refine_edges(&[0], 0.5, 42).is_none());
}
