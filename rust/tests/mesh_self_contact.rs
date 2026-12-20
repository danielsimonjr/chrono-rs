//! Self-contact uses local swept triangle witnesses, independent of dynamics.
use chrono_rs::{
    geometry::CollisionMesh,
    math::{Frame, Vec3},
    surface::TriangleMesh,
};

const D: f64 = 1. / 32.;

fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
}

fn floor() -> [Vec3; 3] {
    [
        Vec3::new(-2., -2., 0.),
        Vec3::new(2., -2., 0.),
        Vec3::Y * 2.,
    ]
}

fn probe() -> [Vec3; 3] {
    [
        Vec3::ZERO,
        (Vec3::X + Vec3::Z) * 0.5,
        (Vec3::Y + Vec3::Z) * 0.5,
    ]
    .map(|p| p + Vec3::Z * D)
}

#[test]
fn disconnected_faces_match_two_mesh_witnesses() {
    for (a, b) in [
        (floor(), probe()),
        (probe(), floor()),
        (
            [-Vec3::X, Vec3::X, Vec3::Y - Vec3::Z],
            [-Vec3::Y, Vec3::Y, Vec3::X + Vec3::Z].map(|p| p + Vec3::Z * D),
        ),
    ] {
        let separate = |v: [Vec3; 3]| mesh(v.to_vec(), vec![[0, 1, 2]]);
        let expected = separate(a)
            .mesh_contacts(Frame::IDENTITY, &separate(b), Frame::IDENTITY, D, D)
            .unwrap();
        assert_eq!(expected.len(), 1);
        let both = mesh([a, b].concat(), vec![[0, 1, 2], [3, 4, 5]]);
        let hits = both.self_contacts(D).unwrap();
        assert_eq!(hits, [([0, 1], expected[0])]);
        assert_eq!(hits[0].1.depth, -D);
        for r in [0., D / 2.] {
            assert!(both.self_contacts(r).unwrap().is_empty());
        }
        for r in [-D, f64::NAN, f64::INFINITY, f64::MAX] {
            assert!(both.self_contacts(r).is_none());
        }
    }
}

#[test]
fn shared_vertices_suppress_even_a_penetrating_tip_after_welding() {
    let mut vertices = floor().to_vec();
    vertices.extend(probe());
    vertices.push(vertices[0]);
    for face in [[3, 4, 0], [3, 4, 6], [3, 1, 0]] {
        let lower = mesh(floor().to_vec(), vec![[0, 1, 2]]);
        let upper = mesh(face.map(|i| vertices[i]).to_vec(), vec![[0, 1, 2]]);
        let hits = lower
            .mesh_contacts(Frame::IDENTITY, &upper, Frame::IDENTITY, D, D)
            .unwrap();
        assert!(hits
            .iter()
            .any(|c| c.point_a == Vec3::Z * D && c.depth == -D));
        assert!(mesh(vertices.clone(), vec![[0, 1, 2], face])
            .self_contacts(D)
            .unwrap()
            .is_empty());
    }
}

#[test]
fn tip_has_one_owner_but_each_seam_face_has_its_own_manifold() {
    let mut vertices = vec![-Vec3::X, Vec3::X, Vec3::Y, -Vec3::Y];
    vertices.extend(probe());
    vertices.extend([Vec3::Z - Vec3::X, Vec3::Z - Vec3::Y]);
    let shape = mesh(vertices, vec![[0, 1, 2], [1, 0, 3], [4, 5, 6], [4, 7, 8]]);
    let hits = shape.self_contacts(D).unwrap();
    assert_eq!(hits.len(), 2);
    assert_eq!(hits[0].0, [0, 2]);
    assert_eq!(hits[1].0, [1, 2]);
    assert_eq!(hits[0].1, hits[1].1);
}

#[test]
fn sparse_tree_preserves_input_face_ids_across_reversed_spatial_order() {
    // Almost 18 million unordered pairs exceed the brute force work budget.
    const N: usize = 3000;
    let mut vertices = Vec::with_capacity(6 * N);
    let mut faces = Vec::with_capacity(2 * N);
    let offset = |i: usize| Vec3::X * (8 * i) as f64;
    for i in 0..2 * N {
        let (points, tile) = if i < N {
            (floor(), N - 1 - i)
        } else {
            (probe(), i - N)
        };
        vertices.extend(points.map(|p| p + offset(tile)));
        faces.push([3 * i, 3 * i + 1, 3 * i + 2]);
    }
    let hits = mesh(vertices, faces).self_contacts(D).unwrap();
    assert_eq!(hits.len(), N);
    for (i, (ids, c)) in hits.into_iter().enumerate() {
        assert_eq!(ids, [i, 2 * N - 1 - i]);
        assert_eq!(c.normal, Vec3::Z);
        assert_eq!(c.point_a, offset(N - 1 - i) + Vec3::Z * D);
        assert_eq!(c.point_b, offset(N - 1 - i));
    }
}

#[test]
fn dense_search_fails_without_partial_results() {
    // Every bounding box overlaps. The search alone exceeds 2^24 work units.
    let dense = mesh(floor().to_vec(), vec![[0, 1, 2]; 4097]);
    assert!(dense.self_contacts(D).is_none());
    assert!(dense.self_contacts(0.).unwrap().is_empty());
}
