//! Continuous translation of indexed meshes, independent of time stepping.
use chrono_rs::{
    geometry::{CollisionMesh, InvalidSweep, MeshImpact},
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
};

const O: Vec3 = Vec3::ZERO;
const X: Vec3 = Vec3::X;
const Y: Vec3 = Vec3::Y;
const Z: Vec3 = Vec3::Z;
const I: Frame = Frame::IDENTITY;

fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
    CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
}

#[test]
fn chrono_static_feature_search_on_nonplanar_patches() {
    let mut hits = 0;
    let mut peak = 0_f64;
    for line in include_str!("mesh-sweep.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 35);
        let point = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let patch = |i| {
            mesh(
                vec![point(i), point(i + 3), point(i + 6), point(i + 9)],
                vec![[0, 1, 2], [1, 3, 2]],
            )
        };
        let patches = [patch(0), patch(12)];
        for (a, b) in [(0, 1), (1, 0)] {
            let result = patches[a]
                .sweep_translation(
                    &patches[b],
                    [I; 2],
                    [point(24 + 3 * a), point(24 + 3 * b)],
                    [v[30 + a], v[30 + b]],
                )
                .unwrap();
            if v[32] < 0. {
                assert_eq!(result, None);
            } else {
                hits += 1;
                let result = result.unwrap();
                assert_eq!(result.faces, [v[33 + a] as usize, v[33 + b] as usize]);
                peak = peak.max((result.fraction - v[32]).abs());
            }
        }
    }
    assert_eq!(hits, 140);
    assert!(peak < 1e-11);
    eprintln!("Peak first-impact fraction error {peak:e}");
}

#[test]
fn shared_edge_tie_tunneling_and_initial_overlap() {
    let floor = mesh(vec![O, X, Y, X + Y], vec![[0, 1, 2], [1, 3, 2]]);
    let tip = mesh(vec![O, X + Z, Y + Z], vec![[0, 1, 2]]);
    let query = |z: f64, travel: f64| {
        let placed = Frame::new((X + Y) * 0.5 + Z * z, Quat::new(0., 0., 0., 1.));
        floor
            .sweep_translation(&tip, [I, placed], [O, Z * travel], [1. / 32.; 2])
            .unwrap()
    };
    assert_eq!(query(4096., 0.), None);
    assert_eq!(query(-4096., 0.), None);
    for (z, dz, fraction) in [
        (4096., -8192., 0.5 - 1. / 131072.),
        (1., -0.9375, 1.),
        (-0.125, 1., 0.),
    ] {
        assert_eq!(
            query(z, dz),
            Some(MeshImpact {
                fraction,
                faces: [0, 0]
            })
        );
    }
}

#[test]
fn sparse_rotated_edge_hits_and_invalid_inputs() {
    // 25 million potential pairs. All simultaneous edge-edge contacts
    // must pick the lowest IDs, even when the tree visits them last.
    let strip = |tri: [Vec3; 3]| {
        mesh(
            (0..5000)
                .rev()
                .flat_map(|i| tri.map(|p| p + 4. * f64::from(i) * X))
                .collect(),
            (0..5000).map(|i| [3 * i, 3 * i + 1, 3 * i + 2]).collect(),
        )
    };
    let a = strip([-X, X, Y - Z]);
    let b = strip([-Y + Z, Y + Z, X + 2. * Z]);
    let frame = Frame::new(Vec3::new(1e20, 1e20, 1e20), Quat::new(0.5, 0.5, 0.5, 0.5));
    let query = |f, r| a.sweep_translation(&b, [frame, f], [X, -X], r);
    assert_eq!(
        query(frame, [0., 0.25]),
        Ok(Some(MeshImpact {
            fraction: 0.375,
            faces: [0, 0]
        }))
    );
    assert_eq!(query(frame, [0., 0.]), Err(InvalidSweep));
    assert_eq!(query(frame, [-0.125, 0.25]), Err(InvalidSweep));
    let invalid = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..frame
    };
    assert_eq!(query(invalid, [0., 0.25]), Err(InvalidSweep));
}

#[test]
fn simultaneous_hits_use_query_order_and_slab_misses_skip_dense_pairs() {
    // Two disjoint tips arrive simultaneously, with opposite face order
    // on the target. Reversing the query changes the selected contact.
    let a = mesh(
        vec![O, X, Y, 4. * X, 5. * X, 4. * X + Y],
        vec![[0, 1, 2], [3, 4, 5]],
    );
    let b = mesh(
        vec![O, X + Z, Y + Z, 4. * X, 5. * X + Z, 4. * X + Y + Z],
        vec![[3, 4, 5], [0, 1, 2]],
    );
    let raised = Frame::new(Z, Quat::IDENTITY);
    let tie = Ok(Some(MeshImpact {
        fraction: 0.75,
        faces: [0, 1],
    }));
    assert_eq!(
        a.sweep_translation(&b, [I, raised], [O, -Z], [0.125; 2]),
        tie
    );
    assert_eq!(
        b.sweep_translation(&a, [raised, I], [-Z, O], [0.125; 2]),
        tie
    );

    // All 25 million spatially swept boxes overlap. X overlap ends
    // before Y overlap starts, so time bounds reject at the root.
    let dense = mesh(vec![O, X, Y], vec![[0, 1, 2]; 5000]);
    let offset = Frame::new(2. * X + 4. * Y, Quat::IDENTITY);
    assert_eq!(
        dense.sweep_translation(&dense, [I, offset], [O, -8. * X - 4. * Y], [0.125, 0.]),
        Ok(None)
    );
}
