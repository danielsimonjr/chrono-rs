//! Semi-implicit ChElementTetraCorot_4 trajectory with a mid-run ChMesh::Relax.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn loaded_rotated_tetra_tracks_chrono_through_relaxation() {
    const DT: f64 = 1. / 512.;
    let mut mesh = Mesh::new(Vec3::ZERO);
    let ids = [0, 1, 2, 3];
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, false).unwrap();
    }
    let id = mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
    mesh.set_corotated(true);
    mesh.set_positions(&[(1, Vec3::new(0.8, 0.6, 0.)), (2, Vec3::new(-0.6, 0.8, 0.))])
        .unwrap();
    mesh.set_load(3, Vec3::new(1., 2., -0.5)).unwrap();

    let mut rows = include_str!("fea-tetra-step.csv").lines();
    for step in 1..=64 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 38);
        assert_eq!(row[0], step as f64);
        let check = |i: usize, actual: Vec3, tol: f64| {
            let expected = Vec3::new(row[i], row[i + 1], row[i + 2]);
            assert!(
                (actual - expected).norm() < tol,
                "step {step}, column {i}: {actual:?} vs {expected:?}"
            );
        };
        if step == 33 {
            mesh.relax().unwrap();
        }
        let before = ids.map(|i| *mesh.node(i).unwrap());
        let forces = mesh.tetra_corotated(id).unwrap().forces;
        mesh.step(DT).unwrap();
        assert_eq!(mesh.time(), row[1]);
        for i in ids {
            let node = mesh.node(i).unwrap();
            check(2 + 3 * i, forces[i], 1e-9);
            check(14 + 6 * i, node.position, 1e-11);
            check(17 + 6 * i, node.velocity, 1e-11);

            // Use the incoming response, then advance with the updated velocity.
            let impulse = (forces[i] + before[i].load) * DT;
            let momentum_change = (node.velocity - before[i].velocity) * (2. / 3.);
            assert!((momentum_change - impulse).norm() < 1e-13);
            assert!((node.position - before[i].position - node.velocity * DT).norm() < 1e-14);
        }
    }
    assert!(rows.next().is_none());
}
