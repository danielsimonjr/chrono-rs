//! Replay ChElementTetraCorot_4 before and after ChMesh::Relax.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn corotated_tetra_response_after_relaxation_matches_chrono() {
    let mut rows = include_str!("fea-tetra-relax.csv").lines();
    // Cases 5 and 6 are inverted; ChElementTetraCorot_4 negates the reflection.
    for case in 0..7 {
        let mut mesh = Mesh::new(Vec3::ZERO);
        for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            mesh.add_node(p, false).unwrap();
        }
        let ids = [0, 1, 2, 3];
        let id = mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
        for phase in 0..3 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 50);
            assert_eq!(row[..2], [case as f64, phase as f64]);
            let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            let positions = ids.map(|i| (i, xyz(14 + 3 * i)));
            if phase == 1 {
                // Relax in place. Do not rebuild the setup gradients or mass matrix.
                for (i, p) in positions {
                    assert_eq!(mesh.node(i).unwrap().position, p);
                }
                mesh.relax().unwrap();
            } else {
                mesh.set_positions(&positions).unwrap();
            }
            for (i, p) in positions {
                let node = mesh.node(i).unwrap();
                assert_eq!(node.reference, xyz(2 + 3 * i));
                assert_eq!(node.position, p);
                assert!((node.mass - 2. / 3.).abs() < 1e-15);
            }
            let state = mesh.tetra_corotated(id).unwrap();
            let response = state
                .strain
                .into_iter()
                .chain(state.stress)
                .chain(state.forces.into_iter().flat_map(|v| [v.x, v.y, v.z]));
            for (offset, actual) in response.enumerate() {
                let column = 26 + offset;
                let expected = row[column];
                // The largest error is 2.3e-13 for values up to 1720; a
                // polar decomposition to 1e-15 instead of Chrono's 1e-6
                // departs by 1.7e-11.
                assert!(
                    (actual - expected).abs() < 1e-11,
                    "case {case}, phase {phase}, column {column}: {actual} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}
