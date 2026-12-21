//! ChMesh automatic gravity on point masses and volume elements.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn automatic_gravity_matches_chrono_for_a_bar_and_a_free_tetrahedron() {
    const DT: f64 = 1. / 128.;
    let gravity = Vec3::new(0., 0., -9.81);
    let mut rows = include_str!("fea-gravity.csv").lines();
    for enabled in [true, false] {
        let mut mesh = Mesh::new(gravity);
        mesh.set_corotated(true);
        mesh.set_automatic_gravity(enabled);
        mesh.add_node_with_mass(Vec3::ZERO, false, 1.).unwrap();
        mesh.add_node_with_mass(Vec3::X, false, 3.).unwrap();
        mesh.add_bar(0, 1, 0.25, 16., 400., 0.).unwrap();
        let ids = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
            .map(|p| mesh.add_node(Vec3::X * 3. + p, false).unwrap());
        mesh.add_tetra(ids, 16., 400., 0.25).unwrap();
        let acceleration = if enabled { gravity } else { Vec3::ZERO };
        for step in 1..=32 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 39);
            assert_eq!(row[0], if enabled { 1. } else { 0. });
            assert_eq!(row[1], step as f64);
            mesh.step_chrono_implicit(DT).unwrap();
            assert_eq!(mesh.time(), row[2]);
            let xyz = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
            for id in 0..6 {
                let node = mesh.node(id).unwrap();
                let start = 3 + 6 * id;
                assert!(
                    (node.position - xyz(start)).norm() < 1e-11,
                    "gravity {enabled}, step {step}, node {id} position"
                );
                assert!(
                    (node.velocity - xyz(start + 3)).norm() < 1e-10,
                    "gravity {enabled}, step {step}, node {id} velocity"
                );
            }

            // ChElementBar contributes inertia but is not a ChLoadableUVW.
            // Gravity acts only on the standalone masses at the two endpoints.
            let a = mesh.node(0).unwrap();
            let b = mesh.node(1).unwrap();
            assert_eq!((a.mass, b.mass), (3., 5.));
            let momentum = a.velocity * a.mass + b.velocity * b.mass;
            let free_speed = acceleration * mesh.time();
            assert!(
                (momentum - free_speed * 4.).norm() < 1e-10,
                "step {step}: {momentum:?} expected {:?}",
                free_speed * 4.
            );
            // All four tetrahedral nodes share the acceleration of the volume load.
            for id in ids {
                let node = mesh.node(id).unwrap();
                assert!((node.velocity - free_speed).norm() < 1e-10);
                let fall = free_speed * (0.5 * (mesh.time() + DT));
                assert!((node.position - node.reference - fall).norm() < 1e-11);
            }
        }
    }
    assert!(rows.next().is_none());
}
