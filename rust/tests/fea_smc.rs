//! ChSystemSMC Hooke contact between two swept XYZ triangles.
use chrono_rs::{fea::Mesh, math::Vec3, physics::SmcMaterial};

#[test]
fn swept_triangle_forces_and_impulses_match_chrono() {
    const DT: f64 = 1. / 128.;
    let material = SmcMaterial {
        kn: 1024.,
        kt: 512.,
        gn: 0.,
        gt: 0.,
        adhesion: 0.,
        adhesion_dmt: 0.,
    };
    let mut mesh = Mesh::new(Vec3::ZERO);
    let upper = [0, 1, 2];
    let lower = [3, 4, 5];
    for position in [
        Vec3::new(0., 0., 7. / 64.),
        Vec3::new(0.25, 0., 0.25),
        Vec3::new(0., 0.25, 0.25),
        Vec3::new(-1., -1., 0.),
        Vec3::new(2., -1., 0.),
        Vec3::new(-1., 2., 0.),
    ] {
        mesh.add_node_with_mass(position, false, 2.).unwrap();
    }
    for id in upper {
        mesh.set_velocity(id, Vec3::new(0.5, 0., -0.125)).unwrap();
    }
    let mut rows = include_str!("fea-smc.csv").lines();
    for step in 1..=64 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 52);
        assert_eq!(row[0], step as f64);
        let check = |i: usize, value: Vec3, tol: f64| {
            let expected = Vec3::new(row[i], row[i + 1], row[i + 2]);
            assert!(
                (value - expected).norm() < tol,
                "step {step}, column {i}: {value:?} vs {expected:?}"
            );
        };
        let contacts = mesh
            .bullet_surface_contacts(&[upper], &[lower], [1. / 16.; 2], 0.5)
            .unwrap();
        assert_eq!(contacts.len() as f64, row[38], "step {step}");
        let before = [0, 1, 2, 3, 4, 5].map(|id| *mesh.node(id).unwrap());
        let forces = mesh.step_smc_contacts(DT, &contacts, material).unwrap();
        assert_eq!(mesh.time(), row[1]);
        assert_eq!(forces.len(), contacts.len());
        let force = match contacts.as_slice() {
            [] => {
                assert_eq!(row[39..], [0.; 13]);
                Vec3::ZERO
            }
            [hit] => {
                assert_eq!((hit.first, hit.second), (upper, lower));
                check(39, -forces[0], 1e-9);
                assert!((hit.distance - row[42]).abs() < 1e-11);
                check(43, -hit.normal, 1e-11);
                check(46, hit.point_b, 1e-11);
                check(49, hit.point_a, 1e-11);
                -forces[0]
            }
            _ => panic!("unexpected triangle manifold at step {step}"),
        };
        if step == 1 {
            // Penetration 1/64 m, tangential slip 0.5 m/s over one time step.
            assert!((force - Vec3::new(-2., 0., 16.)).norm() < 1e-12);
        }
        let mut impulse = [Vec3::ZERO; 2];
        for (id, prior) in before.iter().enumerate() {
            let node = mesh.node(id).unwrap();
            check(2 + 6 * id, node.position, 1e-11);
            check(5 + 6 * id, node.velocity, 1e-10);
            impulse[id / 3] += (node.velocity - prior.velocity) * 2.;
        }
        assert!((impulse[0] - force * DT).norm() < 1e-12);
        assert!((impulse[1] + force * DT).norm() < 1e-12);
    }
    assert!(rows.next().is_none());
}
