//! ChSystemSMC Hooke contact with a point mass linked to the upper triangle.
use chrono_rs::{
    fea::Mesh,
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    truss::SmcSurface,
};

#[test]
fn linked_triangle_contact_and_constraint_impulses_match_chrono() {
    const DT: f64 = 1. / 128.;
    let material = SmcMaterial {
        kn: 1024.,
        kt: 512.,
        gn: 0.,
        gt: 0.,
        adhesion: 0.,
        adhesion_dmt: 0.,
    };
    let settings = Smc {
        model: SmcModel::Hooke,
        use_material_properties: false,
        ..Smc::default()
    };
    let surface = SmcSurface {
        coefficients: material,
        ..SmcSurface::default()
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
    let tip = mesh.node(0).unwrap().position;
    assert_eq!(mesh.add_node_with_mass(tip, false, 1.).unwrap(), 6);
    for id in [0, 1, 2, 6] {
        mesh.set_velocity(id, Vec3::new(0.5, 0., -0.125)).unwrap();
    }
    let mut rows = include_str!("fea-smc-linked.csv").lines();
    for step in 1..=32 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 61);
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
        assert_eq!(contacts.len() as f64, row[44], "step {step}");
        let before = [0, 1, 2, 3, 4, 5, 6].map(|id| *mesh.node(id).unwrap());
        let forces = mesh
            .step_smc_linked(DT, &contacts, settings, [surface; 2], &[[0, 6]], &[])
            .unwrap();
        assert_eq!(forces.links.len(), 1);
        assert!(forces.faces.is_empty());
        let reaction = forces.links[0];
        check(58, reaction, 1e-9);
        assert_eq!(mesh.time(), row[1]);
        assert_eq!(forces.contacts.len(), contacts.len());
        let force = match contacts.as_slice() {
            [] => {
                assert_eq!(row[45..58], [0.; 13]);
                Vec3::ZERO
            }
            [hit] => {
                assert_eq!((hit.first, hit.second), (upper, lower));
                check(45, -forces.contacts[0], 1e-9);
                assert!((hit.distance - row[48]).abs() < 1e-11);
                check(49, -hit.normal, 1e-11);
                check(52, hit.point_b, 1e-11);
                check(55, hit.point_a, 1e-11);
                -forces.contacts[0]
            }
            _ => panic!("unexpected triangle manifold at step {step}"),
        };
        if step == 1 {
            // Penetration 1/64 m, tangential slip 0.5 m/s over one time step.
            assert!((force - Vec3::new(-2., 0., 16.)).norm() < 1e-12);
        }
        let mut impulse = [Vec3::ZERO; 3];
        for (id, prior) in before.iter().enumerate() {
            let node = mesh.node(id).unwrap();
            check(2 + 6 * id, node.position, 1e-11);
            check(5 + 6 * id, node.velocity, 1e-10);
            impulse[id / 3] += (node.velocity - prior.velocity) * prior.mass;
        }
        let a = mesh.node(0).unwrap();
        let b = mesh.node(6).unwrap();
        assert!((a.position - b.position).norm() < 1e-12);
        assert!((a.velocity - b.velocity).norm() < 1e-12);

        // The upper triangle receives both contact and link forces. Its linked
        // point receives only the opposite reaction, even after separation.
        assert!((impulse[0] - (force + reaction) * DT).norm() < 1e-12);
        assert!((impulse[1] + force * DT).norm() < 1e-12);
        assert!((impulse[2] + reaction * DT).norm() < 1e-12);
    }
    assert!(rows.next().is_none());
}
