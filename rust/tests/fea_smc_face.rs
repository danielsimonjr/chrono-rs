//! ChSystemSMC Hooke contact with a point mass offset from a moving triangular face.
use chrono_rs::{
    fea::Mesh,
    math::Vec3,
    physics::{Smc, SmcMaterial, SmcModel},
    truss::{FaceLink, SmcSurface},
};

#[test]
fn offset_face_attachment_and_contact_impulses_match_chrono() {
    const DT: f64 = 1. / 128.;
    const OFFSET: f64 = 1. / 16.;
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
    let normal = Vec3::new(-9., -9., 16.).normalized();
    let point = Vec3::new(1. / 16., 1. / 16., 23. / 128.) + normal * OFFSET;
    let node = mesh.add_node_with_mass(point, false, 1.).unwrap();
    let faces = [FaceLink {
        node,
        face: upper,
        area: [0.25, 0.25],
        offset: OFFSET,
    }];
    for id in [0, 1, 2, 6] {
        mesh.set_velocity(id, Vec3::new(0.5, 0., -0.125)).unwrap();
    }
    let mut rows = include_str!("fea-smc-face.csv").lines();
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
            .step_smc_linked(DT, &contacts, settings, [surface; 2], &[], &faces)
            .unwrap();
        assert_eq!(forces.faces.len(), 1);
        assert!(forces.links.is_empty());
        let reaction = forces.faces[0];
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
        // The face receives the opposite of the point reaction. The lower
        // triangle sees only the equal and opposite contact force.
        assert!((impulse[0] - (force - reaction) * DT).norm() < 1e-12);
        assert!((impulse[1] + force * DT).norm() < 1e-12);
        assert!((impulse[2] - reaction * DT).norm() < 1e-12);

        // Linearize the normal about the incoming triangle, including motion
        // of all three corners. This also checks the offset after separation.
        let e = before[1].position - before[0].position;
        let f = before[2].position - before[0].position;
        let cross = e.cross(f);
        let normal = cross.normalized();
        let [a, b, c] = upper.map(|id| mesh.node(id).unwrap());
        let rate = (b.velocity - a.velocity).cross(f) + e.cross(c.velocity - a.velocity);
        let normal_rate = (rate - normal * normal.dot(rate)) / cross.norm();
        let anchor = a.position * 0.5 + (b.position + c.position) * 0.25;
        let predicted = anchor + (normal + normal_rate * DT) * OFFSET;
        assert!(
            (mesh.node(node).unwrap().position - predicted).norm() < 1e-12,
            "step {step}"
        );
    }
    assert!(rows.next().is_none());
}
