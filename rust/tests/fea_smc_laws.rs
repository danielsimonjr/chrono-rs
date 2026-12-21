//! ChSystemSMC force models applied to two deformable swept triangles.
use chrono_rs::{
    fea::Mesh,
    math::Vec3,
    physics::{HertzMaterial, Smc, SmcAdhesion, SmcMaterial, SmcModel},
    truss::SmcSurface,
};

fn surfaces() -> [SmcSurface; 2] {
    // Upper then lower, matching the collision callback registration order.
    [(1., 0.25, 0.5), (2., 0.375, 0.75)].map(|(scale, poisson, restitution)| SmcSurface {
        restitution,
        elasticity: HertzMaterial {
            young: 8192. * scale,
            poisson,
        },
        coefficients: SmcMaterial {
            kn: 4096. * scale,
            kt: 1024. * scale,
            gn: 8. * scale,
            gt: 2. * scale,
            adhesion: 0.,
            adhesion_dmt: 0.25 * scale,
        },
    })
}

#[test]
fn six_triangle_contact_laws_match_chrono() {
    let mut rows = include_str!("fea-smc-laws.csv").lines();
    let laws = [
        (SmcModel::Hertz, false),
        (SmcModel::Hertz, true),
        (SmcModel::Hooke, true),
        (SmcModel::PlainCoulomb, false),
        (SmcModel::PlainCoulomb, true),
        (SmcModel::Flores, false),
    ];
    for (case, (model, use_material_properties)) in laws.into_iter().enumerate() {
        let settings = Smc {
            model,
            use_material_properties,
            adhesion: SmcAdhesion::Dmt,
            ..Smc::default()
        };
        replay(case, settings, &mut rows);
    }
    assert!(rows.next().is_none());
}

fn replay(case: usize, settings: Smc, rows: &mut std::str::Lines<'_>) {
    const DT: f64 = 1. / 128.;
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
    for step in 1..=32 {
        let row: Vec<f64> = rows
            .next()
            .unwrap()
            .split(',')
            .map(|v| v.parse().unwrap())
            .collect();
        assert_eq!(row.len(), 53);
        assert_eq!(row[0], case as f64);
        let row = &row[1..];
        assert_eq!(row[0], step as f64);
        let check = |i: usize, value: Vec3, tol: f64| {
            let expected = Vec3::new(row[i], row[i + 1], row[i + 2]);
            assert!(
                (value - expected).norm() < tol,
                "case {case}, step {step}, column {i}: {value:?} vs {expected:?}"
            );
        };
        let contacts = mesh
            .bullet_surface_contacts(&[upper], &[lower], [1. / 16.; 2], 0.375)
            .unwrap();
        assert_eq!(contacts.len() as f64, row[38], "case {case}, step {step}");
        let before = [0, 1, 2, 3, 4, 5].map(|id| *mesh.node(id).unwrap());
        let forces = mesh
            .step_smc_pair(DT, &contacts, settings, surfaces())
            .unwrap();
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
}
