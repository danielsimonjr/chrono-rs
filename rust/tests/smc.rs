//! Load checks for the sequential smooth contact laws in ChContactSMC.cpp.
use chrono_rs::{
    math::Vec3,
    physics::{Body, Smc, SmcAdhesion, SmcModel, System},
};

fn sphere_pair(settings: Smc) -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_smc(Some(settings)));
    for i in 0..2 {
        let mut sphere =
            Body::new(if i == 0 { 2. } else { 6. }, Vec3::Z * (0.9375 * i as f64)).unwrap();
        sphere.radius = 0.5;
        sphere.fixed = i == 0;
        sphere.smc_material.kn = if i == 0 { 800. } else { 1200. };
        sphere.smc_material.gn = 16.;
        sphere.smc_material.kt = 500.;
        sphere.smc_material.gt = 4.;
        sphere.smc_material.adhesion = 2.;
        sphere.smc_material.adhesion_dmt = if i == 0 { 2. } else { 4. };
        sphere.material.friction = Some(1.);
        if i == 1 {
            sphere.velocity = Vec3::new(0.125, 0., -0.25);
        }
        world.add_body(sphere);
    }
    world
}

#[test]
fn coefficient_laws_use_distinct_radius_mass_and_adhesion_factors() {
    // Effective mass 1.5 kg, radius 0.25 m and overlap 1/16 m.
    for model in [SmcModel::Hooke, SmcModel::Hertz, SmcModel::PlainCoulomb] {
        for adhesion in [SmcAdhesion::Constant, SmcAdhesion::Dmt] {
            let mut world = sphere_pair(Smc {
                model,
                adhesion,
                use_material_properties: false,
                ..Smc::default()
            });
            let offset = if adhesion == SmcAdhesion::Constant {
                2.
            } else {
                1.
            };
            let (normal, tangent) = match model {
                SmcModel::Hooke => (68.5, 0.125 * (5. + 6.)),
                SmcModel::Hertz => (68.5 / 16., 0.125 * (5. + 6.) / 16.),
                SmcModel::PlainCoulomb => (16.625, 16.625 * 0.625_f64.tanh()),
            };
            world.step(0.01).unwrap();
            let force = Vec3::new(-tangent, 0., normal - offset);
            assert!((world.contact_load(1).unwrap().force - force).norm() < 1e-10);
            assert!((world.contact_load(0).unwrap().force + force).norm() < 1e-10);
        }
    }
}

#[test]
fn changing_contact_radius_changes_load_but_preserves_geometry() {
    let mut world = sphere_pair(Smc {
        model: SmcModel::Hertz,
        use_material_properties: false,
        effective_radius: Some(0.5),
        ..Smc::default()
    });
    assert_eq!(world.contacts().unwrap()[0].contact.effective_radius, 0.25);
    world.step(0.01).unwrap();
    assert!((world.contact_load(1).unwrap().force.z - (68.5 / 8. - 2.)).abs() < 1e-12);
}
