use super::*;
use crate::field::stress::{Elastic, StressMaterial};

fn cube_nodes() -> [[f64; 3]; 8] {
    [
        [0., 0., 0.],
        [1., 0., 0.],
        [1., 1., 0.],
        [0., 1., 0.],
        [0., 0., 1.],
        [1., 0., 1.],
        [1., 1., 1.],
        [0., 1., 1.],
    ]
}

#[test]
fn uniform_temperature_has_no_heat_flow() {
    let mut m = ThermalModel::new(ThermalMaterial::linear(5., 900., 2000.).unwrap());
    for c in cube_nodes() {
        m.add_node(Vec3::new(c[0], c[1], c[2]), 300.).unwrap();
    }
    m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    assert!(m.residual().unwrap().iter().all(|q| q.abs() < 1e-12));
    let r = m
        .step_euler_implicit(0.1, ImplicitSettings::default())
        .unwrap();
    assert!(r.converged);
    assert!(m.temperatures().iter().all(|&t| (t - 300.).abs() < 1e-12));
    assert!((m.time() - 0.1).abs() < 1e-15);
}

#[test]
fn heat_input_raises_the_stored_energy_by_the_work() {
    // One step of implicit Euler: ρ c V ΔT̄ = q dt for a uniform rise of a
    // single element with a load spread over all nodes.
    let mut m = ThermalModel::new(ThermalMaterial::linear(5., 900., 2000.).unwrap());
    for c in cube_nodes() {
        let n = m.add_node(Vec3::new(c[0], c[1], c[2]), 300.).unwrap();
        m.set_load(n, 100.).unwrap();
    }
    m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    m.step_euler_implicit(2., ImplicitSettings::default())
        .unwrap();
    let rise = 800. * 2. / (2000. * 900.);
    for &t in m.temperatures() {
        assert!((t - 300. - rise).abs() < 1e-12, "{t}");
    }
}

#[test]
fn rest_temperature_matches_the_deformation_model() {
    let material = StressMaterial::NeoHookean(Elastic::new(1e6, 0.3, 800.).unwrap());
    let mut thermal = ThermoelasticMaterial::new(material.clone(), ThermalMaterial::default());
    thermal.set_expansion(1e-4).unwrap();
    thermal.set_rest_temperature(290.).unwrap();
    let mut a = ThermoDeformationModel::new(&thermal).unwrap();
    let mut b = DeformationModel::new(material).unwrap();
    for c in cube_nodes() {
        let p = Vec3::new(c[0] * 1.1, c[1], c[2] * 0.9);
        a.add_node(p, 290.).unwrap();
        b.add_node(p).unwrap();
    }
    a.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    b.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    for m in [0, 1, 2, 3] {
        a.set_fixed(m, true).unwrap();
        b.set_fixed(m, true).unwrap();
    }
    a.set_load(6, Vec3::new(0., 0., -100.)).unwrap();
    b.set_load(6, Vec3::new(0., 0., -100.)).unwrap();
    // At the rest temperature the stretch is one: the same step.
    a.step_euler_implicit(1e-2, ImplicitSettings::default())
        .unwrap();
    b.step_euler_implicit(1e-2, ImplicitSettings::default())
        .unwrap();
    assert_eq!(a.mechanics().positions(), b.positions());
    // A uniform rise of ΔT with free expansion is stress free at x = αₜ X.
    let mut free = ThermoDeformationModel::new(&thermal).unwrap();
    for c in cube_nodes() {
        free.add_node(Vec3::new(c[0], c[1], c[2]), 290.).unwrap();
    }
    free.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    for n in 0..8 {
        free.set_temperature(n, 340.).unwrap();
    }
    let stretch = 1. + 1e-4 * 50.;
    let mut probe = free.clone();
    for (n, c) in cube_nodes().iter().enumerate() {
        probe
            .mechanics
            .set_state(n, Vec3::new(c[0], c[1], c[2]) * stretch, Vec3::ZERO)
            .unwrap();
    }
    assert!(probe.residual().unwrap().iter().all(|f| f.norm() < 1e-8));
    assert!(free.residual().unwrap().iter().any(|f| f.norm() > 1.));
}

#[test]
fn gravity_uses_the_density_of_the_wrapper() {
    // Stress density 800 (mass), thermal density 2000 (capacity), wrapper
    // density 1000 (gravity), as ChMaterial3DThermalStress keeps them when
    // SetDensity is not called.
    let stress = StressMaterial::NeoHookean(Elastic::new(1e6, 0.3, 800.).unwrap());
    let thermal =
        ThermoelasticMaterial::new(stress, ThermalMaterial::linear(5., 900., 2000.).unwrap());
    let mut m = ThermoDeformationModel::new(&thermal).unwrap();
    for c in cube_nodes() {
        m.add_node(Vec3::new(c[0], c[1], c[2]), 0.).unwrap();
    }
    m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    m.set_automatic_gravity(Some((Vec3::new(0., -9.81, 0.), 2)))
        .unwrap();
    let total = m.residual().unwrap().iter().fold(Vec3::ZERO, |a, &b| a + b);
    assert!((total.y + 9.81 * 1000.).abs() < 1e-9, "{total:?}");
    // A fixed temperature node takes no heat residual.
    m.set_heat_load(0, 5.).unwrap();
    m.set_temperature_fixed(0, true).unwrap();
    assert_eq!(m.heat().residual().unwrap()[0], 0.);
    m.set_temperature_fixed(0, false).unwrap();
    assert_eq!(m.heat().residual().unwrap()[0], 5.);
}

#[test]
fn end_of_step_commits_the_plastic_strain() {
    // The mechanical part keeps the point data of a plastic stress
    // material; each step ends with its commit, at the expanded F_m.
    let plastic = StressMaterial::Plastic(
        crate::field::stress::VonMisesPlastic::new(Elastic::new(1e7, 0.3, 800.).unwrap(), 1e-3)
            .unwrap(),
    );
    let mut thermal = ThermoelasticMaterial::new(plastic, ThermalMaterial::default());
    thermal.set_expansion(1e-4).unwrap();
    thermal.set_rest_temperature(290.).unwrap();
    let mut m = ThermoDeformationModel::new(&thermal).unwrap();
    for c in cube_nodes() {
        m.add_node(Vec3::new(c[0], c[1], c[2]), 290.).unwrap();
    }
    m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    for n in [0, 3, 4, 7] {
        m.set_fixed(n, true).unwrap();
    }
    m.set_load(6, Vec3::new(0., 2e3, 0.)).unwrap();
    assert!(m
        .mechanics()
        .point_data(0)
        .unwrap()
        .iter()
        .all(|&p| p == 0.));
    let settings = ImplicitSettings {
        max_iterations: 50,
        state_tolerance: 1e-6,
        ..ImplicitSettings::default()
    };
    for _ in 0..5 {
        m.step_euler_implicit(1e-2, settings).unwrap();
    }
    let committed = m.mechanics().point_data(0).unwrap().to_vec();
    assert!(committed.iter().any(|p| p.abs() > 1e-5), "{committed:?}");
    // A residual alone records nothing.
    m.residual().unwrap();
    assert_eq!(m.mechanics().point_data(0).unwrap(), &committed[..]);
}

#[test]
fn element_loads_are_bounded() {
    let mut m = ThermalModel::new(ThermalMaterial::default());
    for c in cube_nodes() {
        m.add_node(Vec3::new(c[0], c[1], c[2]), 300.).unwrap();
    }
    m.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    let load = ElementLoad::Face {
        element: 0,
        face: 0,
        load: HeatLoad::Flux(1.),
        order: 1,
        compiled_quirks: false,
    };
    for _ in 0..MAX_ELEMENT_LOADS {
        m.add_element_load(load).unwrap();
    }
    assert_eq!(m.add_element_load(load), Err(Error::InvalidInput));
    assert_eq!(m.element_loads().len(), MAX_ELEMENT_LOADS);
}

#[test]
fn both_parts_share_the_time() {
    let material = StressMaterial::NeoHookean(Elastic::new(1e6, 0.3, 800.).unwrap());
    let thermal = ThermoelasticMaterial::new(material, ThermalMaterial::default());
    let mut t = ThermoDeformationModel::new(&thermal).unwrap();
    for c in cube_nodes() {
        let n = t.add_node(Vec3::new(c[0], c[1], c[2]), 300.).unwrap();
        if c[0] == 0. {
            t.set_fixed(n, true).unwrap();
        }
    }
    t.add_hexahedron([0, 1, 2, 3, 4, 5, 6, 7]).unwrap();
    t.step_euler_implicit(0.25, ImplicitSettings::default())
        .unwrap();
    assert_eq!(t.time(), 0.25);
    assert_eq!(t.mechanics().time(), 0.25);
    assert_eq!(t.heat().time(), 0.25);
}
