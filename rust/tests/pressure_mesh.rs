//! Drucker–Prager histories in corotating solid networks.
use chrono_rs::{
    fea::Mesh,
    linear::LinearError,
    math::Vec3,
    nonlinear::{Network, Options},
    plasticity::{DruckerPrager, State, VonMises, YieldLaw},
    tetra::{Rayleigh, Tetra},
};

const LOWER: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
const CONE: YieldLaw = YieldLaw::DruckerPrager {
    intercept: 2.,
    alpha: 0.15,
    dilatancy: 0.05,
};

fn mesh() -> Mesh {
    let mut mesh = Mesh::default();
    for (i, p) in LOWER.into_iter().enumerate() {
        mesh.add_node(p, i != 3).unwrap();
    }
    // G=240 Pa, K=400 Pa, lumped mass at the free apex = 2 kg.
    mesh.add_tetra([0, 1, 2, 3], 48., 600., 0.25).unwrap();
    mesh
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} vs {expected}");
}

fn compare(model: &Network, id: usize, expected: State) {
    let accepted = model.solid_plastic_state(id).unwrap();
    let solid = model.solid_state(id).unwrap();
    for i in 0..6 {
        near(accepted.strain[i], expected.strain[i]);
        near(accepted.plastic[i], expected.plastic[i]);
        near(solid.strain[i], expected.elastic[i]);
        near(solid.stress[i], expected.stress[i]);
    }
    near(accepted.dissipated, expected.dissipated);
    near(accepted.yield_stress, expected.yield_stress);
}

#[test]
fn confinement_delays_yield_and_tensile_cutoff_limits_apex_force() {
    let mut model =
        Network::from_material_mesh(&mesh(), Options::default(), &[], &[Some(CONE)]).unwrap();
    let zero = [0.; 3];
    // For ±1% constrained axial strain sqrt(J2) = 4.8/sqrt(3), while
    // alpha I1 = ±1.8 Pa. Only the tensile state exceeds the 2 Pa intercept.
    model.initialize(&[0., 0., -0.01], &zero, &zero).unwrap();
    let confined = model.solid_plastic_state(0).unwrap();
    near(confined.dissipated, 0.);
    near(confined.equivalent_stress, 4.8);
    near(confined.stress[2], -7.2);
    model.initialize(&[0., 0., 0.01], &zero, &zero).unwrap();
    let tension = model.solid_plastic_state(0).unwrap();
    assert!(tension.dissipated > 0. && tension.equivalent_stress > 0.);
    near(tension.equivalent_stress, tension.yield_stress);

    // A fresh 3% tensile state projects to the hydrostatic vertex.
    model.initialize(&[0., 0., 0.03], &zero, &zero).unwrap();
    let apex = model.solid_plastic_state(0).unwrap();
    let cutoff = 2. / (3. * 0.15);
    near(apex.equivalent_stress, 0.);
    for &s in &apex.stress[..3] {
        near(s, cutoff);
    }
    near(model.solid_state(0).unwrap().forces[3].z, -cutoff / 6.);
    near(model.state().acceleration[2], -cutoff / 12.);
}

#[test]
fn mixed_materials_follow_independent_paths_through_newton_iterations() {
    // Two tetrahedra meet at the single free vertex, below a second clamp.
    let mut mesh = mesh();
    let mut upper = [Vec3::Z; 4];
    for i in 0..3 {
        upper[i + 1] = LOWER[i] + Vec3::Z * 2.;
        mesh.add_node(upper[i + 1], true).unwrap();
    }
    mesh.add_tetra([3, 4, 5, 6], 24., 300., 0.25).unwrap();
    let lower_element = Tetra::new(LOWER, 48., 600., 0.25).unwrap();
    let upper_element = Tetra::new(upper, 24., 300., 0.25).unwrap();
    let mut pressure = DruckerPrager::new(600., 0.25, 2., 0.15, 0.05).unwrap();
    let mut mises = VonMises::new(300., 0.25, 0.01).unwrap();
    let laws = [Some(CONE), Some(YieldLaw::VonMises(0.01))];
    let damping = [
        Rayleigh {
            alpha: 0.4,
            beta: 0.,
        },
        Rayleigh {
            alpha: 0.1,
            beta: 0.,
        },
    ];
    let options = Options {
        hht_alpha: -0.2,
        ..Options::default()
    };
    let mut model = Network::from_material_mesh(&mesh, options, &damping, &laws).unwrap();
    let xyz = |v: &[f64]| Vec3::new(v[0], v[1], v[2]);
    let mut old_force = Vec3::ZERO;
    let mut iterations = 0;
    for load in [
        [80., -20., 45.],
        [-90., 110., -85.],
        [-100., -40., 20.],
        [70., -60., 15.],
    ] {
        model.step(0.04, &load).unwrap();
        let s = model.state();
        iterations = iterations.max(s.iterations);
        let apex = Vec3::Z + xyz(&s.displacement);
        let mut lower = LOWER;
        lower[3] = apex;
        upper[0] = apex;
        // Advance each independent material point once per accepted endpoint.
        let a = lower_element.corotated(lower).unwrap().strain;
        let b = upper_element.corotated(upper).unwrap().strain;
        compare(&model, 0, pressure.update(a).unwrap());
        compare(&model, 1, mises.update(b).unwrap());
        assert!(pressure.yield_function(pressure.state()) < 1e-9);
        // Shared mass = 2+1 kg and mass-proportional drag = 0.4*2+0.1*1.
        let force = xyz(&load)
            + model.solid_state(0).unwrap().forces[3]
            + model.solid_state(1).unwrap().forces[0]
            - xyz(&s.velocity) * 0.9;
        near(
            (xyz(&s.acceleration) * 3. - (force * 0.8 + old_force * 0.2)).norm(),
            0.,
        );
        old_force = force;
    }
    assert!(iterations > 1);
    assert!(pressure.state().dissipated > 0.);
    assert!(mises.state().dissipated > 0.);
}

#[test]
fn rejected_steps_and_inverted_reset_keep_pressure_history_for_retry() {
    let options = Options {
        hht_alpha: -0.2,
        max_iterations: 1,
        ..Options::default()
    };
    let mut trial = Network::from_material_mesh(&mesh(), options, &[], &[Some(CONE)]).unwrap();
    let zero = [0.; 3];
    trial.initialize(&[0., 0., 0.01], &zero, &zero).unwrap();
    assert!(trial.solid_plastic_state(0).unwrap().dissipated > 0.);
    let mut control = trial.clone();
    let load = [90., -30., 10.];
    assert_eq!(trial.step(0.1, &load), Err(LinearError::NoConvergence));
    assert_eq!(trial.state(), control.state());
    // The apex on the base vertex is singular.
    assert!(trial.initialize(&[0., 0., -1.], &zero, &zero).is_err());
    assert_eq!(trial.solid_plastic_state(0), control.solid_plastic_state(0));
    for network in [&mut trial, &mut control] {
        network.step(1e-7, &load).unwrap();
    }
    assert_eq!(trial.state(), control.state());
    assert_eq!(trial.solid_plastic_state(0), control.solid_plastic_state(0));
    trial.initialize(&zero, &zero, &zero).unwrap();
    near(trial.solid_plastic_state(0).unwrap().dissipated, 0.);
}

#[test]
fn invalid_cone_and_mismatched_law_counts_are_rejected() {
    let mesh = mesh();
    let build = |laws: &[Option<YieldLaw>]| {
        Network::from_material_mesh(&mesh, Options::default(), &[], laws)
    };
    assert!(build(&[Some(CONE), None]).is_err());
    for (intercept, alpha, dilatancy) in [
        (0., 0., 0.),
        (-1., 0.1, 0.),
        (2., 0.1, 0.2),
        (2., 0.1, f64::NAN),
    ] {
        let law = YieldLaw::DruckerPrager {
            intercept,
            alpha,
            dilatancy,
        };
        assert!(build(&[Some(law)]).is_err());
    }
    let elastic = build(&[None]).unwrap();
    assert!(elastic.solid_plastic_state(0).is_err());
}
