//! Accepted and trial plastic histories for corotated tetrahedral networks.
use chrono_rs::{
    fea::Mesh,
    linear::LinearError,
    math::Vec3,
    nonlinear::{Network, Options},
    plasticity::VonMises,
    tetra::{Rayleigh, Tetra},
};

const POINTS: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
const LIMIT: f64 = 0.01;

fn mesh() -> Mesh {
    let mut mesh = Mesh::default();
    for (i, p) in POINTS.into_iter().enumerate() {
        mesh.add_node(p, i != 3).unwrap();
    }
    // Free apex mass = 2 kg. λ = μ = 240 Pa.
    mesh.add_tetra([0, 1, 2, 3], 48., 600., 0.25).unwrap();
    mesh
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-9, "{actual} vs {expected}");
}

fn compare(a: [f64; 6], b: [f64; 6]) {
    for (x, y) in a.into_iter().zip(b) {
        near(x, y);
    }
}

#[test]
fn yielding_limits_deviatoric_stress_and_reset_discards_permanent_set() {
    let mut model =
        Network::from_plastic_mesh(&mesh(), Options::default(), &[], &[Some(LIMIT)]).unwrap();
    let virgin = *model.solid_plastic_state(0).unwrap();
    let zero = [0.; 3];
    model.initialize(&[0., 0., 0.04], &zero, &zero).unwrap();
    let point = *model.solid_plastic_state(0).unwrap();
    // Total strain (0,0,0.04) has equivalent strain 0.04. Return one
    // quarter of its deviator and retain the entire volumetric part.
    compare(point.elastic, [0.01, 0.01, 0.02, 0., 0., 0.]);
    compare(point.plastic, [-0.01, -0.01, 0.02, 0., 0., 0.]);
    compare(point.stress, [14.4, 14.4, 19.2, 0., 0., 0.]);
    near(point.equivalent_stress, 4.8);
    near(point.dissipated, 0.096);
    let solid = model.solid_state(0).unwrap();
    compare(solid.strain, point.elastic);
    compare(solid.stress, point.stress);
    near(solid.forces[3].z, -3.2);
    near(model.state().acceleration[2], -1.6);
    model.step(0.01, &zero).unwrap();
    near(
        model.solid_plastic_state(0).unwrap().dissipated,
        point.dissipated,
    );
    model.initialize(&zero, &zero, &zero).unwrap();
    assert_eq!(*model.solid_plastic_state(0).unwrap(), virgin);
    assert_eq!(model.state().time, 0.);
}

#[test]
fn nonproportional_path_commits_only_one_return_per_accepted_step() {
    let options = Options {
        hht_alpha: -0.2,
        ..Options::default()
    };
    let mut model = Network::from_plastic_mesh(&mesh(), options, &[], &[Some(LIMIT)]).unwrap();
    let element = Tetra::new(POINTS, 48., 600., 0.25).unwrap();
    let mut material = VonMises::new(600., 0.25, LIMIT).unwrap();
    let mut max_iterations = 0;
    let mut old_force = Vec3::ZERO;
    for load in [
        [60., 10., 75.],
        [-100., 40., -90.],
        [-50., -90., -50.],
        [85., 50., 70.],
    ] {
        model.step(0.05, &load).unwrap();
        let s = model.state();
        max_iterations = max_iterations.max(s.iterations);
        let xyz = |v: &[f64]| Vec3::new(v[0], v[1], v[2]);
        let mut positions = POINTS;
        positions[3] += xyz(&s.displacement);
        // Recover total corotated strain from the geometry independently
        // of the network's material state, then update exactly once.
        let total = element.corotated(positions).unwrap().strain;
        let expected = material.update(total).unwrap();
        let actual = model.solid_plastic_state(0).unwrap();
        compare(actual.strain, total);
        compare(actual.elastic, expected.elastic);
        compare(actual.plastic, expected.plastic);
        compare(actual.stress, expected.stress);
        near(actual.dissipated, expected.dissipated);
        near(actual.elastic_energy, expected.elastic_energy);
        let solid = model.solid_state(0).unwrap();
        compare(solid.strain, expected.elastic);
        compare(solid.stress, expected.stress);
        let force = xyz(&load) + solid.forces[3];
        near(
            (xyz(&s.acceleration) * 2. - (force * 0.8 + old_force * 0.2)).norm(),
            0.,
        );
        old_force = force;
    }
    assert!(max_iterations > 1);
    assert!(material.state().dissipated > 0.);
}

#[test]
fn mixed_elastic_and_plastic_solids_share_an_apex_without_sharing_history() {
    let mut mesh = mesh();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(p + Vec3::Z * 2., true).unwrap();
    }
    mesh.add_tetra([3, 4, 5, 6], 24., 300., 0.25).unwrap();
    let damping = [
        Rayleigh {
            alpha: 0.2,
            beta: 0.,
        },
        Rayleigh {
            alpha: 0.3,
            beta: 0.,
        },
    ];
    let mut model =
        Network::from_plastic_mesh(&mesh, Options::default(), &damping, &[Some(LIMIT), None])
            .unwrap();
    model
        .initialize(&[0., 0., 0.04], &[0., 0., 0.5], &[0., 0., 2.])
        .unwrap();
    assert!(model.solid_plastic_state(0).unwrap().dissipated > 0.);
    assert!(model.solid_plastic_state(1).is_err());
    // The upper solid is compressed and remains elastic, with k = 60 N/m.
    near(model.solid_state(1).unwrap().strain[2], -0.04);
    near(model.solid_state(1).unwrap().forces[0].z, -2.4);
    near(model.solid_state(0).unwrap().forces[3].z, -3.2);
    // Two kg from the lower element and one kg from the upper.
    near(
        3. * model.state().acceleration[2],
        2. - 3.2 - 2.4 - 0.5 * (0.2 * 2. + 0.3),
    );
}

#[test]
fn failed_newton_correction_and_inverted_reset_preserve_history() {
    let options = Options {
        max_iterations: 1,
        hht_alpha: -0.2,
        ..Options::default()
    };
    let mut model = Network::from_plastic_mesh(&mesh(), options, &[], &[Some(LIMIT)]).unwrap();
    model
        .initialize(&[0., 0., 0.04], &[0.; 3], &[0.; 3])
        .unwrap();
    let mut control = model.clone();
    let load = [80., 60., 45.];
    assert_eq!(model.step(0.1, &load), Err(LinearError::NoConvergence));
    assert_eq!(model.state(), control.state());
    assert_eq!(model.solid_plastic_state(0), control.solid_plastic_state(0));
    // The apex on the base vertex is singular. A mirrored apex would be
    // accepted, as ChElementTetraCorot_4 negates the reflection.
    assert!(model
        .initialize(&[0., 0., -1.], &[0.; 3], &[0.; 3])
        .is_err());
    assert_eq!(model.state(), control.state());
    assert_eq!(model.solid_plastic_state(0), control.solid_plastic_state(0));
    for network in [&mut model, &mut control] {
        network.step(1e-7, &load).unwrap();
    }
    assert_eq!(model.state(), control.state());
    assert_eq!(model.solid_plastic_state(0), control.solid_plastic_state(0));
}

#[test]
fn invalid_yield_limits_and_mismatched_element_data_are_rejected() {
    let mesh = mesh();
    let build = |damping: &[Rayleigh], limits: &[Option<f64>]| {
        Network::from_plastic_mesh(&mesh, Options::default(), damping, limits)
    };
    for value in [0., -0.1, f64::INFINITY, f64::NAN] {
        assert!(build(&[], &[Some(value)]).is_err());
    }
    assert!(build(&[], &[Some(LIMIT), None]).is_err());
    assert!(build(&[Rayleigh::default(); 2], &[Some(LIMIT)]).is_err());
    let model = build(&[], &[Some(LIMIT)]).unwrap();
    assert!(model.solid_plastic_state(1).is_err());
}
