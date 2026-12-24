//! Objectivity and load balance of corotated solids in a spatial HHT network.
use chrono_rs::{
    fea::Mesh,
    math::{Quat, Vec3},
    nonlinear::{Network, Options},
    tetra::Corotated,
};

const REFERENCE: [Vec3; 4] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
const OPTIONS: Options = Options {
    hht_alpha: -0.2,
    tolerance: 1e-10,
    max_iterations: 16,
};

fn tetrahedron(clamp_base: bool) -> Mesh {
    let mut mesh = Mesh::new(Vec3::ZERO);
    for (i, p) in REFERENCE.into_iter().enumerate() {
        mesh.add_node(p, clamp_base && i < 3).unwrap();
    }
    // Volume 1/6, mass 8 kg, Lamé constants λ = μ = 240 Pa.
    mesh.add_tetra([0, 1, 2, 3], 48., 600., 0.25).unwrap();
    mesh
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

fn transformed(rotation: Quat, stretch: f64) -> Network {
    let mut model = Network::from_mesh(&tetrahedron(false), OPTIONS).unwrap();
    let displacement: Vec<_> = REFERENCE
        .into_iter()
        .flat_map(|p| {
            let stretched = p + Vec3::X * (stretch * p.x);
            let u = Vec3::new(2., -3., 4.) + rotation.rotate(stretched) - p;
            [u.x, u.y, u.z]
        })
        .collect();
    model
        .initialize(&displacement, &[0.; 12], &[0.; 12])
        .unwrap();
    model
}

fn energy(s: Corotated) -> f64 {
    // 1/2 times reference volume times stress : engineering strain.
    s.stress
        .into_iter()
        .zip(s.strain)
        .map(|(a, b)| a * b)
        .sum::<f64>()
        / 12.
}

#[test]
fn rigid_motion_produces_no_stress_or_acceleration() {
    let q = Quat::from_axis_angle(Vec3::new(2., -3., 4.), 2.4);
    let mut model = transformed(q, 0.);
    let initial = model.state().displacement.clone();
    model.step(0.01, &[0.; 12]).unwrap();
    let solid = model.solid_state(0).unwrap();
    for v in solid.strain.into_iter().chain(solid.stress) {
        near(v, 0.);
    }
    for force in solid.forces {
        near(force.norm(), 0.);
    }
    for (i, expected) in initial.into_iter().enumerate() {
        near(model.state().displacement[i], expected);
        near(model.state().velocity[i], 0.);
        near(model.state().acceleration[i], 0.);
    }
    assert!(model.solid_state(1).is_err());
}

#[test]
fn superposed_rotation_preserves_strain_energy_and_rotates_nodal_forces() {
    let q = Quat::from_axis_angle(Vec3::new(-2., 1., 3.), 1.7);
    let original = transformed(Quat::IDENTITY, 0.025).solid_state(0).unwrap();
    let rotated = transformed(q, 0.025);
    let current = rotated.solid_state(0).unwrap();
    near(energy(original), 0.5 * 18. * 0.025 / 6.);
    near(energy(current), energy(original));
    for i in 0..6 {
        near(current.strain[i], original.strain[i]);
        near(current.stress[i], original.stress[i]);
    }
    // σ = diag(18,6,6). A vertex with gradient eᵢ carries -V σ eᵢ.
    let forces = [Vec3::new(3., 1., 1.), -Vec3::X * 3., -Vec3::Y, -Vec3::Z];
    for (i, f) in forces.into_iter().enumerate() {
        near((original.forces[i] - f).norm(), 0.);
        near((current.forces[i] - q.rotate(f)).norm(), 0.);
        let a = &rotated.state().acceleration[3 * i..3 * i + 3];
        near(
            (Vec3::new(a[0], a[1], a[2]) * 2. - current.forces[i]).norm(),
            0.,
        );
    }
}

#[test]
fn mixed_bar_and_solid_share_nodal_mass_and_endpoint_forces() {
    let mut mesh = tetrahedron(true);
    mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
    mesh.gravity = -Vec3::Z * 2.;
    mesh.set_load(3, Vec3::Z * 4.).unwrap();
    mesh.add_bar(0, 3, 0.5, 4., 240., 0.05).unwrap();
    let mut model = Network::from_mesh(&mesh, OPTIONS).unwrap();
    // Solid contributes 2 kg, bar contributes 1 kg to the free apex.
    // Internal force = -120z (solid) - 120z - 6v (bar).
    let net = |z: f64, v: f64, load: f64| load + 4. - 3. * 2. - 240. * z - 6. * v;
    model
        .initialize(&[0., 0., 0.025], &[0., 0., 0.1], &[0., 0., 1.])
        .unwrap();
    let old = net(0.025, 0.1, 1.);
    near(model.state().acceleration[2], old / 3.);
    near(model.solid_state(0).unwrap().forces[3].z, -3.);
    near(model.truss_bar(0).unwrap().force, 3.6);
    model.step(0.02, &[0., 0., -2.]).unwrap();
    let state = model.state();
    let z = state.displacement[2];
    let v = state.velocity[2];
    near(3. * state.acceleration[2], 0.8 * net(z, v, -2.) + 0.2 * old);
    near(model.solid_state(0).unwrap().forces[3].z, -120. * z);
    near(model.truss_bar(0).unwrap().force, 120. * z + 6. * v);
    near(state.displacement[0], 0.);
    near(state.displacement[1], 0.);
}

#[test]
fn collapse_rejects_initial_and_predicted_states_without_losing_history() {
    let mut model = Network::from_mesh(&tetrahedron(true), OPTIONS).unwrap();
    let zero = [0.; 3];
    let downward = [0., 0., -1.];
    // A mirrored apex is accepted, as ChElementTetraCorot_4 negates the
    // reflection. An apex on the base vertex is singular.
    model.initialize(&[0., 0., -2.], &zero, &zero).unwrap();
    model.initialize(&zero, &downward, &zero).unwrap();
    let mut reference = model.clone();
    // The initial acceleration is zero, so dt=1 predicts the apex on the base.
    assert!(model.initialize(&downward, &zero, &zero).is_err());
    assert_eq!(model.state(), reference.state());
    assert!(model.step(1., &zero).is_err());
    assert_eq!(model.state(), reference.state());
    near(energy(model.solid_state(0).unwrap()), 0.);
    for system in [&mut model, &mut reference] {
        system.step(0.01, &zero).unwrap();
    }
    assert_eq!(model.state(), reference.state());
    assert!(energy(model.solid_state(0).unwrap()) > 0.);
}
