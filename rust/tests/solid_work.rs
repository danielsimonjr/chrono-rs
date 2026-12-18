//! The world-space restoring force must be the negative gradient of stored energy.
use chrono_rs::{
    math::{Quat, Vec3},
    tetra::Tetra,
};

#[test]
fn corotated_energy_matches_virtual_work_in_a_rotated_shear() {
    let reference = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let tetra = Tetra::new(reference, 1200., 2e6, 0.25).unwrap();
    let rotation = Quat::from_axis_angle(Vec3::new(2., -3., 1.), 2.4);
    // Apply symmetric stretch with engineering shear 0.02, followed by rotation.
    let points = reference.map(|p| {
        rotation.rotate(p + Vec3::new(0.01 * p.y, 0.01 * p.x, 0.)) + Vec3::new(1., 2., -0.5)
    });
    let state = tetra.corotated(points).unwrap();
    let shear_modulus = 2e6 / (2. * 1.25);
    let density = 0.5 * shear_modulus * 0.02_f64.powi(2);
    assert!((state.strain_energy_density() - density).abs() < 1e-9);
    let energy = |p| tetra.corotated(p).unwrap().strain_energy_density() * tetra.volume();
    for node in 0..4 {
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let h = 1e-6;
            let mut plus = points;
            let mut minus = points;
            plus[node] += axis * h;
            minus[node] -= axis * h;
            let gradient = (energy(plus) - energy(minus)) / (2. * h);
            let error = (gradient + axis.dot(state.forces[node])).abs();
            assert!(error < 1e-5, "force discrepancy {error} N at node {node}");
        }
    }
}

#[test]
fn rayleigh_power_matches_lumped_drag_and_material_strain_rate() {
    use chrono_rs::tetra::Rayleigh;
    let reference = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    let tetra = Tetra::new(reference, 1200., 2e6, 0.25).unwrap();
    let rotation = Quat::from_axis_angle(Vec3::new(1., -2., 3.), 1.7);
    let positions = reference.map(|p| rotation.rotate(p) + Vec3::new(-0.3, 1.2, 0.5));
    // Superpose a uniform velocity and rigid spin on a simple material shear.
    // Only the shear contributes to the stiffness-proportional dissipation.
    let rate = 0.7;
    let velocities = reference.map(|p| {
        let local =
            Vec3::new(0.2, 0.4, -0.1) + Vec3::new(1., 2., 3.).cross(p) + Vec3::X * (p.y * rate);
        rotation.rotate(local)
    });
    let speed_squared: f64 = velocities.iter().map(|v| v.dot(*v)).sum();
    for (alpha, beta) in [(0., 0.01), (1.2, 0.), (1.2, 0.01)] {
        let (forces, _) = tetra
            .rayleigh_tangent(positions, velocities, Rayleigh { alpha, beta }, 0., 0.)
            .unwrap();
        let dissipated: f64 = forces.iter().zip(velocities).map(|(f, v)| -f.dot(v)).sum();
        let drag = alpha * tetra.nodal_mass() * speed_squared;
        let shear = beta * tetra.volume() * (2e6 / 2.5) * rate * rate;
        assert!((dissipated - drag - shear).abs() < 1e-9);
    }
}
