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
