//! Weighted RMS convergence of nonlinear static position corrections.
use chrono_rs::{fea::Mesh, math::Vec3};

fn patch(mesh: &mut Mesh, origin: Vec3) -> usize {
    // Unit tetrahedron with the X corner free. Its axial stiffness is
    // E V = 16 N/m and it has no lateral coupling (Poisson ratio zero).
    let [a, tip, c, d] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z]
        .map(|p| mesh.add_node(origin + p, p != Vec3::X).unwrap());
    mesh.add_tetra([a, tip, c, d], 24., 96., 0.).unwrap();
    tip
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    assert_eq!(mesh.corotated(), before.corotated());
    for i in 0..4 {
        let (a, b) = (mesh.node(i).unwrap(), before.node(i).unwrap());
        assert_eq!(
            (a.position, a.reference, a.velocity),
            (b.position, b.reference, b.velocity)
        );
        assert_eq!((a.load, a.fixed, a.mass), (b.load, b.fixed, b.mass));
    }
}

#[test]
fn an_initially_balanced_mesh_still_takes_one_correction() {
    let mut mesh = Mesh::default();
    let tip = patch(&mut mesh, Vec3::ZERO);
    mesh.step(0.125).unwrap();
    mesh.set_velocity(tip, Vec3::Y).unwrap();
    assert_eq!(mesh.solve_static_correction(1, 0., 1e-12).unwrap(), 1);
    assert_eq!(mesh.time(), 0.125);
    assert_eq!(mesh.node(tip).unwrap().position, Vec3::X);
    assert_eq!(mesh.node(tip).unwrap().velocity, Vec3::ZERO);
}

#[test]
fn weights_use_absolute_corrected_coordinates_and_all_free_components() {
    let mut initial = Mesh::default();
    let tip = patch(&mut initial, -Vec3::X * 2.);
    initial.set_load(tip, -Vec3::X * 2.).unwrap();
    // The sole nonzero change is dx = -1/8, from x = -1 to -1.125.
    // WRMS = |dx| / (sqrt(3) * (absolute + relative * 1.125)).
    // The first correction balances the force exactly. A second, zero
    // correction is necessary if the first was above the position limit.
    for (relative, absolute, count) in [
        (0., 0.08, 1),
        (0., 0.0625, 2),
        (0.0625, 0.005, 1),
        (0.0625, 0.0005, 2),
    ] {
        let mut mesh = initial.clone();
        assert_eq!(
            mesh.solve_static_correction(2, relative, absolute).unwrap(),
            count
        );
        assert_eq!(mesh.node(tip).unwrap().position, -Vec3::X * 1.125);
    }
    // A second balanced free node changes the divisor from 3 to 6.
    let other = patch(&mut initial, Vec3::Y * 3.);
    assert_eq!(initial.solve_static_correction(1, 0., 0.0625).unwrap(), 1);
    assert_eq!(
        initial.node(other).unwrap().position,
        Vec3::Y * 3. + Vec3::X
    );
}

#[test]
fn equality_at_the_correction_limit_does_not_converge() {
    let mut mesh = Mesh::default();
    let tip = mesh.add_node(Vec3::ZERO, false).unwrap();
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        let base = mesh.add_node(-axis, true).unwrap();
        mesh.add_bar(tip, base, 1., 2., 16., 0.).unwrap();
    }
    // K = 16 I. Every free component moves by exactly the absolute
    // tolerance, so the first weighted RMS is exactly one.
    mesh.set_load(tip, Vec3::new(2., 2., 2.)).unwrap();
    mesh.set_velocity(tip, Vec3::Z).unwrap();
    let before = mesh.clone();
    assert!(mesh.solve_static_correction(1, 0., 0.125).is_err());
    unchanged(&mesh, &before);
    assert_eq!(mesh.solve_static_correction(1, 0., 0.126).unwrap(), 1);
    let node = mesh.node(tip).unwrap();
    assert_eq!(node.position, Vec3::new(0.125, 0.125, 0.125));
    assert_eq!(node.velocity, Vec3::ZERO);
}

#[test]
fn rounded_away_motion_counts_as_zero_change_even_with_nonzero_force() {
    let mut mesh = Mesh::default();
    // At 2^50 the spacing between representable coordinates is 1/4 m.
    // The computed 1/16 m correction therefore leaves the tip stationary.
    let tip = patch(&mut mesh, Vec3::X * 2_f64.powi(50));
    mesh.set_load(tip, Vec3::X).unwrap();
    let position = mesh.node(tip).unwrap().position;
    assert_eq!(mesh.solve_static_correction(1, 0., 1e-9).unwrap(), 1);
    assert_eq!(mesh.node(tip).unwrap().position, position);
    assert_eq!(mesh.tetra_corotated(0).unwrap().forces, [Vec3::ZERO; 4]);
}

#[test]
fn invalid_controls_and_invalid_final_geometry_roll_back_the_solve() {
    let mut mesh = Mesh::default();
    let tip = patch(&mut mesh, Vec3::ZERO);
    mesh.step(0.125).unwrap();
    mesh.set_velocity(tip, Vec3::Z).unwrap();
    mesh.set_load(tip, -Vec3::X * 2.).unwrap();
    let before = mesh.clone();
    assert!(mesh.solve_static_correction(0, 0., 1.).is_err());
    unchanged(&mesh, &before);
    for bad in [-1., f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(mesh.solve_static_correction(1, bad, 1.).is_err());
        unchanged(&mesh, &before);
        assert!(mesh.solve_static_correction(1, 0., bad).is_err());
        unchanged(&mesh, &before);
    }
    assert!(mesh.solve_static_correction(1, 0.125, 0.).is_err());
    unchanged(&mesh, &before);

    // The correction passes a loose WRMS threshold but ends with zero
    // volume and must never become an accepted position. A negative
    // volume is accepted, as ChElementTetraCorot_4 negates the reflection.
    mesh.set_load(tip, Vec3::X * -16.).unwrap();
    let loaded = mesh.clone();
    assert!(mesh.solve_static_correction(1, 0., 8.).is_err());
    unchanged(&mesh, &loaded);
    let mut mirrored = mesh.clone();
    mirrored.set_load(tip, Vec3::X * -32.).unwrap();
    mirrored.solve_static_correction(1, 0., 8.).unwrap();
    mesh.set_load(tip, -Vec3::X * 2.).unwrap();
    assert_eq!(mesh.solve_static_correction(2, 0., 1e-10).unwrap(), 2);
    assert_eq!(mesh.node(tip).unwrap().position, Vec3::X * 0.875);
}
