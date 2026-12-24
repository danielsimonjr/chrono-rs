//! Nonlinear static equilibrium of spatial bars and corotated solids.
use chrono_rs::{fea::Mesh, math::Vec3, tetra::Rayleigh};

const TOL: f64 = 1e-11;
const ORIGIN: Vec3 = Vec3::new(2., -3., 1.);

fn rotated_patch() -> Mesh {
    let mut mesh = Mesh::default();
    mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, p != Vec3::X).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    mesh.add_bar(0, 1, 1., 2., 16., 0.25).unwrap();
    mesh.set_point_mass(1, 3.).unwrap();
    mesh.set_tetra_damping(
        0,
        Rayleigh {
            alpha: 0.5,
            beta: 0.02,
        },
    )
    .unwrap();
    mesh.step(0.125).unwrap();

    // The free X corner now points up. The bar and tetrahedron each
    // supply 1 kg to this corner, bringing its total mass to 5 kg.
    let offsets = [Vec3::ZERO, Vec3::Z, Vec3::Y, -Vec3::X];
    mesh.set_positions(&[0, 1, 2, 3].map(|i| (i, ORIGIN + offsets[i])))
        .unwrap();
    mesh.gravity = -Vec3::Z * 2.;
    mesh.set_load(1, Vec3::Z * 14.).unwrap();
    mesh.set_velocity(1, Vec3::new(0.5, 0., -1.)).unwrap();
    mesh
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    assert_eq!(mesh.gravity, before.gravity);
    assert_eq!(mesh.corotated(), before.corotated());
    let mut id = 0;
    while let Some(b) = before.node(id) {
        let a = mesh.node(id).unwrap();
        assert_eq!(
            (a.position, a.velocity, a.load),
            (b.position, b.velocity, b.load)
        );
        assert_eq!(
            (a.reference, a.mass, a.fixed),
            (b.reference, b.mass, b.fixed)
        );
        id += 1;
    }
    assert!(mesh.node(id).is_none());
}

#[test]
fn mixed_equilibrium_uses_corotated_forces_regardless_of_the_dynamic_setting() {
    for mode in [false, true] {
        let mut mesh = rotated_patch();
        mesh.set_corotated(mode);
        let before = mesh.clone();
        // The axial stiffnesses are EA/L = 16 and EV = 16 N/m.
        // Balancing the net 14 - 10 N requires exactly 1/8 m extension.
        assert_eq!(mesh.solve_static_nonlinear(1, TOL).unwrap(), 1);
        assert_eq!(mesh.time(), before.time());
        assert_eq!(mesh.corotated(), mode);
        for id in 0..4 {
            let (n, old) = (mesh.node(id).unwrap(), before.node(id).unwrap());
            assert_eq!(n.velocity, Vec3::ZERO);
            assert_eq!(
                (n.reference, n.load, n.mass, n.fixed),
                (old.reference, old.load, old.mass, old.fixed)
            );
            if n.fixed {
                assert_eq!(n.position, old.position);
            }
        }
        let tip = mesh.node(1).unwrap();
        assert!((tip.position - ORIGIN - Vec3::Z * 1.125).norm() < TOL);
        let tension = mesh.bar_state(0).unwrap().force;
        let solid = mesh.tetra_corotated(0).unwrap();
        assert!((tension - 2.).abs() < TOL);
        assert!((solid.forces[1] + Vec3::Z * 2.).norm() < TOL);
        let residual = tip.load + mesh.gravity * tip.mass + solid.forces[1] - Vec3::Z * tension;
        assert!(residual.norm() < TOL);

        // An already balanced mesh needs no correction, but still stops.
        mesh.set_velocity(1, Vec3::Y).unwrap();
        assert_eq!(mesh.solve_static_nonlinear(1, TOL).unwrap(), 0);
        assert_eq!(mesh.node(1).unwrap().velocity, Vec3::ZERO);
        assert_eq!(mesh.time(), before.time());
    }
}

#[test]
fn held_support_velocities_drive_both_axial_dampers() {
    let mut mesh = rotated_patch();
    let support = Vec3::Z * (25. / 32.);
    // Give all three supports the same axial speed to avoid shear.
    for id in [0, 2, 3] {
        mesh.set_fixed(id, false).unwrap();
        mesh.set_velocity(id, support).unwrap();
        mesh.set_fixed_preserving_velocity(id, true).unwrap();
    }
    let before = mesh.clone();
    assert_eq!(mesh.solve_static_nonlinear(1, TOL).unwrap(), 1);
    // The bar contributes 4 × 25/32 = 3.125 N of damping, the solid
    // contributes 0.02 × 16 × 25/32 = 0.25 N, and the applied net is 4 N.
    let extension = (4. + 3.125 + 0.25) / 32.;
    let tip = mesh.node(1).unwrap();
    assert!((tip.position - ORIGIN - Vec3::Z * (1. + extension)).norm() < TOL);
    assert_eq!(tip.velocity, Vec3::ZERO);
    assert!((mesh.bar_state(0).unwrap().force - 0.5625).abs() < TOL);
    for id in [0, 2, 3] {
        let node = mesh.node(id).unwrap();
        assert!(node.fixed);
        assert_eq!(node.position, before.node(id).unwrap().position);
        assert_eq!(node.velocity, support);
    }
    assert_eq!(mesh.time(), before.time());
    // The query follows the dynamic frame switch, while the nonlinear
    // solve always uses the rotated law.
    mesh.set_corotated(true);
    let viscous = mesh.tetra_damping_forces(0).unwrap()[1];
    assert!((viscous - Vec3::Z * 0.25).norm() < TOL);
    assert_eq!(mesh.solve_static_nonlinear(1, TOL).unwrap(), 0);
}

#[test]
fn changing_bar_directions_require_multiple_corrections_and_allow_retry() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::Z * 1.25, false).unwrap();
    for axis in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y] {
        let base = mesh.add_node(axis * 3., true).unwrap();
        mesh.add_bar(0, base, 1., 2., 52., 0.).unwrap();
    }
    // At the target height 2.25 m, each 3.25 m bar has length 3.75 m.
    // Each pulls with 8 N, with vertical component 8 × 2.25 / 3.75.
    mesh.set_load(0, Vec3::Z * 19.2).unwrap();
    mesh.set_velocity(0, Vec3::X).unwrap();
    let before = mesh.clone();
    assert!(mesh.solve_static_nonlinear(1, TOL).is_err());
    unchanged(&mesh, &before);

    let count = mesh.solve_static_nonlinear(32, TOL).unwrap();
    assert!((2..=32).contains(&count));
    let apex = mesh.node(0).unwrap();
    assert_eq!(apex.velocity, Vec3::ZERO);
    assert!((apex.position - Vec3::Z * 2.25).norm() < TOL);
    for id in 0..4 {
        assert!((mesh.bar_state(id).unwrap().force - 8.).abs() < TOL);
    }
    assert_eq!(mesh.solve_static_nonlinear(1, TOL).unwrap(), 0);
}

#[test]
fn invalid_controls_and_inverted_solids_preserve_the_entire_state() {
    let mut mesh = rotated_patch();
    let before = mesh.clone();
    assert!(mesh.solve_static_nonlinear(0, TOL).is_err());
    unchanged(&mesh, &before);
    for tolerance in [0., -1., f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        assert!(mesh.solve_static_nonlinear(10, tolerance).is_err());
        unchanged(&mesh, &before);
    }
    // ChElementTetraCorot_4 negates the reflection of a mirrored solid,
    // so the inverted start solves; an overflowing start is rejected.
    let mut mirrored = mesh.clone();
    mirrored.set_position(1, ORIGIN - Vec3::Z).unwrap();
    assert!(mirrored.solve_static_nonlinear(10, TOL).is_ok());
    mesh.set_position(1, ORIGIN + Vec3::Z * 1e300).unwrap();
    let inverted = mesh.clone();
    assert!(mesh.solve_static_nonlinear(10, TOL).is_err());
    unchanged(&mesh, &inverted);
    mesh.set_position(1, ORIGIN + Vec3::Z).unwrap();
    assert_eq!(mesh.solve_static_nonlinear(1, TOL).unwrap(), 1);
}
