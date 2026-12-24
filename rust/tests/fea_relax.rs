//! Reference changes and velocity resets for XYZ meshes.
use chrono_rs::{fea::Mesh, math::Vec3};

fn stretched_bar() -> Mesh {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, false).unwrap();
    mesh.add_node_with_mass(Vec3::X, false, 3.).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    mesh.step(0.125).unwrap();
    mesh.set_positions(&[(0, Vec3::X * 0.5), (1, Vec3::X * 2.5)])
        .unwrap();
    mesh.set_velocity(0, Vec3::X * 0.25).unwrap();
    mesh.set_fixed_preserving_velocity(0, true).unwrap();
    mesh.set_velocity(1, Vec3::X * 0.75).unwrap();
    mesh.set_load(1, Vec3::X * 4.).unwrap();
    mesh
}

fn check_stopped_bar(mesh: &Mesh) {
    assert_eq!(mesh.time(), 0.125);
    assert_eq!(mesh.point_mass(1), Some(3.));
    for (id, x, mass) in [(0, 0.5, 2.), (1, 2.5, 5.)] {
        let node = mesh.node(id).unwrap();
        assert_eq!(node.position, Vec3::X * x);
        assert_eq!(node.velocity, Vec3::ZERO);
        assert_eq!(node.fixed, id == 0);
        assert_eq!(node.mass, mass);
    }
    assert_eq!(mesh.node(1).unwrap().load, Vec3::X * 4.);
    let bar = mesh.bar_state(0).unwrap();
    assert_eq!((bar.length, bar.mass), (2., 4.));
}

#[test]
fn forcing_to_rest_removes_viscous_force_but_preserves_elastic_tension() {
    let mut mesh = stretched_bar();
    // The extension gives 16 N and the relative speed adds 2 N.
    assert_eq!(mesh.bar_state(0).unwrap().force, 18.);
    mesh.force_to_rest();
    check_stopped_bar(&mesh);
    assert_eq!(mesh.node(0).unwrap().reference, Vec3::ZERO);
    assert_eq!(mesh.node(1).unwrap().reference, Vec3::X);
    let bar = mesh.bar_state(0).unwrap();
    assert_eq!((bar.rest_length, bar.force, bar.stress), (1., 16., 16.));
    // The 5 kg free node still feels 4 N of applied force against 16 N.
    mesh.step(0.125).unwrap();
    assert!((mesh.node(1).unwrap().velocity + Vec3::X * 0.3).norm() < 1e-13);
}

#[test]
fn relaxation_resets_the_force_reference_and_preserves_setup_measurements() {
    let mut mesh = stretched_bar();
    mesh.relax().unwrap();
    check_stopped_bar(&mesh);
    for id in 0..2 {
        let node = mesh.node(id).unwrap();
        assert_eq!(node.reference, node.position);
    }
    let bar = mesh.bar_state(0).unwrap();
    // ChElementBar measures strain and stress from its setup length.
    // Only the force uses the distance between the relaxed references.
    assert_eq!(bar.rest_length, 1.);
    assert_eq!((bar.strain, bar.stress, bar.force), (1., 16., 0.));
    assert_eq!(mesh.krm(0, 1., 0., 0.).unwrap()[0][0], 16.);
    assert_eq!(mesh.krm(0, 0., 1., 0.).unwrap()[0][0], 4.);
    assert_eq!(mesh.krm(0, 0., 0., 1.).unwrap()[0][0], 2.);

    // The 2 m force reference gives 16 × 0.25 + 4 × 0.5 = 6 N.
    mesh.set_position(1, Vec3::X * 2.75).unwrap();
    mesh.set_velocity(1, Vec3::X * 0.5).unwrap();
    let bar = mesh.bar_state(0).unwrap();
    assert_eq!((bar.strain, bar.stress, bar.force), (1.25, 20., 6.));
}

#[test]
fn a_flat_tetrahedron_rolls_back_the_entire_relaxation_before_retry() {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, -Vec3::Z] {
        mesh.add_node(p, p == Vec3::ZERO).unwrap();
    }
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    mesh.add_tetra([0, 1, 2, 4], 24., 96., 0.).unwrap();
    mesh.step(0.125).unwrap();
    // Stretch the common edge, then put only the last tetrahedron's
    // fourth vertex in the shared base plane.
    mesh.set_positions(&[(1, Vec3::X * 2.), (4, Vec3::new(0.25, 0.25, 0.))])
        .unwrap();
    mesh.set_velocity(1, Vec3::X).unwrap();
    mesh.set_load(4, -Vec3::Z).unwrap();
    let before = mesh.clone();
    assert!(mesh.relax().is_err());
    assert_eq!(mesh.time(), before.time());
    for i in 0..5 {
        let (a, b) = (mesh.node(i).unwrap(), before.node(i).unwrap());
        assert_eq!(
            (a.reference, a.position, a.velocity),
            (b.reference, b.position, b.velocity)
        );
        assert_eq!((a.mass, a.load, a.fixed), (b.mass, b.load, b.fixed));
    }
    let bar = mesh.bar_state(0).unwrap();
    assert_eq!((bar.rest_length, bar.force), (1., 20.));
    for i in 0..2 {
        assert_eq!(
            mesh.tetra_stress(i).unwrap(),
            before.tetra_stress(i).unwrap()
        );
    }

    mesh.set_position(4, -Vec3::Z * 0.5).unwrap();
    mesh.relax().unwrap();
    for i in 0..5 {
        let node = mesh.node(i).unwrap();
        assert_eq!(node.reference, node.position);
        assert_eq!(node.velocity, Vec3::ZERO);
        assert_eq!(node.mass, before.node(i).unwrap().mass);
    }
    assert_eq!(mesh.bar_state(0).unwrap().force, 0.);
    for i in 0..2 {
        assert_eq!(mesh.tetra_stress(i).unwrap(), [0.; 6]);
    }
    // The X edge now spans 2 m, but the original shape gradient of
    // node 1 is still +X. A further 1/8 m gives 96 × 1/8 = 12 Pa.
    mesh.set_position(1, Vec3::X * 2.125).unwrap();
    for i in 0..2 {
        assert_eq!(mesh.tetra_stress(i).unwrap(), [12., 0., 0., 0., 0., 0.]);
    }
}

#[test]
fn corotated_tetra_uses_the_relaxed_reference_and_original_shape_gradients() {
    let mut mesh = Mesh::default();
    // Element order differs from mesh order. Forces follow the element.
    for p in [Vec3::X, Vec3::Z, Vec3::ZERO, Vec3::Y] {
        mesh.add_node(p, false).unwrap();
    }
    let ids = [2, 0, 3, 1];
    let id = mesh.add_tetra(ids, 24., 96., 0.).unwrap();
    mesh.set_position(ids[1], Vec3::X * 2.).unwrap();
    assert!((mesh.tetra_corotated(id).unwrap().stress[0] - 96.).abs() < 1e-12);
    mesh.relax().unwrap();

    // Rotate the relaxed shape 90 degrees around Z and translate it.
    // Its 2 m X edge now lies along world Y.
    let shift = Vec3::new(3., -5., 7.);
    let rotated = ids.map(|i| {
        let p = mesh.node(i).unwrap().reference;
        (i, shift + Vec3::new(-p.y, p.x, p.z))
    });
    mesh.set_positions(&rotated).unwrap();
    let relaxed = mesh.tetra_corotated(id).unwrap();
    assert!(relaxed.strain.iter().all(|x| x.abs() < 1e-13));
    assert!(relaxed.stress.iter().all(|x| x.abs() < 1e-12));
    assert!(relaxed.forces.iter().all(|f| f.norm() < 1e-12));

    // The additional 1/8 m acts through the setup gradient +X, giving
    // 1/8 strain and 12 Pa. The setup volume 1/6 m³ gives 2 N per end.
    mesh.set_position(ids[1], shift + Vec3::Y * 2.125).unwrap();
    let state = mesh.tetra_corotated(id).unwrap();
    assert!((state.strain[0] - 0.125).abs() < 1e-13);
    assert!((state.stress[0] - 12.).abs() < 1e-12);
    assert!(state.strain[1..].iter().all(|x| x.abs() < 1e-13));
    assert!(state.stress[1..].iter().all(|x| x.abs() < 1e-12));
    assert!((state.strain_energy_density() - 0.75).abs() < 1e-13);
    let mut net = Vec3::ZERO;
    let mut moment = Vec3::ZERO;
    for ((node, force), y) in ids.into_iter().zip(state.forces).zip([2., -2., 0., 0.]) {
        assert!((force - Vec3::Y * y).norm() < 1e-12);
        net += force;
        moment += mesh.node(node).unwrap().position.cross(force);
    }
    assert!(net.norm() < 1e-12);
    assert!(moment.norm() < 1e-12);
}

#[test]
fn corotated_query_rejects_unknown_and_flat_elements() {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, false).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    assert!(mesh.tetra_corotated(usize::MAX).is_err());
    // A mirrored apex gets forces, as ChElementTetraCorot_4 negates the
    // reflection; an apex in the base plane is singular.
    mesh.set_position(3, -Vec3::Z).unwrap();
    assert!(mesh.tetra_corotated(0).unwrap().forces[3].z > 0.);
    for position in [Vec3::new(0.25, 0.25, 0.), Vec3::ZERO] {
        mesh.set_position(3, position).unwrap();
        assert!(mesh.tetra_corotated(0).is_err());
        assert_eq!(mesh.node(3).unwrap().position, position);
        assert_eq!(mesh.node(3).unwrap().reference, Vec3::Z);
    }
    mesh.set_position(3, Vec3::Z).unwrap();
    assert_eq!(mesh.tetra_corotated(0).unwrap().forces, [Vec3::ZERO; 4]);
}

#[test]
fn relaxed_bar_has_no_geometric_stiffness_or_initial_elastic_impulse() {
    let mut mesh = stretched_bar();
    mesh.relax().unwrap();
    assert_eq!(mesh.krm(0, 1., 0., 0.).unwrap()[1][1], 0.);
    for chrono in [false, true] {
        let mut trial = mesh.clone();
        if chrono {
            trial.step_chrono_implicit(0.125).unwrap();
        } else {
            trial.step_implicit(0.125).unwrap();
        }
        // 4 N for 1/8 s, divided by M + h C + h² K = 5 + 1/2 + 1/4.
        assert!((trial.node(1).unwrap().velocity.x - 2. / 23.).abs() < 1e-14);
    }
}
