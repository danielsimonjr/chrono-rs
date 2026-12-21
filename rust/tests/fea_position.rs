//! Editing current XYZ coordinates without resetting structural references.
use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn moving_a_tip_changes_the_bar_axis_extension_and_damping_immediately() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    mesh.step(0.125).unwrap();
    let velocity = Vec3::new(0.5, 0.25, 0.);
    let load = Vec3::new(0., 1., 2.);
    mesh.set_velocity(1, velocity).unwrap();
    mesh.set_load(1, load).unwrap();
    let position = Vec3::Y * 1.25;
    mesh.set_position(1, position).unwrap();
    let tip = mesh.node(1).unwrap();
    assert_eq!(mesh.time(), 0.125);
    assert_eq!((tip.position, tip.reference), (position, Vec3::X));
    assert_eq!((tip.velocity, tip.load, tip.mass), (velocity, load, 2.));

    // Elastic tension is 4 N. Viscous tension now uses the Y speed.
    let bar = mesh.bar_state(0).unwrap();
    assert_eq!((bar.rest_length, bar.length, bar.mass), (1., 1.25, 4.));
    assert_eq!((bar.strain, bar.stress, bar.force), (0.25, 4., 5.));
    mesh.step(0.125).unwrap();
    let next = Vec3::new(0.5, 0., 0.125);
    assert_eq!(mesh.node(1).unwrap().velocity, next);
    assert_eq!(mesh.node(1).unwrap().position, position + next * 0.125);
}

#[test]
fn affine_position_batch_sets_tetra_stress_and_restoring_force() {
    let mut mesh = Mesh::default();
    let reference = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
    for (i, point) in reference.into_iter().enumerate() {
        mesh.add_node(point, i != 1).unwrap();
    }
    mesh.add_tetra([0, 1, 2, 3], 24., 80., 0.25).unwrap();
    let shift = Vec3::new(0.375, -0.25, 0.5);
    let points = [
        shift,
        shift + Vec3::X * 1.0625,
        shift + Vec3::new(1., 31., 0.) / 32.,
        shift + Vec3::new(-1., 1., 18.) / 16.,
    ];
    mesh.set_positions(&[3, 1, 0, 2].map(|i| (i, points[i])))
        .unwrap();
    // Both Lamé coefficients are 32 Pa. The strain trace is 5/32,
    // and the translation cancels from every stress component.
    assert_eq!(mesh.tetra_stress(0).unwrap(), [9., 3., 13., 1., 2., -2.]);
    mesh.step(0.125).unwrap();
    // The free node has unit mass and shape gradient X in volume 1/6.
    let expected = Vec3::new(-9., -1., 2.) / 48.;
    assert!((mesh.node(1).unwrap().velocity - expected).norm() < 1e-13);
    for i in 0..4 {
        let node = mesh.node(i).unwrap();
        assert_eq!(node.reference, reference[i]);
        assert_eq!(node.fixed, i != 1);
        if node.fixed {
            assert_eq!(node.position, points[i]);
        }
    }
}

#[test]
fn a_batch_validates_bar_lengths_at_the_final_positions() {
    let mut mesh = Mesh::default();
    for i in 0..3 {
        mesh.add_node(Vec3::X * f64::from(i), i == 0).unwrap();
    }
    for i in 0..2 {
        mesh.add_bar(i, i + 1, 1., 2., 16., 0.).unwrap();
    }
    // Moving the support first would collapse the first bar. Both
    // bars keep their full length when translated simultaneously.
    assert!(mesh.set_position(0, Vec3::X).is_err());
    assert_eq!(mesh.node(0).unwrap().position, Vec3::ZERO);
    mesh.set_positions(&[(0, Vec3::X), (1, Vec3::X * 2.), (2, Vec3::X * 3.)])
        .unwrap();
    for i in 0..3 {
        let node = mesh.node(i).unwrap();
        assert_eq!(node.position, node.reference + Vec3::X);
    }
    assert_eq!(mesh.bar_state(0).unwrap().force, 0.);
    assert_eq!(mesh.bar_state(1).unwrap().force, 0.);
}

#[test]
fn malformed_and_overflowing_batches_leave_the_mesh_ready_to_retry() {
    let mut mesh = Mesh::default();
    for point in [Vec3::ZERO, Vec3::X, Vec3::X * 2., Vec3::Y, Vec3::Z] {
        mesh.add_node_with_mass(point, false, 1.).unwrap();
    }
    mesh.add_bar(0, 1, 1., 2., 16., 0.).unwrap();
    mesh.add_bar(1, 2, 1., 2., 16., 0.).unwrap();
    mesh.add_tetra([0, 1, 3, 4], 24., 80., 0.25).unwrap();
    mesh.step(0.125).unwrap();
    mesh.set_velocity(1, Vec3::Z).unwrap();
    mesh.set_load(2, Vec3::Y).unwrap();
    let mut control = mesh.clone();
    let check = |mesh: &Mesh, expected: &Mesh| {
        assert_eq!(mesh.time(), expected.time());
        for id in 0..5 {
            let a = mesh.node(id).unwrap();
            let b = expected.node(id).unwrap();
            assert_eq!(
                (a.position, a.velocity, a.load),
                (b.position, b.velocity, b.load)
            );
            assert_eq!(
                (a.reference, a.mass, a.fixed),
                (b.reference, b.mass, b.fixed)
            );
        }
    };
    assert!(mesh.set_position(usize::MAX, Vec3::ZERO).is_err());
    assert!(mesh.set_position(4, Vec3::new(0., f64::NAN, 0.)).is_err());
    check(&mesh, &control);
    let valid = (0, Vec3::X * 0.125);
    let middle = (1, Vec3::X * 1.25);
    for bad in [
        (5, Vec3::ZERO),
        (usize::MAX, Vec3::X),
        (2, Vec3::new(f64::NAN, 0., 0.)),
        (3, Vec3::new(0., f64::INFINITY, 0.)),
        (4, Vec3::new(0., 0., f64::NEG_INFINITY)),
        valid,
        (0, Vec3::X * 0.5),
        (2, middle.1),        // Final bar endpoints coincide.
        (2, Vec3::X * 1e308), // Finite position, overflowing bar force.
        (3, Vec3::Y * 1e308), // Finite position, overflowing tetra stress.
    ] {
        assert!(mesh.set_positions(&[valid, middle, bad]).is_err());
        check(&mesh, &control);
    }
    for target in [&mut mesh, &mut control] {
        target.set_positions(&[valid, middle]).unwrap();
        target.step(0.125).unwrap();
    }
    check(&mesh, &control);
}
