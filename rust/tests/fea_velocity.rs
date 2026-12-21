//! Analytical checks for assigning world velocities to XYZ nodes.
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh, NodePlane, PlaneContact, Projection},
    math::Vec3,
};

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-13,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn live_velocity_replacement_preserves_the_load_and_starting_pose() {
    let mut initial = Mesh::new(Vec3::Z * -8.);
    let origin = Vec3::new(0.25, 0., -1.);
    let id = initial.add_node_with_mass(origin, false, 2.).unwrap();
    let load = Vec3::new(2., -4., 8.);
    initial.set_load(id, load).unwrap();
    let dt = 0.125;
    initial.step(dt).unwrap();
    let start = initial.node(id).unwrap().position;
    let v = Vec3::new(-1., 2., 0.5);
    initial.set_velocity(id, v).unwrap();
    let node = initial.node(id).unwrap();
    assert_eq!(initial.time(), dt);
    assert_eq!((node.position, node.reference), (start, origin));
    assert_eq!((node.mass, node.velocity, node.load), (2., v, load));

    // The factor selects the initial, average or final velocity for dx.
    let dv = Vec3::new(1., -2., -4.) * dt;
    for (method, factor) in [
        (Some(ExplicitMethod::Euler), 0.),
        (Some(ExplicitMethod::Heun), 0.5),
        (Some(ExplicitMethod::RungeKutta), 0.5),
        (Some(ExplicitMethod::SemiImplicit), 1.),
        (None, 1.),
    ] {
        let mut mesh = initial.clone();
        match method {
            Some(method) => mesh.step_with(dt, method).unwrap(),
            None => mesh.step_implicit(dt).unwrap(),
        }
        assert_eq!(mesh.time(), 2. * dt);
        near(mesh.node(id).unwrap().velocity, v + dv);
        near(
            mesh.node(id).unwrap().position,
            start + (v + dv * factor) * dt,
        );
    }
}

#[test]
fn bar_damping_uses_the_assigned_axial_speed_immediately() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.set_velocity(1, Vec3::X).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    // m = 2, k = 16, c = 4. Initial tension is purely viscous.
    let state = mesh.bar_state(0).unwrap();
    assert_eq!((state.force, state.stress), (4., 0.));
    let mut implicit = mesh.clone();
    mesh.step(0.125).unwrap();
    near(mesh.node(1).unwrap().velocity, Vec3::X * 0.75);
    implicit.step_implicit(0.125).unwrap();
    // Backward Euler gives v = m / (m + h c + h² k).
    near(implicit.node(1).unwrap().velocity, Vec3::X * (8. / 11.));

    // The existing extension supplies 1.5 N of tension. Only the
    // axial component of the new speed contributes to the damper.
    mesh.set_velocity(1, Vec3::new(-0.25, 2., 0.)).unwrap();
    let state = mesh.bar_state(0).unwrap();
    assert_eq!((state.force, state.stress), (0.5, 1.5));
}

#[test]
fn projected_impact_uses_the_incoming_velocity_for_bounce_and_friction() {
    let incoming = Vec3::new(0.75, -0.5, -2.);
    let dt = 1. / 128.;
    // The rebound changes normal speed by 3 m/s. At friction 0.5
    // that leaves enough impulse to stop both tangential components.
    for (friction, outgoing) in [(0., Vec3::new(0.75, -0.5, 1.)), (0.5, Vec3::Z)] {
        let mut mesh = Mesh::default();
        let node = mesh.add_node_with_mass(Vec3::ZERO, false, 2.).unwrap();
        mesh.set_velocity(node, incoming).unwrap();
        let surface = PlaneContact {
            plane: NodePlane {
                node,
                normal: Vec3::Z,
                offset: 0.,
                friction,
            },
            velocity: Vec3::ZERO,
            restitution: 0.5,
            bounce_threshold: 0.125,
        };
        let reactions = mesh
            .step_projected_surfaces(
                dt,
                ExplicitMethod::SemiImplicit,
                &[],
                &[surface],
                Projection::default(),
            )
            .unwrap();
        assert_eq!(reactions.len(), 1);
        near(reactions[0] * dt, (outgoing - incoming) * 2.);
        near(mesh.node(node).unwrap().velocity, outgoing);
        near(mesh.node(node).unwrap().position, outgoing * dt);
    }
}

#[test]
fn invalid_velocities_and_a_collapsed_bar_leave_the_last_valid_state() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 2., 16., 0.).unwrap();
    let incoming = Vec3::X * -8.;
    mesh.set_velocity(1, incoming).unwrap();
    mesh.set_velocity(0, Vec3::ZERO).unwrap();
    assert!(mesh.set_velocity(0, Vec3::Y).is_err());
    assert!(mesh.set_velocity(2, Vec3::ZERO).is_err());
    assert!(mesh.set_velocity(usize::MAX, Vec3::X).is_err());
    for invalid in [
        Vec3::new(f64::NAN, 0., 0.),
        Vec3::new(1., f64::INFINITY, 2.),
        Vec3::new(1., 2., f64::NEG_INFINITY),
    ] {
        assert!(mesh.set_velocity(1, invalid).is_err());
        assert_eq!(mesh.node(1).unwrap().velocity, incoming);
    }
    assert_eq!(mesh.node(0).unwrap().velocity, Vec3::ZERO);
    assert_eq!(mesh.step(0.125), Err(Error::DegenerateBar));
    assert_eq!(mesh.time(), 0.);
    let node = mesh.node(1).unwrap();
    assert_eq!((node.position, node.velocity), (Vec3::X, incoming));
    mesh.set_velocity(1, -Vec3::X).unwrap();
    mesh.step(0.125).unwrap();
    near(mesh.node(1).unwrap().position, Vec3::X * 0.875);
}
