//! Pinning and releasing XYZ nodes during a structural simulation.
use chrono_rs::{
    fea::{Error, ExplicitMethod, Mesh, Projection},
    math::Vec3,
};

fn held(mesh: &Mesh, id: usize, position: Vec3) {
    let node = mesh.node(id).unwrap();
    assert!(node.fixed);
    assert_eq!((node.position, node.velocity), (position, Vec3::ZERO));
}

#[test]
fn pin_holds_the_current_pose_and_release_starts_at_rest_under_load() {
    let mut mesh = Mesh::new(Vec3::Z * -8.);
    let id = mesh.add_node_with_mass(Vec3::X, false, 2.).unwrap();
    let other = mesh.add_node_with_mass(Vec3::Y, false, 1.).unwrap();
    let load = Vec3::new(4., 0., 8.);
    mesh.set_load(id, load).unwrap();
    mesh.set_velocity(id, Vec3::new(1., -1., 1.)).unwrap();
    let dt = 0.25;
    mesh.step(dt).unwrap();
    let position = Vec3::new(1.375, -0.25, 0.);
    mesh.set_fixed(id, false).unwrap();
    let moving = mesh.node(id).unwrap();
    assert_eq!(moving.position, position);
    assert_eq!(moving.velocity, Vec3::new(1.5, -1., 0.));

    mesh.set_fixed(id, true).unwrap();
    held(&mesh, id, position);
    assert_eq!(mesh.time(), dt);
    assert!(mesh.set_velocity(id, Vec3::X).is_err());
    mesh.set_fixed(id, true).unwrap();
    for method in [
        ExplicitMethod::Euler,
        ExplicitMethod::SemiImplicit,
        ExplicitMethod::Heun,
        ExplicitMethod::RungeKutta,
    ] {
        mesh.step_with(dt, method).unwrap();
        held(&mesh, id, position);
    }
    mesh.step_implicit(dt).unwrap();
    held(&mesh, id, position);
    assert_eq!(mesh.time(), 6. * dt);
    assert_eq!(
        mesh.node(other).unwrap().velocity,
        mesh.gravity * mesh.time()
    );

    mesh.set_fixed(id, false).unwrap();
    let released = mesh.node(id).unwrap();
    assert!(!released.fixed);
    assert_eq!(
        (released.reference, released.load, released.mass),
        (Vec3::X, load, 2.)
    );
    assert_eq!(
        (released.position, released.velocity),
        (position, Vec3::ZERO)
    );
    mesh.step_implicit(dt).unwrap();
    let velocity = Vec3::new(0.5, 0., -1.);
    assert!((mesh.node(id).unwrap().velocity - velocity).norm() < 1e-13);
    assert!((mesh.node(id).unwrap().position - position - velocity * dt).norm() < 1e-13);
}

#[test]
fn retained_velocity_survives_a_fixed_interval_and_drives_the_next_step() {
    let mut mesh = Mesh::new(Vec3::Z * -8.);
    let id = mesh.add_node_with_mass(Vec3::X, false, 2.).unwrap();
    mesh.set_load(id, Vec3::new(4., 0., 8.)).unwrap();
    mesh.set_velocity(id, Vec3::new(0.25, -0.5, 0.75)).unwrap();
    let dt = 0.125;
    mesh.step(dt).unwrap();
    let velocity = Vec3::new(0.5, -0.5, 0.25);
    let position = Vec3::X + velocity * dt;
    let check = |mesh: &Mesh, fixed| {
        let node = mesh.node(id).unwrap();
        assert_eq!(node.fixed, fixed);
        assert_eq!((node.position, node.velocity), (position, velocity));
    };

    mesh.set_fixed_preserving_velocity(id, true).unwrap();
    check(&mesh, true);
    mesh.step_implicit(dt).unwrap();
    check(&mesh, true);
    mesh.set_fixed_preserving_velocity(id, true).unwrap();
    mesh.step_with(dt, ExplicitMethod::RungeKutta).unwrap();
    check(&mesh, true);
    assert_eq!(mesh.time(), 3. * dt);

    mesh.set_fixed_preserving_velocity(id, false).unwrap();
    check(&mesh, false);
    mesh.step_implicit(dt).unwrap();
    // Gravity and load act again from the retained velocity.
    let next = velocity + Vec3::new(2., 0., -4.) * dt;
    let node = mesh.node(id).unwrap();
    assert!((node.velocity - next).norm() < 1e-13);
    assert!((node.position - position - next * dt).norm() < 1e-13);
}

#[test]
fn retained_axial_velocity_drives_damping_until_an_ordinary_pin_stops_it() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, false).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    let velocity = Vec3::new(1., 2., -3.);
    mesh.set_velocity(1, velocity).unwrap();
    mesh.set_fixed_preserving_velocity(1, true).unwrap();
    // The damper sees 1 m/s along X while its endpoint stays at X.
    // This applies 4 N to the free 2 kg node for 1/8 s.
    assert_eq!(mesh.bar_state(0).unwrap().force, 4.);
    mesh.step(0.125).unwrap();
    let support = mesh.node(1).unwrap();
    assert!(support.fixed);
    assert_eq!((support.position, support.velocity), (Vec3::X, velocity));
    let free = mesh.node(0).unwrap();
    assert_eq!(free.velocity, Vec3::X * 0.25);
    assert_eq!(free.position, Vec3::X / 32.);
    // Compression gives -0.5 N. The viscous term changes from +3 to
    // -1 N when set_fixed clears the already pinned endpoint's speed.
    assert_eq!(mesh.bar_state(0).unwrap().force, 2.5);
    mesh.set_fixed(1, true).unwrap();
    held(&mesh, 1, Vec3::X);
    assert_eq!(mesh.bar_state(0).unwrap().force, -1.5);
}

#[test]
fn pinning_one_bar_end_removes_its_damping_speed_but_retains_extension() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, false).unwrap();
    mesh.add_node(Vec3::X, false).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    mesh.set_velocity(1, Vec3::X).unwrap();
    mesh.step(0.125).unwrap();
    // Speeds are 1/4 and 3/4 m/s. The bar has 1 N elastic tension
    // and 2 N viscous tension before the second end stops.
    assert_eq!(mesh.bar_state(0).unwrap().force, 3.);
    let anchor = Vec3::X * (1. + 3. / 32.);
    mesh.set_fixed(1, true).unwrap();
    held(&mesh, 1, anchor);
    let bar = mesh.bar_state(0).unwrap();
    assert_eq!((bar.rest_length, bar.stress, bar.force), (1., 1., 0.));
    assert_eq!(mesh.node(0).unwrap().velocity, Vec3::X * 0.25);
    // Implicit Euler solves (m + h c + h² k) v = m v_old + h F_elastic.
    mesh.step_implicit(0.125).unwrap();
    held(&mesh, 1, anchor);
    assert!((mesh.node(0).unwrap().velocity - Vec3::X * (5. / 22.)).norm() < 1e-13);
}

#[test]
fn projected_link_rebuilds_its_active_nodes_after_pin_and_release() {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::ZERO, false, 2.).unwrap();
    mesh.add_node_with_mass(Vec3::ZERO, false, 6.).unwrap();
    let load = Vec3::new(8., -4., 2.);
    mesh.set_load(0, load).unwrap();
    let dt = 0.125;
    let step = |mesh: &mut Mesh| {
        mesh.step_projected(
            dt,
            ExplicitMethod::SemiImplicit,
            &[[0, 1]],
            Projection::default(),
        )
    };
    mesh.set_fixed(1, true).unwrap();
    assert_eq!(step(&mut mesh).unwrap(), [-load]);
    held(&mesh, 1, Vec3::ZERO);
    assert_eq!(mesh.node(0).unwrap().velocity, Vec3::ZERO);
    mesh.set_fixed(0, true).unwrap();
    assert_eq!(step(&mut mesh), Err(Error::InvalidProjection));
    assert_eq!(mesh.time(), dt);
    for id in [0, 1] {
        held(&mesh, id, Vec3::ZERO);
        mesh.set_fixed(id, false).unwrap();
    }
    // The 6 kg node now receives three quarters of the applied force.
    let reaction = step(&mut mesh).unwrap()[0];
    assert!((reaction + load * 0.75).norm() < 1e-13);
    for id in [0, 1] {
        assert!((mesh.node(id).unwrap().velocity - load * (dt / 8.)).norm() < 1e-13);
    }
}

#[test]
fn invalid_ids_and_a_massless_release_do_not_advance_the_mesh() {
    let mut mesh = Mesh::default();
    let moving = mesh.add_node_with_mass(Vec3::ZERO, false, 1.).unwrap();
    let anchor = mesh.add_node(Vec3::Y, true).unwrap();
    mesh.set_velocity(moving, Vec3::X).unwrap();
    mesh.step(0.25).unwrap();
    for bad in [2, usize::MAX] {
        assert!(mesh.set_fixed(bad, true).is_err());
        assert!(mesh.set_fixed(bad, false).is_err());
        assert!(mesh.set_fixed_preserving_velocity(bad, true).is_err());
        assert!(mesh.set_fixed_preserving_velocity(bad, false).is_err());
    }
    held(&mesh, anchor, Vec3::Y);
    mesh.set_fixed(anchor, false).unwrap();
    assert_eq!(mesh.step(0.25), Err(Error::MasslessNode));
    assert!(mesh.step_implicit(0.25).is_err());
    assert_eq!(mesh.time(), 0.25);
    let free = mesh.node(moving).unwrap();
    assert!(!free.fixed);
    assert_eq!((free.position, free.velocity), (Vec3::X * 0.25, Vec3::X));
    let released = mesh.node(anchor).unwrap();
    assert!(!released.fixed);
    assert_eq!(
        (released.position, released.velocity),
        (Vec3::Y, Vec3::ZERO)
    );

    mesh.set_point_mass(anchor, 2.).unwrap();
    mesh.set_load(anchor, Vec3::Z * 4.).unwrap();
    mesh.step(0.25).unwrap();
    assert_eq!(mesh.node(moving).unwrap().position, Vec3::X * 0.5);
    assert_eq!(mesh.node(anchor).unwrap().velocity, Vec3::Z * 0.5);
}

#[test]
fn retained_support_damping_matches_chrono_bar() {
    let dt = 1. / 16.;
    for row in include_str!("fea-bar-fixed-velocity.csv").lines() {
        let values: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
        let [implicit, initial, x, speed, tip, velocity, force] = values[..] else {
            panic!("invalid reference")
        };
        let mut mesh = Mesh::default();
        mesh.add_node(Vec3::ZERO, false).unwrap();
        mesh.add_node(Vec3::X, false).unwrap();
        mesh.add_bar(0, 1, 1., 2., 64., 0.125).unwrap();
        mesh.set_velocity(0, Vec3::X * 0.375).unwrap();
        mesh.set_fixed_preserving_velocity(0, true).unwrap();
        mesh.set_velocity(1, Vec3::X * initial).unwrap();
        if implicit == 1. {
            let mut backward = mesh.clone();
            backward.step_implicit(dt).unwrap();
            assert!(
                (backward.node(1).unwrap().velocity.x - (initial + 3. * dt) / 1.75).abs() < 1e-14
            );
            mesh.step_chrono_implicit(dt).unwrap();
        } else {
            mesh.step(dt).unwrap();
        }
        let base = mesh.node(0).unwrap();
        assert_eq!((base.position.x, base.velocity.x), (x, speed));
        assert!((mesh.node(1).unwrap().position.x - tip).abs() < 1e-14);
        assert!((mesh.node(1).unwrap().velocity.x - velocity).abs() < 1e-14);
        assert!((mesh.bar_state(0).unwrap().force - force).abs() < 1e-13);
    }
}
