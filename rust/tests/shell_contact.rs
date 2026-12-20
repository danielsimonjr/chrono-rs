//! Projected contact velocities and transient shell loads use the same weights.
use chrono_rs::{math::Vec3, shell::Mesh, shell_material::Material};

fn panel() -> Mesh {
    let mut m = Mesh::new(Vec3::ZERO);
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, -Vec3::Y] {
        m.add_node(p, p == Vec3::ZERO).unwrap();
    }
    let material = Material::isotropic(1000., 0.).unwrap();
    for ids in [[0, 1, 2], [1, 0, 3]] {
        m.add_triangle(ids, material, 60., 0.1).unwrap();
    }
    m
}

fn same(a: &Mesh, b: &Mesh) {
    assert_eq!(a.time(), b.time());
    for i in 0..4 {
        let (x, y) = (a.node(i).unwrap(), b.node(i).unwrap());
        assert_eq!(x.load, y.load);
        assert!((x.velocity - y.velocity).norm() < 1e-12);
        assert!((x.position - y.position).norm() < 1e-12);
    }
}

#[test]
fn multiple_contacts_match_nodal_loads_for_one_step_only() {
    let mut m = panel();
    m.set_load(3, -Vec3::Z).unwrap();
    let mut manual = m.clone();
    let contacts = [
        (0, Vec3::new(0.25, 0.5, 2.), Vec3::X * 4.),
        (0, Vec3::new(-0.5, 0.25, -1.), Vec3::Y * 4.),
        (1, Vec3::new(0.25, -0.5, 0.), Vec3::Z * 4.),
    ];
    // Negative X gives node 1 a negative share of the second load.
    // Face 1 shares the fixed node and traverses edge 0-1 in reverse.
    manual.set_load(1, Vec3::new(1., -2., 1.)).unwrap();
    manual.set_load(2, Vec3::new(2., 1., 0.)).unwrap();
    manual.set_load(3, Vec3::Z).unwrap();
    let dt = 1. / 1024.;
    m.step_with_contacts(dt, &contacts).unwrap();
    manual.step(dt).unwrap();
    for i in [1, 2] {
        manual.set_load(i, Vec3::ZERO).unwrap();
    }
    manual.set_load(3, -Vec3::Z).unwrap();
    same(&m, &manual);
    assert_eq!(m.node(0).unwrap().velocity, Vec3::ZERO);
    assert_eq!(m.node(0).unwrap().position, Vec3::ZERO);
    m.step(dt).unwrap();
    manual.step_with_contacts(dt, &[]).unwrap();
    same(&m, &manual);
}

#[test]
fn velocity_and_force_project_to_the_deformed_plane_without_clamping() {
    let mut m = panel();
    m.set_load(1, Vec3::Z * 32.).unwrap();
    m.step(0.125).unwrap();
    m.set_load(1, Vec3::ZERO).unwrap();
    // The shared node has mass 2 and now lies at (1,0,1/4), moving at 2Z.
    // Offset the target from the face along the new normal (-1/4,0,1).
    let point = Vec3::new(0.25, 0.25, 1.125);
    let velocity = m.contact_velocity(0, point).unwrap();
    assert!((velocity - Vec3::Z).norm() < 1e-12);
    let outside = Vec3::new(1.25, -0.25, 0.3125);
    assert!((m.contact_velocity(0, outside).unwrap() - Vec3::Z * 2.5).norm() < 1e-12);
    let mut manual = m.clone();
    let force = Vec3::new(4., 8., -12.);
    manual.set_load(1, force * 0.5).unwrap();
    manual.set_load(2, force * 0.25).unwrap();
    let dt = 1. / 1024.;
    manual.step(dt).unwrap();
    manual.set_load(1, Vec3::ZERO).unwrap();
    manual.set_load(2, Vec3::ZERO).unwrap();
    m.step_with_contacts(dt, &[(0, point, force)]).unwrap();
    same(&m, &manual);
}

#[test]
fn rejected_contact_batches_preserve_state_and_allow_retry() {
    let mut m = panel();
    m.set_load(3, Vec3::X).unwrap();
    let mut expected = m.clone();
    let valid = (1, -Vec3::Y, Vec3::Z);
    let nan = Vec3::new(f64::NAN, 0., 0.);
    assert!(m.contact_velocity(2, Vec3::ZERO).is_err());
    assert!(m.contact_velocity(0, nan).is_err());
    assert!(m.step_with_contacts(0., &[valid]).is_err());
    for bad in [
        (2, Vec3::ZERO, Vec3::X),
        (0, nan, Vec3::X),
        (0, Vec3::ZERO, nan),
        // This valid force collapses face zero after integration.
        (0, Vec3::Y, Vec3::Y * -64.),
    ] {
        assert!(m.step_with_contacts(0.125, &[valid, bad]).is_err());
        same(&m, &expected);
    }
    expected.step(1. / 1024.).unwrap();
    m.step(1. / 1024.).unwrap();
    same(&m, &expected);
}

#[test]
fn tilted_face_matches_chrono_triangle_residual_and_speed() {
    let mut panel = Mesh::new(Vec3::ZERO);
    for p in [
        Vec3::new(1., 2., 3.),
        Vec3::new(3., 2., 3.),
        Vec3::new(1., 5., 7.),
    ] {
        panel.add_node(p, false).unwrap();
    }
    panel
        .add_triangle([0, 1, 2], Material::isotropic(1000., 0.).unwrap(), 3., 0.2)
        .unwrap();
    let dt = 1. / 1024.;
    let rows = include_str!("shell-contact.csv");
    assert_eq!(rows.lines().count(), 36);
    for line in rows.lines() {
        let data: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(data.len(), 15);
        let vector = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
        let mut m = panel.clone();
        m.step_with_contacts(dt, &[(0, vector(0), Vec3::new(4., -2., 3.))])
            .unwrap();
        for i in 0..3 {
            let node = m.node(i).unwrap();
            let load = node.velocity * (node.mass / dt);
            assert!((load - vector(3 + 3 * i)).norm() < 1e-12);
        }
        assert!((m.contact_velocity(0, vector(0)).unwrap() - vector(12)).norm() < 1e-14);
    }
}
