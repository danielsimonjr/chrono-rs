//! Analytical checks for nodal mass, alone and with structural elements.
use chrono_rs::{
    fea::{ExplicitMethod, Mesh, Projection},
    math::Vec3,
};

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-13,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn isolated_mass_accelerates_under_persistent_load_and_gravity() {
    let start = Vec3::new(1., 2., -3.);
    let load = Vec3::new(8., -4., 12.);
    let acceleration = Vec3::new(2., -1., -5.);
    let dt = 0.125;
    let mut initial = Mesh::new(Vec3::Z * -8.);
    let free = initial.add_node_with_mass(start, false, 4.).unwrap();
    let fixed = initial.add_node_with_mass(Vec3::X, true, 3.).unwrap();
    initial.set_load(free, load).unwrap();
    initial.set_load(fixed, load).unwrap();

    // Euler steps use either the initial or final speed. Heun and
    // Runge-Kutta integrate this constant acceleration exactly.
    for (method, offset) in [
        (Some(ExplicitMethod::Euler), -dt),
        (Some(ExplicitMethod::SemiImplicit), dt),
        (Some(ExplicitMethod::Heun), 0.),
        (Some(ExplicitMethod::RungeKutta), 0.),
        (None, dt),
    ] {
        let mut mesh = initial.clone();
        for step in 1..=4 {
            match method {
                Some(method) => mesh.step_with(dt, method).unwrap(),
                None => mesh.step_implicit(dt).unwrap(),
            }
            let t = f64::from(step) * dt;
            assert_eq!(mesh.time(), t);
            let n = mesh.node(free).unwrap();
            assert_eq!((n.reference, n.mass, n.load), (start, 4., load));
            near(n.velocity, acceleration * t);
            near(n.position, start + acceleration * (0.5 * t * (t + offset)));
            let anchor = mesh.node(fixed).unwrap();
            assert_eq!((anchor.position, anchor.velocity), (Vec3::X, Vec3::ZERO));
        }
    }
}

#[test]
fn point_bar_and_tetra_masses_enter_gravity_and_inertia_once() {
    let mut mesh = Mesh::new(-Vec3::Z);
    mesh.use_lumped_gravity(); // The closed form gives weight to the bar mass too; ChMesh gives it none.
    mesh.add_node_with_mass(Vec3::ZERO, true, 7.).unwrap();
    mesh.add_node_with_mass(Vec3::X, false, 5.).unwrap();
    mesh.add_node_with_mass(Vec3::Y, true, 0.).unwrap();
    mesh.add_node(Vec3::Z, true).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.25).unwrap();
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();
    // The bar adds 2 kg per endpoint and the unit tetrahedron 1 kg per corner.
    let masses = [0, 1, 2, 3].map(|i| mesh.node(i).unwrap().mass);
    assert_eq!(masses, [10., 8., 1., 1.]);
    assert_eq!(
        [0, 1, 2, 3].map(|i| mesh.point_mass(i).unwrap()),
        [7., 5., 0., 0.]
    );
    assert_eq!(mesh.bar_state(0).unwrap().mass, 4.);
    let bar_mass = mesh.krm(0, 0., 0., 1.).unwrap();
    for (i, row) in bar_mass.iter().enumerate() {
        assert_eq!(row[i], 2.);
    }

    // The free corner at +X has K = diag(32,8,8), C = diag(4,0,0).
    // Including weight gives F = (4,2,-1). At h = 1/4 the implicit
    // diagonal M + h C + h² K is (11,8.5,8.5).
    mesh.set_load(1, Vec3::new(4., 2., 7.)).unwrap();
    mesh.step_implicit(0.25).unwrap();
    let velocity = Vec3::new(1. / 11., 1. / 17., -1. / 34.);
    near(mesh.node(1).unwrap().velocity, velocity);
    near(mesh.node(1).unwrap().position, Vec3::X + velocity * 0.25);

    mesh.solve_static().unwrap();
    let tip = mesh.node(1).unwrap();
    near(tip.position, Vec3::X + Vec3::new(0.125, 0.25, -0.125));
    assert_eq!(tip.velocity, Vec3::ZERO);
    assert_eq!(tip.mass, 8.);
    assert_eq!(mesh.time(), 0.25);
}

#[test]
fn replacing_a_huge_point_mass_recovers_bar_and_tetra_contributions() {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::ZERO, true, f64::MAX).unwrap();
    mesh.add_node_with_mass(Vec3::X, false, f64::MAX).unwrap();
    mesh.add_node(Vec3::Y, true).unwrap();
    mesh.add_node(Vec3::Z, true).unwrap();
    mesh.add_bar(0, 1, 1., 4., 16., 0.).unwrap();
    mesh.add_tetra([0, 1, 2, 3], 24., 96., 0.).unwrap();

    // Both 2 kg and 1 kg contributions disappear when rounded into
    // the total. Subtracting the old point mass would lose them.
    for id in [0, 1] {
        assert_eq!(mesh.node(id).unwrap().mass, f64::MAX);
        for point in [0., 5., f64::MAX, 1.] {
            mesh.set_point_mass(id, point).unwrap();
            assert_eq!(mesh.point_mass(id), Some(point));
            assert_eq!(mesh.node(id).unwrap().mass, 3. + point);
        }
    }
    mesh.set_load(1, Vec3::X * 8.).unwrap();
    mesh.step(0.125).unwrap();
    near(mesh.node(1).unwrap().velocity, Vec3::X * 0.25);
    assert_eq!(mesh.point_mass(1), Some(1.));
}

#[test]
fn replacing_a_point_mass_preserves_motion_and_changes_the_next_acceleration() {
    let mut mesh = Mesh::new(Vec3::Z * -2.);
    let id = mesh.add_node(Vec3::ZERO, false).unwrap();
    let load = Vec3::X * 8.;
    mesh.set_point_mass(id, 2.).unwrap();
    mesh.set_load(id, load).unwrap();
    mesh.step(0.5).unwrap();

    mesh.set_point_mass(id, 8.).unwrap();
    let n = mesh.node(id).unwrap();
    assert_eq!(mesh.time(), 0.5);
    assert_eq!((n.reference, n.load, n.mass), (Vec3::ZERO, load, 8.));
    near(n.velocity, Vec3::new(2., 0., -1.));
    near(n.position, Vec3::new(1., 0., -0.5));
    mesh.step_implicit(0.5).unwrap();
    near(mesh.node(id).unwrap().velocity, Vec3::new(2.5, 0., -2.));
    near(mesh.node(id).unwrap().position, Vec3::new(2.25, 0., -1.5));
    assert_eq!(mesh.point_mass(id), Some(8.));

    mesh.set_point_mass(id, 0.).unwrap();
    assert!(mesh.step(0.5).is_err());
    assert_eq!(mesh.time(), 1.);
    assert_eq!(mesh.node(id).unwrap().mass, 0.);
    near(mesh.node(id).unwrap().velocity, Vec3::new(2.5, 0., -2.));
}

#[test]
fn invalid_replacements_preserve_point_mass_even_when_the_element_dominates() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node_with_mass(Vec3::X, false, 2.).unwrap();
    mesh.add_bar(0, 1, 1., f64::MAX, 1., 0.).unwrap();
    let share = f64::MAX * 0.5;
    assert_eq!(mesh.point_mass(1), Some(2.));
    mesh.set_point_mass(1, 8.).unwrap();
    assert_eq!(mesh.node(1).unwrap().mass, share);
    for id in [2, usize::MAX] {
        assert_eq!(mesh.point_mass(id), None);
        assert!(mesh.set_point_mass(id, 1.).is_err());
    }
    // MAX is a valid point mass alone but overflows with this bar.
    for bad in [-1., f64::INFINITY, f64::NEG_INFINITY, f64::NAN, f64::MAX] {
        assert!(mesh.set_point_mass(1, bad).is_err());
        assert_eq!(mesh.point_mass(1), Some(8.));
        assert_eq!(mesh.node(1).unwrap().mass, share);
    }
    mesh.set_point_mass(1, share).unwrap();
    assert_eq!(mesh.point_mass(1), Some(share));
    assert_eq!(mesh.node(1).unwrap().mass, f64::MAX);
    assert_eq!(mesh.node(0).unwrap().mass, share);
}

#[test]
fn linked_points_share_the_load_in_proportion_to_mass() {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::ZERO, false, 2.).unwrap();
    mesh.add_node_with_mass(Vec3::ZERO, false, 6.).unwrap();
    let force = Vec3::new(8., -16., 4.);
    mesh.set_load(0, force).unwrap();
    let dt = 0.125;
    let reactions = mesh
        .step_projected(
            dt,
            ExplicitMethod::SemiImplicit,
            &[[0, 1]],
            Projection::default(),
        )
        .unwrap();
    assert_eq!(reactions.len(), 1);
    near(reactions[0], force * -0.75);
    let velocity = force * (dt / 8.);
    for id in 0..2 {
        near(mesh.node(id).unwrap().velocity, velocity);
        near(mesh.node(id).unwrap().position, velocity * dt);
    }
}

#[test]
fn invalid_mass_does_not_allocate_a_node_and_zero_mass_can_gain_inertia() {
    let mut mesh = Mesh::default();
    for fixed in [false, true] {
        for mass in [-1., f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
            assert!(mesh.add_node_with_mass(Vec3::ZERO, fixed, mass).is_err());
        }
    }
    assert!(mesh
        .add_node_with_mass(Vec3::new(0., f64::INFINITY, 0.), false, 1.)
        .is_err());
    assert_eq!(mesh.add_node_with_mass(Vec3::X, false, 0.).unwrap(), 0);
    assert!(mesh.step(0.125).is_err());
    assert!(mesh.step_implicit(0.125).is_err());
    assert_eq!(mesh.time(), 0.);
    assert_eq!(mesh.add_node(Vec3::ZERO, true).unwrap(), 1);
    mesh.add_bar(0, 1, 1., 2., 1., 0.).unwrap();
    assert_eq!(mesh.node(0).unwrap().mass, 1.);
    mesh.step(0.125).unwrap();
}

#[test]
fn overflow_in_a_loaded_step_does_not_advance_a_point_mass() {
    let mut mesh = Mesh::default();
    let id = mesh.add_node_with_mass(Vec3::Y, false, 0.5).unwrap();
    let load = Vec3::X * f64::MAX;
    mesh.set_load(id, load).unwrap();
    assert!(mesh.step(1.).is_err());
    assert!(mesh.step_implicit(1.).is_err());
    assert_eq!(mesh.time(), 0.);
    let n = mesh.node(id).unwrap();
    assert_eq!(
        (n.position, n.velocity, n.load),
        (Vec3::Y, Vec3::ZERO, load)
    );
    mesh.set_load(id, Vec3::X).unwrap();
    mesh.step(0.5).unwrap();
    near(mesh.node(id).unwrap().velocity, Vec3::X);
    near(mesh.node(id).unwrap().position, Vec3::Y + Vec3::X * 0.5);
}

#[test]
fn element_mass_overflow_leaves_all_node_masses_and_element_ids_unchanged() {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node_with_mass(p, true, 1.).unwrap();
    }
    mesh.add_node_with_mass(Vec3::Z, false, f64::MAX).unwrap();
    // Each element mass is finite. Only adding its last share overflows.
    assert!(mesh.add_bar(0, 3, 1., f64::MAX, 1., 0.).is_err());
    assert!(mesh.add_tetra([0, 1, 2, 3], f64::MAX, 1., 0.).is_err());
    let masses = [0, 1, 2, 3].map(|i| mesh.node(i).unwrap().mass);
    assert_eq!(masses, [1., 1., 1., f64::MAX]);
    assert!(mesh.bar_state(0).is_err());
    assert!(mesh.tetra_stress(0).is_err());
    mesh.set_point_mass(3, 1.).unwrap();
    assert_eq!(mesh.node(3).unwrap().mass, 1.);
}
