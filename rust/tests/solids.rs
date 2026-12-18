use chrono_rs::{fea::Mesh, math::Vec3};

#[test]
fn mixed_mesh_equilibrium_and_dynamics() {
    let mut m = Mesh::default();
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        m.add_node(point, point != Vec3::Z).unwrap();
    }
    // Unit tetra, E=6000 and zero lateral coupling give axial stiffness 1000.
    m.add_tetra([0, 1, 2, 3], 24., 6000., 0.).unwrap();
    assert!(m.add_tetra([0, 0, 2, 3], 24., 6000., 0.).is_err());
    assert_eq!(m.node(3).unwrap().mass, 1.);
    m.add_bar(0, 3, 1., 2., 1000., 0.).unwrap();
    assert_eq!(m.node(3).unwrap().mass, 2.);
    m.set_load(3, Vec3::Z * 2.).unwrap();
    m.step_implicit(0.01).unwrap();
    let v = 0.02 / (2. + 0.01 * 0.01 * 2000.);
    assert!((m.node(3).unwrap().velocity.z - v).abs() < 1e-12);
    m.solve_static().unwrap();
    assert!((m.node(3).unwrap().position.z - 1.001).abs() < 1e-12);
    assert!((m.tetra_stress(0).unwrap()[2] - 6.).abs() < 1e-10);
    assert!((m.bar_state(0).unwrap().force - 1.).abs() < 1e-10);
    m.step(0.001).unwrap();
    assert!(m.node(3).unwrap().velocity.norm() < 1e-12);
}
