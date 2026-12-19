use chrono_rs::{
    fea::Mesh,
    math::Vec3,
    nonlinear::{Network, Options},
};

#[test]
fn moving_mesh_snapshot_preserves_momentum_and_is_independent_of_the_source() {
    // Excite a free triangle out of its plane, then remove the external impulse.
    let mut mesh = Mesh::default();
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y] {
        mesh.add_node(point, false).unwrap();
    }
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        mesh.add_bar(a, b, 0.01, 100., 12000., 0.02).unwrap();
    }
    let impulse = Vec3::new(0.3, -0.2, 0.7);
    mesh.set_load(1, impulse * 100.).unwrap();
    mesh.step(0.01).unwrap();
    mesh.set_load(1, Vec3::ZERO).unwrap();
    let mut sim = Network::from_truss(
        &mesh,
        Options {
            hht_alpha: -0.15,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sim.state().time, 0.);
    for i in 0..3 {
        let node = mesh.node(i).unwrap();
        let x = node.position - node.reference;
        let v = node.velocity;
        assert_eq!(
            &sim.state().displacement[3 * i..3 * i + 3],
            &[x.x, x.y, x.z]
        );
        assert_eq!(&sim.state().velocity[3 * i..3 * i + 3], &[v.x, v.y, v.z]);
        assert_eq!(
            sim.truss_bar(i).unwrap().force,
            mesh.bar_state(i).unwrap().force
        );
    }
    mesh.gravity = -Vec3::Z * 9.81;
    mesh.set_load(0, Vec3::Y * 1e4).unwrap();
    for _ in 0..100 {
        sim.step(0.005, &[0.; 9]).unwrap();
        let momentum = sim
            .state()
            .velocity
            .as_chunks::<3>()
            .0
            .iter()
            .enumerate()
            .fold(Vec3::ZERO, |sum, (i, v)| {
                sum + mesh.node(i).unwrap().mass * Vec3::new(v[0], v[1], v[2])
            });
        assert!((momentum - impulse).norm() < 1e-10);
    }
    assert_eq!(mesh.time(), 0.01);
}
