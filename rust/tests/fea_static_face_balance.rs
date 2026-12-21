//! Static reactions on nodes attached to a triangular face at a signed offset.
use chrono_rs::{fea::Mesh, math::Vec3, truss::FaceLink};

const TOL: f64 = 1e-11;

fn link(node: usize, area: [f64; 2], offset: f64) -> FaceLink {
    FaceLink {
        node,
        face: [0, 1, 2],
        area,
        offset,
    }
}

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < TOL,
        "{actual:?} vs {expected:?}"
    );
}

fn unchanged(mesh: &Mesh, before: &Mesh) {
    assert_eq!(mesh.time(), before.time());
    assert_eq!(mesh.gravity, before.gravity);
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
fn loaded_nodes_share_an_inclined_face_and_react_in_input_order() {
    let mut mesh = Mesh::default();
    let origin = Vec3::new(2., -1., 0.5);
    let supports = [
        origin,
        origin + Vec3::Y * 2.,
        origin + Vec3::new(-4., 0., 3.),
    ];
    for p in supports {
        mesh.add_node(p, true).unwrap();
    }
    mesh.add_node_with_mass(Vec3::ZERO, false, 2.).unwrap();
    mesh.add_node_with_mass(Vec3::Z, false, 3.).unwrap();
    mesh.step(0.125).unwrap();
    mesh.gravity = -Vec3::Z * 4.;
    mesh.set_load(3, Vec3::new(1., 2., 3.)).unwrap();
    mesh.set_load(4, Vec3::new(-4., 2., 1.)).unwrap();
    mesh.set_velocity(3, Vec3::Y).unwrap();
    mesh.set_velocity(4, -Vec3::X).unwrap();
    // The unit normal is (3/5, 0, 4/5). Node 4 extrapolates outside
    // the triangle. Reversing the winding reverses the signed offset.
    for reversed in [false, true] {
        let mut trial = mesh.clone();
        let mut links = [link(4, [-0.5, 1.25], -0.625), link(3, [0.25, 0.5], 1.25)];
        if reversed {
            for l in &mut links {
                l.face.swap(1, 2);
                l.area.swap(0, 1);
                l.offset = -l.offset;
            }
        }
        let (count, forces) = trial.solve_static_faces(&links, 100, TOL).unwrap();
        assert_eq!(count, 1);
        assert_eq!(forces.len(), 2);
        close(forces[0], Vec3::new(4., -2., 11.));
        close(forces[1], Vec3::new(-1., -2., 5.));
        close(
            trial.node(4).unwrap().position,
            Vec3::new(-3.375, -2., 3.75),
        );
        close(trial.node(3).unwrap().position, Vec3::new(0.75, -0.5, 3.));
        for (l, force) in links.iter().zip(forces) {
            let n = trial.node(l.node).unwrap();
            close(force + n.load + trial.gravity * n.mass, Vec3::ZERO);
            assert_eq!(n.velocity, Vec3::ZERO);
            assert_eq!(n.reference, mesh.node(l.node).unwrap().reference);
        }
        assert_eq!(trial.time(), mesh.time());
        for (id, p) in supports.into_iter().enumerate() {
            assert_eq!(trial.node(id).unwrap().position, p);
        }
    }
}

#[test]
fn offset_reaction_accounts_for_the_face_normal_derivative() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node(Vec3::X, true).unwrap();
    mesh.add_node_with_mass(Vec3::Y, false, 1.).unwrap();
    mesh.add_node(Vec3::new(0.25, 0.75, 0.25), true).unwrap();
    mesh.set_load(2, Vec3::new(1., 3., 1.)).unwrap();
    mesh.set_velocity(2, Vec3::X).unwrap();
    let links = [link(3, [0.25, 0.5], 0.25)];
    let before = mesh.clone();
    assert!(mesh.solve_static_faces(&links, 1, TOL).is_err());
    unchanged(&mesh, &before);
    let (count, forces) = mesh.solve_static_faces(&links, 100, TOL).unwrap();
    assert!(count > 1);
    close(mesh.node(2).unwrap().position, Vec3::Y * 1.5);
    // At equilibrium dn/dCz = -2/3 Y, so the load on the free corner C
    // is balanced by -F/2 + (Fy/6) Z, with F the force on the fixed probe.
    close(forces[0], Vec3::new(2., 6., 4.));
    close(
        mesh.node(2).unwrap().load - forces[0] * 0.5 + Vec3::Z * (forces[0].y / 6.),
        Vec3::ZERO,
    );
}

#[test]
fn collapse_during_a_correction_rolls_back_and_allows_retry() {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        mesh.add_node(p, p != Vec3::Z).unwrap();
    }
    mesh.add_bar(0, 3, 1., 4., 16., 0.).unwrap();
    mesh.set_velocity(3, -Vec3::Z).unwrap();
    let before = mesh.clone();
    assert!(mesh
        .solve_static_faces(&[link(3, [0.; 2], 0.)], 100, TOL)
        .is_err());
    unchanged(&mesh, &before);
    let (_, forces) = mesh
        .solve_static_faces(&[link(3, [0.; 2], 1.125)], 100, TOL)
        .unwrap();
    close(mesh.node(3).unwrap().position, Vec3::Z * 1.125);
    close(forces[0], Vec3::Z * 2.);
    assert!((mesh.bar_state(0).unwrap().force - 2.).abs() < TOL);
}

#[test]
fn malformed_and_degenerate_faces_preserve_the_mesh() {
    let mut mesh = Mesh::default();
    for p in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z, Vec3::X * 2.] {
        mesh.add_node_with_mass(p, p != Vec3::Z, 1.).unwrap();
    }
    mesh.set_velocity(3, Vec3::X).unwrap();
    mesh.set_load(3, -Vec3::Y).unwrap();
    let before = mesh.clone();
    let valid = || link(3, [0.25, 0.25], 0.);
    for face in [[0, 1, 4], [0, 1, 1], [0, 1, 3], [0, 1, usize::MAX]] {
        let bad = FaceLink { face, ..valid() };
        assert!(mesh.solve_static_faces(&[bad], 100, TOL).is_err());
        unchanged(&mesh, &before);
    }
    for bad in [
        link(5, [0.; 2], 0.),
        link(3, [f64::NAN, 0.], 0.),
        link(3, [0., f64::INFINITY], 0.),
        link(3, [0.; 2], f64::NEG_INFINITY),
    ] {
        assert!(mesh.solve_static_faces(&[bad], 100, TOL).is_err());
        unchanged(&mesh, &before);
    }
    assert!(mesh
        .solve_static_faces(&[valid(), valid()], 100, TOL)
        .is_err());
    unchanged(&mesh, &before);
    for (budget, tol) in [(0, TOL), (100, 0.), (100, f64::NAN)] {
        assert!(mesh.solve_static_faces(&[valid()], budget, tol).is_err());
        unchanged(&mesh, &before);
    }
}
