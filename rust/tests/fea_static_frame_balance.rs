//! Static reaction forces on XYZ nodes restrained along selected frame axes.
use chrono_rs::{
    fea::Mesh,
    math::{Frame, Quat, Vec3},
    truss::FrameLink,
};

const TOL: f64 = 1e-11;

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
fn full_restraint_carries_point_weight_and_applied_load_in_world_coordinates() {
    let mut mesh = Mesh::default();
    mesh.add_node_with_mass(Vec3::X, false, 3.).unwrap();
    mesh.step(0.125).unwrap();
    mesh.gravity = -Vec3::Z * 4.;
    mesh.set_load(0, Vec3::new(1., -5., 2.)).unwrap();
    mesh.set_velocity(0, Vec3::Y).unwrap();
    let target = Vec3::new(-2., 3., 0.5);
    let links = [FrameLink {
        node: 0,
        frame: Frame::new(target, Quat::new(0.5, 0.5, 0.5, 0.5)),
        axes: [true; 3],
    }];
    let (count, forces) = mesh.solve_static_frames(&links, 100, TOL).unwrap();
    assert_eq!(count, 1);
    assert_eq!(forces.len(), 1);
    close(forces[0], Vec3::new(-1., 5., 10.));
    let node = mesh.node(0).unwrap();
    close(node.position, target);
    close(forces[0] + node.load + mesh.gravity * node.mass, Vec3::ZERO);
    assert_eq!(node.velocity, Vec3::ZERO);
    assert_eq!(node.reference, Vec3::X);
    assert_eq!(mesh.time(), 0.125);
}

#[test]
fn rotated_plane_and_slider_react_only_along_their_locked_axes() {
    // A raw quaternion (2,0,0,1) gives these axes after normalization.
    let x = Vec3::new(0.6, 0.8, 0.);
    let y = Vec3::new(-0.8, 0.6, 0.);
    let z = Vec3::Z;
    let a = Vec3::new(2., -1., 0.5);
    let mut mesh = Mesh::default();
    for p in [a, a + y - z] {
        mesh.add_node(p, true).unwrap();
    }
    for p in [a + y, a + x] {
        mesh.add_node(p, false).unwrap();
    }
    for (base, tip) in [(0, 2), (1, 2), (0, 3)] {
        mesh.add_bar(base, tip, 1., 2., 16., 0.).unwrap();
    }
    // The two bars in the YZ plane both extend from 1 to L. At the
    // intended tip displacement (Y+Z)/8 their vectors sum to 1.25(Y+Z).
    let length = (1.125_f64.powi(2) + 0.125_f64.powi(2)).sqrt();
    let plane_load = (y + z) * (1.25 * 16. * (length - 1.) / length);
    mesh.set_load(2, x * 5. + plane_load).unwrap();
    mesh.set_load(3, x * 2. + y * 5. - z * 3.).unwrap();
    mesh.set_velocity(2, Vec3::Z).unwrap();
    // Start the slider off its line. Its free X coordinate is determined
    // by the axial bar, independently of the attachment origin along X.
    mesh.set_position(3, a + x + (y + z) * 0.25).unwrap();
    let frame = |position| Frame {
        position,
        rotation: Quat::new(2., 0., 0., 1.),
    };
    let links = [
        FrameLink {
            node: 3,
            frame: frame(a - x),
            axes: [false, true, true],
        },
        FrameLink {
            node: 2,
            frame: frame(a),
            axes: [true, false, false],
        },
    ];
    let before = mesh.clone();
    assert!(mesh.solve_static_frames(&links, 1, TOL).is_err());
    unchanged(&mesh, &before);
    let (count, forces) = mesh.solve_static_frames(&links, 100, TOL).unwrap();
    assert!(count > 1);
    assert_eq!(forces.len(), 2);
    close(forces[0], -y * 5. + z * 3.);
    close(forces[1], -x * 5.);
    close(mesh.node(3).unwrap().position, a + x * 1.125);
    close(mesh.node(2).unwrap().position, a + y + (y + z) * 0.125);
    assert_eq!(mesh.node(2).unwrap().velocity, Vec3::ZERO);
    assert!((mesh.bar_state(2).unwrap().force - 2.).abs() < TOL);
    for id in [0, 1] {
        assert!((mesh.bar_state(id).unwrap().length - length).abs() < TOL);
    }
}

#[test]
fn invalid_frames_and_duplicate_nodes_roll_back_even_for_disjoint_axes() {
    let mut mesh = Mesh::default();
    mesh.add_node(Vec3::ZERO, true).unwrap();
    mesh.add_node_with_mass(Vec3::X, false, 2.).unwrap();
    mesh.set_velocity(1, Vec3::Y).unwrap();
    // The unloaded state would already be balanced if a bad link were ignored.
    let before = mesh.clone();
    let link = |node, frame, axes| FrameLink { node, frame, axes };
    let all = [true; 3];
    let origin = Frame::IDENTITY;
    for bad in [
        link(0, origin, all),
        link(usize::MAX, origin, all),
        link(1, origin, [false; 3]),
        link(
            1,
            Frame::new(Vec3::new(0., f64::NAN, 0.), Quat::IDENTITY),
            all,
        ),
    ] {
        assert!(mesh.solve_static_frames(&[bad], 100, TOL).is_err());
        unchanged(&mesh, &before);
    }
    for rotation in [
        Quat::new(0., 0., 0., 0.),
        Quat::new(f64::MIN_POSITIVE / 2., 0., 0., 0.),
        Quat::new(1., f64::INFINITY, 0., 0.),
        Quat::new(1., 0., 0., f64::NAN),
    ] {
        let bad = link(1, Frame { rotation, ..origin }, all);
        assert!(mesh.solve_static_frames(&[bad], 100, TOL).is_err());
        unchanged(&mesh, &before);
    }
    let split = [
        link(1, origin, [true, false, false]),
        link(1, origin, [false, true, true]),
    ];
    assert!(mesh.solve_static_frames(&split, 100, TOL).is_err());
    unchanged(&mesh, &before);
    let links = [link(1, origin, all)];
    for (budget, tol) in [(0, TOL), (100, 0.), (100, f64::NAN)] {
        assert!(mesh.solve_static_frames(&links, budget, tol).is_err());
        unchanged(&mesh, &before);
    }
    mesh.set_load(1, Vec3::Z).unwrap();
    let (_, forces) = mesh.solve_static_frames(&links, 100, TOL).unwrap();
    close(forces[0], -Vec3::Z);
    close(mesh.node(1).unwrap().position, Vec3::ZERO);
}
