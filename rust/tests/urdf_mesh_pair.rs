//! Swept, oriented triangle pairs in a URDF mechanism.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
    urdf::{Robot, SelfContact, Shape},
};

const PRESS: &str = r#"<robot name="press">
    <link name="frame"/>
    <link name="plate"><collision><geometry><mesh filename="plate.obj"/></geometry></collision></link>
    <link name="tip"><collision>
        <origin xyz="0.125 0 0.09375"/>
        <geometry><mesh filename="tip.obj" scale="0.5 0.5 0.5"/></geometry>
    </collision></link>
    <joint name="tilt" type="continuous"><parent link="frame"/><child link="plate"/>
        <axis xyz="0 1 0"/></joint>
    <joint name="slide" type="prismatic"><parent link="frame"/><child link="tip"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1"/></joint>
</robot>"#;

fn fixture() -> Robot {
    let mut robot = Robot::parse(PRESS).unwrap();
    for (name, text) in [
        ("plate.obj", "v -1 -1 0\nv 1 -1 0\nv 0 1 0\nf 1 2 3"),
        ("tip.obj", "v 0 0 0\nv -0.5 0.5 1\nv 0.5 0.5 1\nf 1 2 3"),
    ] {
        robot
            .attach_mesh(name, &TriangleMesh::from_obj(text).unwrap())
            .unwrap();
    }
    robot
}

fn contact(pair: (usize, usize)) -> SelfContact {
    SelfContact {
        pairs: vec![pair],
        stiffness: 800.,
        damping: 20.,
        friction: 0.4,
        slip_speed: 0.2,
    }
}

#[test]
fn opt_in_requires_valid_link_radius_and_mesh_data() {
    let mut robot = fixture();
    let cfg = contact((1, 2));
    let loads = |r: &Robot| r.self_loads(Frame::IDENTITY, &[0.; 2], &[0.; 2], &cfg);
    assert!(robot.self_pairs_with_meshes().unwrap().is_empty());
    assert!(loads(&robot).is_err());
    assert_eq!(robot.mesh_sweep_radius(1), Some(0.));
    assert_eq!(robot.mesh_sweep_radius(3), None);
    for link in [0, 3, usize::MAX] {
        assert!(robot.set_mesh_sweep_radius(link, 0.125).is_err());
    }
    robot.set_mesh_sweep_radius(1, 0.125).unwrap();
    for radius in [-1., f64::NAN, f64::INFINITY] {
        assert!(robot.set_mesh_sweep_radius(1, radius).is_err());
        assert_eq!(robot.mesh_sweep_radius(1), Some(0.125));
    }
    assert_eq!(robot.self_pairs_with_meshes().unwrap(), [(1, 2)]);
    assert!(robot.self_pairs().unwrap().is_empty());
    assert_eq!(loads(&robot).unwrap().contacts, 1);
    let mut stale = robot.clone();
    let Shape::Mesh { vertices, .. } = &mut stale.links[2].collisions[0].shape else {
        unreachable!()
    };
    vertices[0] = Vec3::Y;
    assert!(stale.self_pairs_with_meshes().unwrap().is_empty());
    assert!(loads(&stale).is_err());
    robot.set_mesh_sweep_radius(1, 0.).unwrap();
    assert!(robot.self_pairs_with_meshes().unwrap().is_empty());
    assert!(loads(&robot).is_err());
    robot.set_mesh_sweep_radius(1, f64::MAX).unwrap();
    robot.set_mesh_sweep_radius(2, f64::MAX).unwrap();
    assert!(loads(&robot).is_err());
}

#[test]
fn split_sweeps_move_the_friction_lever_but_preserve_penetration() {
    let mut robot = fixture();
    let moved = Frame::new(
        Vec3::new(-8., 3., 5.),
        Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.73),
    );
    for (plate, tip) in [(0., 0.125), (0.125, 0.), (0.03125, 0.09375)] {
        robot.set_mesh_sweep_radius(1, plate).unwrap();
        robot.set_mesh_sweep_radius(2, tip).unwrap();
        for pair in [(1, 2), (2, 1)] {
            for root in [Frame::IDENTITY, moved] {
                let out = robot
                    .self_loads(root, &[0.; 2], &[0., 0.5], &contact(pair))
                    .unwrap();
                // 25 N normal, 10 N friction. The force on the lower plate
                // acts at the common midpoint of the two swept witnesses.
                let z = (plate + 0.09375 - tip) / 2.;
                assert_eq!(out.contacts, 1);
                assert!((out.max_depth - 0.03125).abs() < 1e-12);
                assert!((out.effort[0] - (0.125 * 25. + z * 10.)).abs() < 1e-10);
                assert!((out.effort[1] + 10.).abs() < 1e-10);
            }
        }
    }
}

#[test]
fn disjoint_meshes_skip_the_face_product_but_overlaps_obey_the_budget() {
    let mut robot = fixture();
    let vertices = vec![Vec3::ZERO, Vec3::X, Vec3::Y];
    let dense = TriangleMesh::new(vertices, vec![[0, 1, 2]; 4096]).unwrap();
    robot.attach_mesh("plate.obj", &dense).unwrap();
    robot.attach_mesh("tip.obj", &dense).unwrap();
    robot.set_mesh_sweep_radius(2, 0.125).unwrap();
    let loads =
        |robot: &Robot| robot.self_loads(Frame::IDENTITY, &[0.; 2], &[0.; 2], &contact((2, 1)));
    // 2^24 face combinations plus six vertices exceed the shared limit.
    assert!(loads(&robot).unwrap_err().contains("work limit"));
    robot.links[2].collisions[0].origin.position = 3. * Vec3::Z;
    assert_eq!(loads(&robot).unwrap().contacts, 0);
}

#[test]
fn sparse_overlapping_surfaces_preserve_the_single_triangle_load() {
    let mut robot = fixture();
    robot.set_mesh_sweep_radius(2, 0.125).unwrap();
    let loads = |robot: &Robot| {
        robot
            .self_loads(Frame::IDENTITY, &[0.; 2], &[0., 0.5], &contact((2, 1)))
            .unwrap()
    };
    let expected = loads(&robot);
    assert_eq!(expected.contacts, 1);
    for (name, points, stride) in [
        (
            "plate.obj",
            [-Vec3::X - Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y],
            -4.,
        ),
        (
            "tip.obj",
            [
                Vec3::ZERO,
                Vec3::new(-0.5, 0.5, 1.),
                Vec3::new(0.5, 0.5, 1.),
            ],
            8.,
        ),
    ] {
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        for i in 0..4097 {
            let n = vertices.len();
            faces.push([n, n + 1, n + 2]);
            vertices.extend(points.map(|p| p + (stride * i as f64) * Vec3::X));
        }
        robot
            .attach_mesh(name, &TriangleMesh::new(vertices, faces).unwrap())
            .unwrap();
    }
    let actual = loads(&robot);
    assert_eq!(actual.contacts, expected.contacts);
    assert_eq!(actual.effort, expected.effort);
}
