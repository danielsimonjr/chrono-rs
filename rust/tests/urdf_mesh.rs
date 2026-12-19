//! External collision meshes supplied by the caller. No file or URI resolution.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    surface::TriangleMesh,
    urdf::{FloatingState, Ground, JointState, Robot},
};

const PLANE: Ground = Ground {
    height: 0.,
    stiffness: 1000.,
    damping: 10.,
    friction: 0.5,
    slip_speed: 0.1,
};

fn standing(robot: &Robot, height: f64) -> FloatingState {
    FloatingState {
        root: Frame::new(Vec3::new(2., -3., height), Quat::IDENTITY),
        linear: Vec3::ZERO,
        angular: Vec3::ZERO,
        joints: JointState {
            position: vec![0.; robot.joints.len()],
            velocity: vec![0.; robot.joints.len()],
        },
    }
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-7, "{actual} vs {expected}");
}

#[test]
fn same_asset_uses_each_instances_scale_before_local_and_world_rotations() {
    let mut robot = Robot::parse(
        r#"
        <robot name="pair"><link name="root">
          <collision>
            <origin xyz="1 2 1.5" rpy="0 1.5707963267948966 0"/>
            <geometry><mesh filename="tip.obj" scale="2 3 4"/></geometry>
          </collision>
          <collision>
            <origin xyz="2 -1 2.49" rpy="0 1.5707963267948966 0"/>
            <geometry><mesh filename="tip.obj" scale="3 1 2"/></geometry>
          </collision>
        </link></robot>"#,
    )
    .unwrap();
    let mut state = standing(&robot, 0.49);
    state.root.rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    assert_eq!(robot.ground_loads(&state, PLANE).unwrap().contacts, 0);
    // Duplicate the tip across two triangles and leave a lower point unused.
    let tip = Vec3::new(1., 1., 1.);
    let mesh = TriangleMesh::new(
        vec![
            tip,
            Vec3::new(0., 1., 1.),
            Vec3::Z,
            2. * Vec3::Z,
            tip,
            10. * Vec3::X,
        ],
        vec![[0, 1, 2], [4, 2, 3]],
    )
    .unwrap();
    assert_eq!(robot.attach_mesh("tip.obj", &mesh).unwrap(), 4);
    let loads = robot.ground_loads(&state, PLANE).unwrap();
    // The two tips are at world XY offsets (-5,5) and (0,4) from
    // the root, penetrating by 0.01 m and 0.02 m respectively.
    assert_eq!(loads.contacts, 2);
    near(loads.max_depth, 0.02);
    for (actual, expected) in loads.effort.iter().zip([0., 0., 30., 130., 50., 0.]) {
        near(*actual, expected);
    }
}

#[test]
fn box_obj_relative_and_file_uri_collisions_resolve_independently() {
    let mut robot = Robot::parse(include_str!("../../data/urdf/box.urdf")).unwrap();
    let mesh = TriangleMesh::from_obj(include_str!("../../data/urdf/meshes/box.obj")).unwrap();
    let state = standing(&robot, 0.25);
    // The primitive box is clear. Only the two OBJ vertices with z=-0.275938
    // are below the plane, both at x=-2.184622 and opposite y coordinates.
    assert_eq!(robot.ground_loads(&state, PLANE).unwrap().contacts, 0);
    assert!(robot.attach_mesh("meshes/box.obj", &mesh).is_err());
    for (n, name) in [(1, "./meshes/box.obj"), (2, "file://meshes/box.obj")] {
        assert_eq!(robot.attach_mesh(name, &mesh).unwrap(), 32);
        let loads = robot.ground_loads(&state, PLANE).unwrap();
        assert_eq!(loads.contacts, 2 * n);
        near(loads.max_depth, 0.025938);
        let normal = 2. * n as f64 * 25.938;
        near(loads.effort[2], normal);
        near(loads.effort[3], 0.);
        near(loads.effort[4], 2.184622 * normal);
    }
}

#[test]
fn robosimian_sled_adds_support_through_two_fixed_joints() {
    let mut robot = Robot::parse(include_str!("../../data/robot/robosimian/rs.urdf")).unwrap();
    let mesh = TriangleMesh::from_stl(include_bytes!(
        "../../data/robot/robosimian/stl/robosim_sled_coll.stl"
    ))
    .unwrap();
    let state = standing(&robot, 0.28);
    let before = robot.ground_loads(&state, PLANE).unwrap();
    assert_eq!(
        robot
            .attach_mesh("./stl/robosim_sled_coll.stl", &mesh)
            .unwrap(),
        621
    );
    let after = robot.ground_loads(&state, PLANE).unwrap();
    // Independent sum over the 621 distinct binary STL vertices after
    // Rx(3.14159) * (0.21 Z + Rx(1.570796) * vertex) in base coordinates.
    assert_eq!(after.contacts, before.contacts + 68);
    for (i, (&a, &b)) in after.effort.iter().zip(&before.effort).enumerate() {
        let expected = match i {
            2 => 882.5600051126489,
            3 => 0.000137437286,
            _ => 0.,
        };
        near(a - b, expected);
    }
}
