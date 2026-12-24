//! Integration checks against Chrono's URDF fixtures, including inertial
//! frames, arbitrary root poses, branching chains and XML joint indexing.

use chrono_rs::{
    math::{Frame, Quat, Vec3},
    urdf::{Kind, Robot},
};
use std::f64::consts::FRAC_PI_2;

const BOXES: &str = include_str!("../../data/urdf/box.urdf");
const R2D2: &str = include_str!("../../data/robot/r2d2/r2d2.urdf");
const ROBOSIMIAN: &str = include_str!("../../data/robot/robosimian/rs.urdf");

fn link(robot: &Robot, name: &str) -> usize {
    robot.links.iter().position(|l| l.name == name).unwrap()
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn fixed_boxes_follow_root_and_rotate_principal_inertia() {
    let robot = Robot::parse(BOXES).unwrap();
    assert_eq!((robot.links.len(), robot.joints.len()), (4, 3));
    assert!(robot.links[robot.root].inertial.is_none());
    let root = Frame::new(
        Vec3::new(1., -2., 3.),
        Quat::from_axis_angle(Vec3::Z, FRAC_PI_2),
    );
    let poses = robot.forward(root, &[0.; 3]).unwrap();
    for pose in &poses {
        near(pose.position, root.position);
        near(pose.rotation.rotate(Vec3::X), Vec3::Y);
    }
    let properties = robot.mass_properties(&poses).unwrap();
    assert_eq!(properties.mass, 3.);
    near(properties.com, root.position);
    // All three identical boxes are coincident. The 90° yaw exchanges x and y.
    for (row, axis) in
        properties
            .inertia
            .iter()
            .zip([0.0083 * Vec3::X, 0.0108 * Vec3::Y, 0.0042 * Vec3::Z])
    {
        near(Vec3::new(row[0], row[1], row[2]), 3. * axis);
    }
}

#[test]
fn prismatic_gripper_and_independent_head_swivel() {
    let robot = Robot::parse(R2D2).unwrap();
    assert_eq!((robot.links.len(), robot.joints.len()), (16, 15));
    assert_eq!(robot.joints[8].name, "gripper_extension");
    assert_eq!(robot.joints[8].kind, Kind::Prismatic);
    assert_eq!(robot.joints[8].limits, Some((-0.38, 0.)));
    let mut q = [0.; 15];
    let home = robot.forward(Frame::IDENTITY, &q).unwrap();
    let props = robot.mass_properties(&home).unwrap();
    assert!((props.mass - 57.25).abs() < 1e-10);
    near(
        props.com,
        Vec3::new(0.004696943231441, 0., -0.046263755458515),
    );

    q[8] = -0.1; // No explicit axis in the URDF. The default is positive X.
    q[9] = 0.3;
    q[13] = FRAC_PI_2;
    let poses = robot.forward(Frame::IDENTITY, &q).unwrap();
    near(
        poses[link(&robot, "box")].position,
        Vec3::new(0., 0.1814, 0.4414),
    );
    let tip = link(&robot, "left_tip");
    let point = 0.1 * Vec3::X;
    let arm = 0.1 * Vec3::new(0.3_f64.cos(), 0.3_f64.sin(), 0.);
    near(
        poses[tip].transform_point(point),
        Vec3::new(0.29, 0.01, 0.2) + arm,
    );

    let jac = robot.jacobian(&poses, tip, point).unwrap();
    assert_eq!(jac.len(), q.len());
    for (i, col) in jac.iter().enumerate() {
        let (linear, angular) = match i {
            8 => (Vec3::X, Vec3::ZERO),
            9 => (Vec3::Z.cross(arm), Vec3::Z),
            _ => (Vec3::ZERO, Vec3::ZERO),
        };
        near(Vec3::new(col[0], col[1], col[2]), linear);
        near(Vec3::new(col[3], col[4], col[5]), angular);
    }
}

#[test]
fn robosimian_home_pose_and_composite_inertia() {
    let robot = Robot::parse(ROBOSIMIAN).unwrap();
    assert_eq!((robot.links.len(), robot.joints.len()), (47, 46));
    assert_eq!(robot.links[robot.root].name, "base_link");
    let poses = robot.forward(Frame::IDENTITY, &[0.; 46]).unwrap();
    // Independent homogeneous matrices from the XML origins, using Rz Ry Rx.
    // Keep the source's rounded angles (including 3.14159 for the torso).
    let tip = poses[link(&robot, "limb1_link8")];
    near(
        tip.position,
        Vec3::new(0.339585420717125, -0.382304480967051, -1.09426898551919),
    );
    near(
        tip.rotation.rotate(Vec3::Z),
        Vec3::new(-0.258052925685429, 0.966130781798512, -0.000002566630106),
    );
    // Rotate each inertial tensor, accumulate about the world origin and
    // remove the total parallel-axis shift to obtain these COM values.
    let props = robot.mass_properties(&poses).unwrap();
    assert!((props.mass - 124.018746).abs() < 1e-9);
    near(
        props.com,
        Vec3::new(0.01515698360253, 0.0040042480476, -0.38389002573936),
    );
    let expected = [
        Vec3::new(38.1052453313463, -0.006673968224106, -0.720515767203281),
        Vec3::new(-0.006673968224106, 34.7059504926032, -0.111701400117865),
        Vec3::new(-0.720515767203281, -0.111701400117865, 26.518853069723),
    ];
    for ([x, y, z], reference) in props.inertia.into_iter().zip(expected) {
        near(Vec3::new(x, y, z), reference);
    }
}

#[test]
fn moving_limb_jacobian_matches_world_space_finite_differences() {
    let robot = Robot::parse(ROBOSIMIAN).unwrap();
    let tip = link(&robot, "limb4_link8");
    let point = Vec3::new(0.04, 0.02, -0.07);
    let root = Frame::new(
        Vec3::new(0.1, 0.3, 0.5),
        Quat::from_axis_angle(Vec3::X + Vec3::Z, 0.8),
    );
    let mut q: Vec<_> = robot
        .joints
        .iter()
        .enumerate()
        .map(|(i, joint)| {
            if joint.kind == Kind::Fixed {
                0.
            } else {
                0.5 * (i as f64).sin()
            }
        })
        .collect();
    let poses = robot.forward(root, &q).unwrap();
    let jac = robot.jacobian(&poses, tip, point).unwrap();
    assert_eq!(jac.len(), q.len());
    let h = 1e-5;
    for (i, column) in jac.iter().enumerate() {
        if robot.joints[i].kind == Kind::Fixed {
            assert_eq!(*column, [0.; 6]);
            continue;
        }
        let angle = q[i];
        q[i] = angle + h;
        let plus = robot.forward(root, &q).unwrap()[tip];
        q[i] = angle - h;
        let minus = robot.forward(root, &q).unwrap()[tip];
        q[i] = angle;
        let linear = (plus.transform_point(point) - minus.transform_point(point)) / (2. * h);
        // Left multiplication gives a world-space perturbation. The vector
        // part of the relative quaternion approaches half the rotation vector.
        let delta = plus.rotation * minus.rotation.conjugate();
        let angular = delta.vector() * (delta.w.signum() / h);
        near(Vec3::new(column[0], column[1], column[2]), linear);
        near(Vec3::new(column[3], column[4], column[5]), angular);
    }
}
