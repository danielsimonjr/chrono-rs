//! Compliant ground forces and their effect on a floating articulated body.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    urdf::{FloatingState, Ground, JointState, Robot},
};

const PLANE: Ground = Ground {
    height: 1.,
    stiffness: 1000.,
    damping: 20.,
    friction: 0.5,
    slip_speed: 0.1,
};

fn at_height(z: f64, n: usize) -> FloatingState {
    FloatingState {
        root: Frame::new(Vec3::new(3., -4., z), Quat::IDENTITY),
        linear: Vec3::ZERO,
        angular: Vec3::ZERO,
        joints: JointState {
            position: vec![0.; n],
            velocity: vec![0.; n],
        },
    }
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

fn check_effort(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (&a, &b) in actual.iter().zip(expected) {
        near(a, b);
    }
}

fn ball() -> Robot {
    Robot::parse(r#"
    <robot name="ball">
      <link name="body">
        <inertial><mass value="2"/><inertia ixx="0.2" iyy="0.2" izz="0.2" ixy="0" ixz="0" iyz="0"/></inertial>
        <collision><geometry><sphere radius="0.5"/></geometry></collision>
      </link>
    </robot>"#).unwrap()
}

#[test]
fn contact_uses_surface_velocity_and_cannot_pull_the_sphere_down() {
    let robot = ball();
    let mut state = at_height(1.49, 0);
    state.linear = Vec3::new(0.3, 0.4, -0.5);
    let loads = robot.ground_loads(&state, PLANE).unwrap();
    assert_eq!(loads.contacts, 1);
    near(loads.max_depth, 0.01);
    // 10 N each from spring and damper. Tangential speed is 0.5 m/s.
    check_effort(&loads.effort, &[-6., -8., 20., -4., 3., 0.]);
    // Rolling cancels the contact velocity, then a slow slip uses the
    // linear part of the friction law.
    state.angular = Vec3::new(-0.8, 0.6, 0.);
    for (vx, fx) in [(0.3, 0.), (0.32, -2.), (0.28, 2.)] {
        state.linear.x = vx;
        let loads = robot.ground_loads(&state, PLANE).unwrap();
        check_effort(&loads.effort, &[fx, 0., 20., 0., -0.5 * fx, 0.]);
    }
    state.linear.z = 1.;
    check_effort(&robot.ground_loads(&state, PLANE).unwrap().effort, &[0.; 6]);
    state.root.position.z = 1.51;
    state.linear.z = -1.;
    let clear = robot.ground_loads(&state, PLANE).unwrap();
    assert_eq!(clear.contacts, 0);
    near(clear.max_depth, 0.);
    check_effort(&clear.effort, &[0.; 6]);
}

#[test]
fn rotated_hinge_transmits_contact_force_and_joint_torque() {
    let robot=Robot::parse(r#"
    <robot name="hinge">
      <link name="base">
        <inertial><mass value="2"/><inertia ixx="2" iyy="2" izz="2" ixy="0" ixz="0" iyz="0"/></inertial>
      </link>
      <link name="arm">
        <inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
        <collision><origin xyz="1 0 0"/><geometry><sphere radius="0.5"/></geometry></collision>
      </link>
      <joint name="hinge" type="continuous">
        <parent link="base"/><child link="arm"/><origin xyz="1 0 0"/><axis xyz="0 1 0"/>
        <limit effort="1" velocity="5"/>
      </joint>
    </robot>"#).unwrap();
    let mut state = at_height(1.49, 1);
    state.root.rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    let plane = Ground {
        friction: 0.,
        ..PLANE
    };
    // The contact is 2 m along world Y from the base and 1 m from
    // the hinge. Rotation about -X adds -0.2 m/s to the normal speed.
    state.joints.velocity[0] = 0.2;
    let loads = robot.ground_loads(&state, plane).unwrap();
    check_effort(&loads.effort, &[0., 0., 14., 28., 0., 0., -14.]);
    state.joints.velocity[0] = 0.;
    let dt = 0.01;
    let next = robot
        .step_ground(&state, &[0.], Vec3::ZERO, dt, plane)
        .unwrap();
    // At rest 10 N acts on the arm. Its COM is at the hinge so its
    // angular acceleration is 10 rad/s², independent of motor limits.
    // Translation and rotation of the base satisfy 3a+α = a+3α = 10.
    near(next.linear.z, 2.5 * dt);
    near(next.angular.x, 2.5 * dt);
    near(next.joints.velocity[0], -7.5 * dt);
}

#[test]
fn dropped_box_settles_on_four_corners_at_the_static_compression() {
    let robot=Robot::parse(r#"
    <robot name="box">
      <link name="body">
        <inertial><mass value="2"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
        <collision><geometry><box size="1 1 1"/></geometry></collision>
      </link>
    </robot>"#).unwrap();
    let mut state = at_height(1.7, 0);
    let mut lowest = state.root.position.z;
    let gravity = -9.81 * Vec3::Z;
    for _ in 0..800 {
        state = robot
            .step_ground(&state, &[], gravity, 0.002, PLANE)
            .unwrap();
        lowest = lowest.min(state.root.position.z);
    }
    let loads = robot.ground_loads(&state, PLANE).unwrap();
    let compression = 2. * 9.81 / (4. * PLANE.stiffness);
    assert!(lowest < 1.5 - 2. * compression);
    assert_eq!(loads.contacts, 4);
    near(loads.max_depth, compression);
    near(state.root.position.z, 1.5 - compression);
    near(state.linear.norm(), 0.);
    near(state.angular.norm(), 0.);
    check_effort(&loads.effort, &[0., 0., 19.62, 0., 0., 0.]);
}

#[test]
fn reject_invalid_material_even_in_free_flight() {
    let robot = ball();
    let state = at_height(10., 0);
    for ground in [
        Ground {
            height: f64::NAN,
            ..PLANE
        },
        Ground {
            stiffness: -1.,
            ..PLANE
        },
        Ground {
            damping: -1.,
            ..PLANE
        },
        Ground {
            friction: -1.,
            ..PLANE
        },
        Ground {
            slip_speed: 0.,
            ..PLANE
        },
    ] {
        assert!(robot.ground_loads(&state, ground).is_err());
        assert!(robot
            .step_ground(&state, &[], Vec3::ZERO, 0.01, ground)
            .is_err());
    }
}
