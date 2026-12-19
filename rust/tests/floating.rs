//! World-frame momentum checks for a floating URDF root.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    urdf::{FloatingState, JointState, Robot},
};

fn initial(n: usize) -> FloatingState {
    FloatingState {
        root: Frame::new(
            Vec3::new(3., -1., 2.),
            Quat::from_axis_angle(Vec3::new(1., -2., 3.), 1.2),
        ),
        linear: Vec3::ZERO,
        angular: Vec3::ZERO,
        joints: JointState {
            position: vec![0.; n],
            velocity: vec![0.; n],
        },
    }
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-8,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn free_fall_leaves_the_gripper_and_other_joints_at_rest() {
    let robot = Robot::parse(include_str!("../../data/robot/r2d2/r2d2.urdf")).unwrap();
    let efforts = vec![0.; robot.joints.len()];
    let mut state = initial(efforts.len());
    state.joints.position[8] = -0.12;
    state.joints.position[9] = 0.3;
    state.joints.position[11] = 0.2;
    let q = state.joints.position.clone();
    let start = state.root;
    let launch = Vec3::new(-0.5, 2., 1.);
    state.linear = launch;
    let gravity = Vec3::new(0., -9.81, 0.);
    let dt = 0.01;
    for k in 1..=25 {
        state = robot.step_floating(&state, &efforts, gravity, dt).unwrap();
        let t = k as f64 * dt;
        near(state.linear, launch + gravity * t);
        // Sum the endpoint velocities used in the semi-implicit update.
        near(
            state.root.position,
            start.position + launch * t + gravity * (0.5 * t * (t + dt)),
        );
        near(state.angular, Vec3::ZERO);
        near(
            state.root.rotation.rotate(Vec3::X),
            start.rotation.rotate(Vec3::X),
        );
        for (i, &angle) in q.iter().enumerate() {
            assert!((state.joints.position[i] - angle).abs() < 1e-8);
            assert!(state.joints.velocity[i].abs() < 1e-8);
        }
    }
}

fn pair(joint: &str) -> Robot {
    Robot::parse(&format!(
        r#"
    <robot name="pair">
        <link name="base"><inertial><mass value="2"/>
        <inertia ixx="2" iyy="2" izz="2" ixy="0" ixz="0" iyz="0"/></inertial></link>
        <link name="payload"><inertial><mass value="1"/>
        <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
        {joint}
    </robot>"#
    ))
    .unwrap()
}

#[test]
fn offset_slider_impulse_generates_both_translation_and_rotation() {
    let robot = pair(
        r#"<joint name="slide" type="prismatic">
        <parent link="base"/><child link="payload"/>
        <origin xyz="0 1 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="3" velocity="5"/>
    </joint>"#,
    );
    let start = initial(1);
    let x = start.root.rotation.rotate(Vec3::X);
    let y = start.root.rotation.rotate(Vec3::Y);
    let z = start.root.rotation.rotate(Vec3::Z);
    let state = robot
        .step_floating(&start, &[10.], Vec3::ZERO, 0.1)
        .unwrap();
    // 0.3 N s produces 0.3 m/s at the payload. The base takes the
    // opposite impulse plus a moment about Z shared by both inertias.
    near(state.linear, -0.15 * x);
    near(state.angular, 0.1 * z);
    near(
        state.root.position,
        start.root.position + state.linear * 0.1,
    );
    // Evaluate momentum at the configuration used for this impulse.
    let payload = state.linear + state.angular.cross(y) + state.joints.velocity[0] * x;
    near(2. * state.linear + payload, Vec3::ZERO);
    near(3. * state.angular + y.cross(payload), Vec3::ZERO);
    assert!((state.joints.position[0] - 0.055).abs() < 1e-9);
}

#[test]
fn reaction_wheel_speed_limit_preserves_total_angular_momentum() {
    let robot = pair(
        r#"<joint name="wheel" type="continuous">
        <parent link="base"/><child link="payload"/><axis xyz="0 0 1"/>
        <limit effort="4" velocity="1"/><dynamics friction="1"/>
    </joint>"#,
    );
    let mut state = initial(1);
    let start = state.root;
    let axis = start.rotation.rotate(Vec3::Z);
    // Reduced inertia 2/3, net torque 3, relative speed increment 0.45.
    for expected in [0.45, 0.9, 1., 1.] {
        state = robot.step_floating(&state, &[4.], Vec3::ZERO, 0.1).unwrap();
        assert!((state.joints.velocity[0] - expected).abs() < 1e-9);
        near(state.angular * 3. + axis * expected, Vec3::ZERO);
        near(state.linear, Vec3::ZERO);
        near(state.root.position, start.position);
        let rotation =
            start.rotation * Quat::from_axis_angle(Vec3::Z, -state.joints.position[0] / 3.);
        near(
            state.root.rotation.rotate(Vec3::X),
            rotation.rotate(Vec3::X),
        );
    }
}

#[test]
fn spinning_link_reports_velocity_at_the_root_origin() {
    let robot = Robot::parse(
        r#"
    <robot name="offset">
      <link name="body"><inertial><origin xyz="0.5 0 0"/><mass value="2"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link>
    </robot>"#,
    )
    .unwrap();
    let mut state = initial(0);
    let x = state.root.rotation.rotate(Vec3::X);
    let y = state.root.rotation.rotate(Vec3::Y);
    state.angular = state.root.rotation.rotate(2. * Vec3::Z);
    state.linear = -y;
    // The center of mass is stationary. The root origin is on a circle of
    // radius 0.5 m and accelerates at 2 m/s² toward the center.
    let dt = 0.01;
    let next = robot.step_floating(&state, &[], Vec3::ZERO, dt).unwrap();
    near(next.angular, state.angular);
    near(next.linear, -y + 2. * dt * x);
    near(next.root.position, state.root.position + dt * next.linear);
}
