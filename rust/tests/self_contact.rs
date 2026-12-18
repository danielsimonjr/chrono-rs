//! Analytical self-contact checks for a sliding mass and a friction brake.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    urdf::{FloatingState, Ground, JointState, Robot, SelfContact},
};

fn pair(kind: &str, offset: f64) -> Robot {
    Robot::parse(&format!(r#"
    <robot name="pair">
      <link name="base">
        <inertial><mass value="2"/><inertia ixx="2" iyy="2" izz="2" ixy="0" ixz="0" iyz="0"/></inertial>
        <collision><geometry><sphere radius="0.6"/></geometry></collision>
      </link>
      <link name="payload">
        <inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
        <collision><origin xyz="{offset} 0 0"/><geometry><sphere radius="0.4"/></geometry></collision>
      </link>
      <joint name="drive" type="{kind}">
        <parent link="base"/><child link="payload"/><axis xyz="0 0 1"/>
        <limit lower="-2" upper="2" velocity="10" effort="2"/>
      </joint>
    </robot>"#)).unwrap()
}

fn contact() -> SelfContact {
    SelfContact {
        pairs: vec![(0, 1)],
        stiffness: 1000.,
        damping: 20.,
        friction: 0.5,
        slip_speed: 0.1,
    }
}

fn state(q: f64, qd: f64) -> FloatingState {
    FloatingState {
        root: Frame::new(
            Vec3::new(-3., 1., 2.),
            Quat::from_axis_angle(Vec3::new(2., 1., -1.), 1.3),
        ),
        linear: Vec3::ZERO,
        angular: Vec3::ZERO,
        joints: JointState {
            position: vec![q],
            velocity: vec![qd],
        },
    }
}

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-8, "{actual} vs {expected}");
}

#[test]
fn spring_and_damper_are_unilateral_and_independent_of_pair_order() {
    let robot = pair("prismatic", 0.);
    assert!(robot.self_pairs().unwrap().is_empty());
    let root = state(0., 0.).root;
    for ids in [(0, 1), (1, 0)] {
        let config = SelfContact {
            pairs: vec![ids],
            ..contact()
        };
        for (position, speed, force) in [
            (0.99, -0.2, 14.),
            (0.99, 0.2, 6.),
            (0.99, 1., 0.),
            (-0.99, 0.2, -14.),
            (1.01, -1., 0.),
        ] {
            let loads = robot
                .self_loads(root, &[position], &[speed], &config)
                .unwrap();
            assert_eq!(loads.effort.len(), 1);
            near(loads.effort[0], force);
            near(loads.max_depth, (1. - position.abs()).max(0.));
            if force != 0. {
                assert_eq!(loads.contacts, 1);
            }
        }
    }
}

#[test]
fn contact_bypasses_motor_saturation_and_conserves_linear_momentum() {
    let robot = pair("prismatic", 0.);
    let start = state(0.99, 0.);
    let dt = 0.01;
    // The actuator can only oppose 2 N of the 10 N contact force.
    let fixed = robot
        .step_self(
            start.root,
            &start.joints,
            &[-100.],
            Vec3::ZERO,
            dt,
            &contact(),
        )
        .unwrap();
    near(fixed.velocity[0], 8. * dt);
    near(fixed.position[0], 0.99 + 8. * dt * dt);
    let free = robot
        .step_contacts(&start, &[-100.], Vec3::ZERO, dt, None, &contact())
        .unwrap();
    let axis = start.root.rotation.rotate(Vec3::Z);
    near((free.linear + axis * (4. * dt)).norm(), 0.);
    near(free.angular.norm(), 0.);
    near(free.joints.velocity[0], 12. * dt);
    let payload = free.linear + axis * free.joints.velocity[0];
    near((2. * free.linear + payload).norm(), 0.);
}

#[test]
fn ground_and_internal_forces_are_applied_in_the_same_step() {
    let robot = pair("prismatic", 0.);
    let mut start = state(0.99, 0.);
    start.root = Frame::new(0.59 * Vec3::Z, Quat::IDENTITY);
    let ground = Ground {
        height: 0.,
        stiffness: 1000.,
        damping: 20.,
        friction: 0.5,
        slip_speed: 0.1,
    };
    let next = robot
        .step_contacts(&start, &[0.], Vec3::ZERO, 0.01, Some(ground), &contact())
        .unwrap();
    // The base sees +10 N from the plane and -10 N from the payload.
    near(next.linear.norm(), 0.);
    near(next.angular.norm(), 0.);
    near(next.joints.velocity[0], 0.1);
    near(next.joints.position[0], 0.991);
}

#[test]
fn friction_brake_uses_the_common_contact_point_and_conserves_angular_momentum() {
    let robot = pair("continuous", 0.99);
    // At zero joint angle the facing surfaces are at x=0.6 and x=0.59.
    // A shared moment arm gives slip speed r*ω and torque r*F.
    let r = 0.595;
    for omega in [0.1_f64, -0.4] {
        let start = state(0.7, omega);
        let torque = -r * 5. * (r * omega / 0.1).clamp(-1., 1.);
        let loads = robot
            .self_loads(start.root, &[0.7], &[omega], &contact())
            .unwrap();
        near(loads.effort[0], torque);
        let dt = 0.01;
        let next = robot
            .step_contacts(&start, &[0.], Vec3::ZERO, dt, None, &contact())
            .unwrap();
        let axis = start.root.rotation.rotate(Vec3::Z);
        near((next.angular + axis * (torque * dt / 2.)).norm(), 0.);
        near(next.joints.velocity[0], omega + 1.5 * dt * torque);
        near(
            (3. * next.angular + axis * (next.joints.velocity[0] - omega)).norm(),
            0.,
        );
        near(next.linear.norm(), 0.);
    }
}

#[test]
fn selecting_sibling_pairs_changes_only_their_relative_joint_efforts() {
    let robot = Robot::parse(
        r#"
    <robot name="train">
      <link name="guide"/>
      <link name="left"><collision><geometry><sphere radius="0.5"/></geometry></collision></link>
      <link name="middle"><collision><geometry><sphere radius="0.5"/></geometry></collision></link>
      <link name="right"><collision><geometry><sphere radius="0.5"/></geometry></collision></link>
      <joint name="a" type="prismatic">
        <parent link="guide"/><child link="left"/><axis xyz="1 0 0"/>
        <limit lower="-2" upper="2" velocity="10" effort="2"/>
      </joint>
      <joint name="b" type="prismatic">
        <parent link="guide"/><child link="middle"/><axis xyz="1 0 0"/>
        <limit lower="-2" upper="2" velocity="10" effort="2"/>
      </joint>
      <joint name="c" type="prismatic">
        <parent link="guide"/><child link="right"/><axis xyz="1 0 0"/>
        <limit lower="-2" upper="2" velocity="10" effort="2"/>
      </joint>
    </robot>"#,
    )
    .unwrap();
    let root = state(0., 0.).root;
    assert_eq!(robot.self_pairs().unwrap(), vec![(1, 2), (1, 3), (2, 3)]);
    for (pairs, expected) in [
        (vec![(1, 2)], [-10., 10., 0.]),
        (vec![(3, 2)], [0., -20., 20.]),
        (vec![(1, 2), (3, 2)], [-10., -10., 20.]),
    ] {
        let config = SelfContact { pairs, ..contact() };
        let loads = robot
            .self_loads(root, &[-0.99, 0., 0.98], &[0.; 3], &config)
            .unwrap();
        assert_eq!(loads.contacts, config.pairs.len());
        assert_eq!(loads.effort.len(), 3);
        for (actual, target) in loads.effort.iter().zip(expected) {
            near(*actual, target);
        }
    }
}
