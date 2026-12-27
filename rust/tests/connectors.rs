//! Rear chassis connectors in the vehicle reference frames.
use chrono_rs::{
    chassis::{Chassis, ChassisSpec, ConnectorSpec},
    joints::{Joint, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::{BbContactSettings, Body, System},
    steering::{set_steering, steering_state},
};

const FRONT: &str = include_str!("../../data/vehicle/mtv/chassis/FMTV_Chassis.json");
const REAR: &str = include_str!("../../data/vehicle/mtv/chassis/MTV_RearChassis.json");
const TORSION: &str = include_str!("../../data/vehicle/mtv/chassis/MTV_ChassisConnector.json");
const TRAILER: &str = include_str!("../../data/vehicle/ultra_tow/UT_Chassis.json");
const HITCH: &str = include_str!("../../data/vehicle/ultra_tow/UT_Hitch.json");
const UTV: &str = include_str!("../../data/vehicle/utv_trailer/UTV_TrailerChassis.json");
const UTV_HITCH: &str = include_str!("../../data/vehicle/utv_trailer/UTV_TrailerHitch.json");
const FIFTH: &str =
    r#"{"Type":"ChassisConnector","Template":"ChassisConnectorFifthWheel","Name":"Fifth wheel"}"#;

const ACV: [&str; 3] = [
    include_str!("../../data/vehicle/articulated_chassis/ACV_FrontChassis.json"),
    include_str!("../../data/vehicle/articulated_chassis/ACV_RearChassis.json"),
    include_str!("../../data/vehicle/articulated_chassis/ACV_Connector.json"),
];

fn scene(fixed: bool) -> (System, Chassis, Frame) {
    let mut world = System::new(Vec3::ZERO);
    let pose = Frame::new(
        Vec3::new(3., 4., -1.),
        Quat::from_axis_angle(Vec3::Z, 0.73) * Quat::from_axis_angle(Vec3::Y, -0.28),
    );
    let parent = ChassisSpec::from_json(FRONT)
        .unwrap()
        .install(&mut world, pose, if fixed { 0. } else { 5. }, fixed)
        .unwrap();
    (world, parent, pose)
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-7, "{a:?} vs {b:?}");
}

#[test]
fn hitches_match_point_velocities_and_reference_axes_on_a_moving_parent() {
    for (text, fixture, offset) in [
        (TRAILER, HITCH, Vec3::new(1.66, 0., -0.12)),
        (UTV, UTV_HITCH, Vec3::new(2., 0., 0.05)),
    ] {
        let (mut world, parent, pose) = scene(false);
        let spin = Vec3::new(1., -0.5, 2.);
        world.body_mut(parent.body).unwrap().angular_velocity = spin;
        let connected = ChassisSpec::from_json(text)
            .unwrap()
            .attach(
                &mut world,
                &parent,
                ConnectorSpec::from_json(fixture).unwrap(),
            )
            .unwrap();
        assert!(connected.actuator.is_none());
        let child = connected.chassis;
        let base = world.body(parent.body).unwrap();
        let rear = world.body(child.body).unwrap();
        let ball = pose.transform_point(Vec3::new(-1.85, 0., 0.45));
        let reference = child.reference_frame(&world).unwrap();
        near(reference.transform_point(offset), ball);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            near(reference.rotation.rotate(axis), pose.rotation.rotate(axis));
        }
        near(rear.angular_velocity, spin);
        near(
            rear.velocity,
            base.velocity + spin.cross(rear.position - base.position),
        );
        near(
            rear.point_velocity(child.front.unwrap()),
            base.point_velocity(parent.rear),
        );
        let Joint::Anchored {
            a,
            b,
            local_a,
            local_b,
            rotation: Rotation::LockSpherical { .. },
        } = world.joints[connected.joint]
        else {
            panic!("expected spherical hitch")
        };
        near(world.body(a).unwrap().point_to_world(local_a), ball);
        near(world.body(b).unwrap().point_to_world(local_b), ball);
    }
}

#[test]
fn mtv_roll_acceleration_includes_the_hinge_offset_and_viscous_torque() {
    for (angle, rate) in [(0.12, 0.), (0., -0.4)] {
        let (mut world, parent, pose) = scene(true);
        let connected = ChassisSpec::from_json(REAR)
            .unwrap()
            .attach(
                &mut world,
                &parent,
                ConnectorSpec::from_json(TORSION).unwrap(),
            )
            .unwrap();
        assert!(connected.actuator.is_none());
        let axis = pose.rotation.rotate(Vec3::X);
        let pivot = pose.transform_point(Vec3::new(-1.85, 0., 0.45));
        let child = connected.chassis;
        let rear = world.body_mut(child.body).unwrap();
        near(
            rear.position,
            pose.transform_point(Vec3::new(-3.4919, 0., 0.8404)),
        );
        let turn = Quat::from_axis_angle(axis, angle);
        let arm = turn.rotate(rear.position - pivot);
        rear.position = pivot + arm;
        rear.orientation = turn * rear.orientation;
        rear.angular_velocity = rate * axis;
        rear.velocity = rear.angular_velocity.cross(arm);
        near(rear.point_to_world(child.front.unwrap()), pivot);
        // The connector axis is reference X, not principal X. The MTV
        // inertia tensor has an XZ product and its COM is above the pivot.
        let moment = 2861. + 3338.33 * (0.8404_f64 - 0.45).powi(2);
        let dt = 0.01;
        let expected = rate - dt * (7085. * angle + 70.85 * rate) / moment;
        world.step(dt).unwrap();
        let rear = world.body(child.body).unwrap();
        near(rear.angular_velocity, expected * axis);
        near(rear.velocity, expected * axis.cross(arm));
    }
}

#[test]
fn fifth_wheel_uses_front_vertical_and_trailer_lateral_axes() {
    let (mut world, parent, pose) = scene(true);
    let connected = ChassisSpec::from_json(UTV)
        .unwrap()
        .attach(
            &mut world,
            &parent,
            ConnectorSpec::from_json(FIFTH).unwrap(),
        )
        .unwrap();
    assert!(connected.actuator.is_none());
    let Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation: Rotation::Universal { axis_a, axis_b },
    } = world.joints[connected.joint]
    else {
        panic!("expected fifth wheel universal joint")
    };
    assert_eq!((a, b), (parent.body, connected.chassis.body));
    let front = world.body(a).unwrap();
    let rear = world.body(b).unwrap();
    near(
        front.direction_to_world(axis_a),
        pose.rotation.rotate(Vec3::Z),
    );
    near(
        rear.direction_to_world(axis_b),
        pose.rotation.rotate(Vec3::Y),
    );
    near(front.point_to_world(local_a), rear.point_to_world(local_b));
    // A pure roll torque has no component along either permitted axis.
    world
        .body_mut(b)
        .unwrap()
        .apply_torque(40. * pose.rotation.rotate(Vec3::X));
    world.step(0.01).unwrap();
    let trailer = world.body(b).unwrap();
    near(trailer.angular_velocity, Vec3::ZERO);
    near(trailer.velocity, Vec3::ZERO);
}

#[test]
fn bad_connectors_and_invalid_attachments_leave_world_unchanged() {
    for bad in [
        TORSION.replace("7085", "-1"),
        TORSION.replace("Torsional Stiffness", "Unknown"),
        HITCH.replace("ChassisConnectorHitch", "ChassisConnectorUnknown"),
        HITCH.replace("\"ChassisConnector\"", "\"Chassis\""),
        format!("{FIFTH} invalid"),
    ] {
        assert!(ConnectorSpec::from_json(&bad).is_none(), "{bad}");
    }
    let (mut world, parent, _) = scene(false);
    let saved = world.checkpoint().unwrap();
    let valid = ChassisSpec::from_json(REAR).unwrap();
    let primary = ChassisSpec::from_json(FRONT).unwrap();
    for (child, base) in [
        (primary, parent),
        (
            ChassisSpec {
                has_contact: true,
                ..valid.clone()
            },
            parent,
        ),
        (
            valid.clone(),
            Chassis {
                body: usize::MAX,
                ..parent
            },
        ),
        (
            valid,
            Chassis {
                rear: Vec3::X * f64::NAN,
                ..parent
            },
        ),
    ] {
        assert!(child
            .attach(&mut world, &base, ConnectorSpec::from_json(HITCH).unwrap())
            .is_none());
        assert_eq!(world.checkpoint().unwrap(), saved);
    }
}

/// The bounds of the articulated connector: angle (rad), position (m), quaternion, velocity (m/s), angular velocity
/// (rad/s); measured, native and Wasm: [8.9e-12, 9.2e-12, 3.6e-12, 9.0e-9, 1.0e-8].
const ARTICULATED: [f64; 5] = [5e-11, 5e-11, 2e-11, 5e-8, 5e-8];

/// `ChassisConnectorArticulated` against connector-articulated.csv (src/tests/rust/connector-articulated.sh):
/// GetMaxSteeringAngle, then the motor of Initialize between two chassis for 1000 steps of 1 ms, with the front chassis
/// fixed and free. By default a step turns the rear chassis by the input that it has. The residual of the compiled motor holds
/// the angle of the last Update (ChLinkMotorRotationAngle::Update), so that a step without contacts turns it by the input of
/// the step before: `set_stale_residual` does the same, and without it the port gets every input one step late.
#[test]
fn an_articulated_connector_follows_the_compiled_one() {
    let mut lines = include_str!("connector-articulated.csv").lines().map(|l| {
        l.split(',')
            .map(|v| v.parse().unwrap())
            .collect::<Vec<f64>>()
    });
    let connector = ConnectorSpec::from_json(ACV[2]).unwrap();
    let ConnectorSpec::Articulated { max_angle } = connector else {
        panic!("{connector:?}")
    };
    assert_eq!(max_angle, lines.next().unwrap()[0]);
    let rows: Vec<_> = lines.collect();
    assert_eq!(rows.len(), 44);
    // The steering input that the reference gives before a step.
    let input = |step: usize| match step {
        0 => 0.,
        n => 0.9 * (4. * 1e-3 * (n as f64 - 1.)).sin().powi(3),
    };
    let mut worst = [0_f64; 5];
    for (variant, lag) in [(0, false), (1, false), (0, true), (1, true)] {
        let given = |step: usize| input(if lag { step } else { step.saturating_sub(1) });
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.joint_solver = Solver::BarzilaiBorwein;
        assert!(world.set_bb_contact_settings(BbContactSettings {
            max_iterations: 1000,
            ..Default::default()
        }));
        let turn = Quat::from_axis_angle(Vec3::Z, 0.73) * Quat::from_axis_angle(Vec3::Y, -0.28);
        let pose = Frame::new(Vec3::new(3., 4., -1.), turn);
        let speed = if variant == 0 { 0. } else { 5. };
        let front = ChassisSpec::from_json(ACV[0])
            .unwrap()
            .install(&mut world, pose, speed, variant == 0)
            .unwrap();
        let connected = ChassisSpec::from_json(ACV[1])
            .unwrap()
            .attach(&mut world, &front, connector)
            .unwrap();
        let actuator = connected.actuator.unwrap();
        let Some(Joint::Drive(drive)) = world.joints.get_mut(actuator) else {
            panic!("no motor")
        };
        assert!(!drive.stale_residual() && drive.set_stale_residual(lag));
        // The compiled rear chassis starts at rest (ChChassis.cpp:294-330).
        let rear = world.body_mut(connected.chassis.body).unwrap();
        (rear.velocity, rear.angular_velocity) = (Vec3::ZERO, Vec3::ZERO);
        if variant == 1 {
            world.body_mut(front.body).unwrap().angular_velocity =
                turn.rotate(Vec3::new(0.2, -0.3, 0.5));
        }
        let mut compare = |world: &System, step: usize| {
            let Some(r) = rows
                .iter()
                .find(|r| r[0] == variant as f64 && r[1] == step as f64)
            else {
                return;
            };
            let state = steering_state(world, actuator).unwrap();
            assert!((input(step) - r[2]).abs() < 1e-15);
            assert_eq!(state.input, given(step));
            let mut check = |k: usize, e: f64| {
                worst[k] = worst[k].max(e);
                assert!(
                    e <= ARTICULATED[k],
                    "variant {variant} step {step} value {k}: {e}"
                );
            };
            check(0, (state.displacement - r[3]).abs());
            for (body, r) in [front.body, connected.chassis.body]
                .into_iter()
                .zip(r[4..].chunks(13))
            {
                let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
                let Body {
                    position,
                    orientation: q,
                    velocity,
                    angular_velocity,
                    ..
                } = world.body(body).unwrap();
                check(1, (*position - v(0)).norm());
                let e = [q.w - r[3], q.x - r[4], q.y - r[5], q.z - r[6]];
                check(2, e.iter().map(|e| e.abs()).fold(0., f64::max));
                check(3, (*velocity - v(7)).norm());
                check(4, (*angular_velocity - v(10)).norm());
            }
        };
        compare(&world, 0);
        for step in 1..=1000 {
            assert!(set_steering(&mut world, actuator, given(step)));
            // A restored system holds the input of the last step too.
            if step == 500 {
                world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
            }
            world.step(1e-3).unwrap();
            compare(&world, step);
        }
        assert!(!set_steering(&mut world, actuator, 1.1));
        assert!(!set_steering(&mut world, actuator, f64::NAN));
    }
    println!("articulated connector, largest errors:");
    worst.iter().for_each(|e| println!("  {e:.1e}"));
    for bad in ["0", "-30", "180", "1e999", "\"30\""] {
        let text = ACV[2].replace("30", bad);
        assert_ne!(text, ACV[2]);
        assert!(ConnectorSpec::from_json(&text).is_none(), "{bad}");
    }
}
