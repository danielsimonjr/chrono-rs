//! Rear chassis connectors in the vehicle reference frames.
use chrono_rs::{
    chassis::{Chassis, ChassisSpec, ConnectorSpec},
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::System,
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
