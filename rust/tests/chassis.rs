//! Chassis reference frames are distinct from the centroidal principal axes.
use chrono_rs::{
    chassis::ChassisSpec,
    joints::{Joint, Rotation},
    math::{Frame, Quat, Vec3},
    physics::System,
};

const FMTV: &str = include_str!("../../data/vehicle/mtv/chassis/FMTV_Chassis.json");
const FRONT: &str = include_str!("../../data/vehicle/articulated_chassis/ACV_FrontChassis.json");
const REAR: &str = include_str!("../../data/vehicle/articulated_chassis/ACV_RearChassis.json");
const BOX: &str = include_str!("../../data/vehicle/M113/chassis/M113_Chassis_box.json");

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

fn same_pose(a: Frame, b: Frame) {
    near(a.position, b.position);
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        near(a.rotation.rotate(axis), b.rotation.rotate(axis));
    }
}

fn tilted() -> Frame {
    Frame::new(
        Vec3::new(-3., 7., 2.),
        Quat::from_axis_angle(Vec3::new(1., -3., 2.), 2.74),
    )
}

#[test]
fn fmtv_preserves_the_full_inertia_tensor_in_a_rotated_vehicle_frame() {
    let mut world = System::new(Vec3::ZERO);
    let spec = ChassisSpec::from_json(FMTV).unwrap();
    let pose = tilted();
    let chassis = spec.install(&mut world, pose, 0., false).unwrap();
    let body = world.body_mut(chassis.body).unwrap();
    assert!((body.mass() - 3946.).abs() < 1e-10);
    near(
        body.position,
        pose.transform_point(Vec3::new(-0.6972, 0., 0.6672)),
    );

    // Probe each column of I by imposing unit angular velocity along a
    // vehicle axis. This also checks the principal frame used by the solver.
    for (axis, column) in [
        (Vec3::X, Vec3::new(3228., 0., -403.)),
        (Vec3::Y, Vec3::new(0., 5232., 0.)),
        (Vec3::Z, Vec3::new(-403., 0., 4498.)),
    ] {
        body.angular_velocity = pose.rotation.rotate(axis);
        near(body.angular_momentum(), pose.rotation.rotate(column));
    }
}

#[test]
fn signed_speed_follows_reference_x_and_transports_driver_and_hitch() {
    let spec = ChassisSpec::from_json(FMTV).unwrap();
    for (pose, speed) in [(tilted(), -7.5), (Frame::IDENTITY, 3.25)] {
        let mut world = System::new(Vec3::ZERO);
        let chassis = spec.install(&mut world, pose, speed, false).unwrap();
        let velocity = pose.rotation.rotate(Vec3::X) * speed;
        for i in 0..=1 {
            let expected = Frame::new(
                pose.position + velocity * (f64::from(i) * 0.02),
                pose.rotation,
            );
            let body = world.body(chassis.body).unwrap();
            let com = Frame::new(body.position, body.orientation);
            near(body.velocity, velocity);
            near(body.angular_velocity, Vec3::ZERO);
            same_pose(com * chassis.reference, expected);
            same_pose(chassis.reference_frame(&world).unwrap(), expected);
            let driver = chassis.driver.unwrap();
            same_pose(
                com * driver,
                expected * Frame::new(Vec3::new(0.4, 0.7, 1.18), Quat::IDENTITY),
            );
            near(body.point_velocity(driver.position), velocity);
            near(
                body.point_to_world(chassis.rear),
                expected.transform_point(Vec3::new(-1.85, 0., 0.45)),
            );
            assert!(chassis.front.is_none());
            if i == 0 {
                world.step(0.02).unwrap();
            }
        }
    }
}

#[test]
fn articulated_sections_meet_at_the_same_hinge_on_a_slope() {
    let mut world = System::new(Vec3::ZERO);
    let pose = tilted();
    let front = ChassisSpec::from_json(FRONT)
        .unwrap()
        .install(&mut world, pose, 0., true)
        .unwrap();
    let hitch = pose.transform_point(Vec3::new(-1., 0., 0.1));
    let rotation = pose.rotation * Quat::from_axis_angle(Vec3::Z, 25_f64.to_radians());
    let rear_pose = Frame::new(hitch - rotation.rotate(Vec3::new(1., 0., 0.1)), rotation);
    let rear = ChassisSpec::from_json(REAR)
        .unwrap()
        .install(&mut world, rear_pose, 0., false)
        .unwrap();
    let a = world.body(front.body).unwrap();
    let b = world.body(rear.body).unwrap();
    assert!(a.fixed && !b.fixed);
    assert!(rear.driver.is_none());
    near(a.point_to_world(front.rear), hitch);
    near(b.point_to_world(rear.front.unwrap()), hitch);
    let axis = pose.rotation.rotate(Vec3::Z);
    let joint = Joint::revolute(front.body, rear.body, hitch, axis, world.bodies()).unwrap();
    let Joint::Anchored {
        local_a,
        local_b,
        rotation: Rotation::Hinge { axis_a, axis_b },
        ..
    } = joint
    else {
        panic!("expected revolute connector")
    };
    near(local_a, front.rear);
    near(local_b, rear.front.unwrap());
    near(a.direction_to_world(axis_a), axis);
    near(b.direction_to_world(axis_b), axis);
}

#[test]
fn contact_opt_out_never_bypasses_pose_or_motion_validation() {
    let mut world = System::new(Vec3::ZERO);
    let bare = ChassisSpec::from_json(FMTV).unwrap();
    bare.install(&mut world, tilted(), 2., false).unwrap();
    let saved = world.checkpoint().unwrap();
    let contact = ChassisSpec::from_json(BOX).unwrap();
    assert!(contact.has_contact);
    assert!(contact.install(&mut world, tilted(), 0., false).is_none());
    assert_eq!(world.checkpoint().unwrap(), saved);

    // Use raw frames so normalization does not repair a zero quaternion.
    for (pose, speed, fixed) in [
        (
            Frame {
                position: Vec3::new(1., f64::NAN, 0.),
                ..tilted()
            },
            0.,
            false,
        ),
        (
            Frame {
                rotation: Quat::new(0., 0., 0., 0.),
                ..tilted()
            },
            0.,
            false,
        ),
        (
            Frame {
                rotation: Quat::new(1., f64::INFINITY, 0., 0.),
                ..tilted()
            },
            0.,
            false,
        ),
        (tilted(), f64::NAN, false),
        (tilted(), -1., true),
    ] {
        assert!(bare.install(&mut world, pose, speed, fixed).is_none());
        assert!(contact
            .install_without_contact(&mut world, pose, speed, fixed)
            .is_none());
        assert_eq!(world.checkpoint().unwrap(), saved);
    }
    let added = contact
        .install_without_contact(&mut world, tilted(), 0., true)
        .unwrap();
    assert_eq!(added.body, 1);
    near(
        world.body(added.body).unwrap().position,
        tilted().transform_point(Vec3::new(-2.006, 0., 0.406)),
    );
}
