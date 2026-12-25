//! Leaf-spring axle dynamics and the two UAZ steering layouts.
#[path = "common/motor.rs"]
mod motor;
use chrono_rs::{
    axle::LeafSpec,
    coupled::Couplings,
    joints::{Joint, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, Steering, VehicleSpec},
};
use std::collections::BTreeMap;

macro_rules! file {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path, ".json"))
    };
}
macro_rules! parts {
    ($($path:literal),+ $(,)?) => {
        BTreeMap::from([$( (concat!($path, ".json"), file!($path)) ),+])
    };
}
const TRAILER: &str = file!("utv_trailer/UTV_LeafspringAxle");
const FRONT: &str = file!("uaz/suspension/UAZBUS_FrontLeafspringAxle");

fn stand() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut base = Body::new(1000., Vec3::new(-1., 2., 0.7)).unwrap();
    base.fixed = true;
    base.orientation = Quat::from_axis_angle(Vec3::Z, 0.7) * Quat::from_axis_angle(Vec3::Y, -0.36);
    world.add_body(base);
    (world, Train::default(), Couplings::default())
}

#[test]
fn trailer_initial_heave_and_roll_match_applied_loads() {
    let spec = LeafSpec::from_json(TRAILER).unwrap();
    let (mut world, mut train, mut links) = stand();
    let base = world.body(0).unwrap();
    let frame = Frame::new(base.position, base.orientation);
    let mount = Vec3::new(-0.9, 0., 0.11);
    let axle = spec
        .install(&mut world, &mut train, &mut links, 0, mount, [0.; 2], None)
        .unwrap();
    assert!(axle.steering.is_none());
    assert!((axle.track - 1.232).abs() < 1e-12);
    for i in 0..2 {
        let spring = world.spring_state(axle.springs[i]).unwrap();
        assert!((spring.length - 0.12).abs() < 1e-12);
        assert!((spring.force - 2100.).abs() < 1e-8);
        assert_eq!(world.spring_state(axle.shocks[i]).unwrap().force, 0.);
    }
    let tube = world.body_mut(axle.tube).unwrap();
    tube.apply_force(frame.rotation.rotate(Vec3::new(110., -240., 0.)));
    tube.apply_torque(frame.rotation.rotate(Vec3::new(70., -20., 15.)));
    let dt = 0.0001;
    links.step(&mut world, &mut train, dt).unwrap();

    // Both 70 kN/m springs start compressed by 30 mm. The two 1 kg
    // spindles contribute their own inertia plus the parallel-axis term.
    let vertical = -4200. * dt / (20. + 2.);
    let roll = 70. * dt / (2.5 + 2. * (0.005 + 0.616 * 0.616));
    let tube = world.body(axle.tube).unwrap();
    let local = frame.rotation.conjugate();
    assert!((local.rotate(tube.velocity) - vertical * Vec3::Z).norm() < 1e-8);
    assert!((local.rotate(tube.angular_velocity) - roll * Vec3::X).norm() < 1e-8);
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let v = local.rotate(world.body(axle.spindles[i]).unwrap().velocity);
        assert!((v.z - (vertical + side * 0.616 * roll)).abs() < 1e-8);
        let shock = world.spring_state(axle.shocks[i]).unwrap();
        assert!(shock.force < 0.);
        assert!((shock.force + 2500. * shock.velocity).abs() < 1e-8);
    }
}

#[test]
fn slide_follows_the_rolled_tube_at_finite_travel() {
    let spec = LeafSpec::from_json(TRAILER).unwrap();
    let (mut world, mut train, mut links) = stand();
    let base = world.body(0).unwrap();
    let frame = Frame::new(base.position, base.orientation);
    let axle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [0.; 2],
            None,
        )
        .unwrap();
    // Impose an allowed configuration. Marker 1 on the chassis must
    // lie on the slide through marker 2 in the rolled axle frame.
    let roll = Quat::from_axis_angle(Vec3::X, 10_f64.to_radians());
    let orientation = frame.rotation * roll;
    let center = frame.position + orientation.rotate(0.02 * Vec3::Z);
    for id in [axle.tube, axle.spindles[0], axle.spindles[1]] {
        let body = world.body_mut(id).unwrap();
        let local = frame.inverse_transform_point(body.position);
        body.position = center + orientation.rotate(local);
        body.orientation = orientation;
    }
    links.step(&mut world, &mut train, 1e-5).unwrap();
    let tube = world.body(axle.tube).unwrap();
    let anchor = tube.direction_to_local(frame.position - tube.position);
    assert!(anchor.x.hypot(anchor.y) < 1e-9);
    let displacement = frame.inverse_transform_point(tube.position);
    assert!((displacement.y + 0.02 * 10_f64.to_radians().sin()).abs() < 1e-6);
}

#[test]
fn invalid_axles_and_missing_steering_support_do_not_change_loaded_stand() {
    let (mut world, mut train, mut links) = stand();
    let plain = LeafSpec::from_json(TRAILER).unwrap();
    let front = LeafSpec::from_json(FRONT).unwrap();
    let axle = plain
        .install(
            &mut world,
            &mut train,
            &mut links,
            0,
            Vec3::ZERO,
            [1., 2.],
            None,
        )
        .unwrap();
    links.step(&mut world, &mut train, 0.0001).unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut flat = front.clone();
    let steering = flat.steering.as_mut().unwrap();
    steering.upper = steering.lower;
    let mut bad_shock = plain.clone();
    bad_shock.shock.axle = bad_shock.shock.chassis;
    for (spec, support, spin) in [
        (&plain, Some(axle.tube), [0.; 2]),
        (&front, Some(usize::MAX), [0.; 2]),
        (&flat, None, [0.; 2]),
        (&bad_shock, None, [0.; 2]),
        (&front, None, [0., f64::NAN]),
    ] {
        assert!(spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                0,
                Vec3::X,
                spin,
                support
            )
            .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
    }
}

#[test]
fn uaz_rotary_arm_steers_both_wheels_through_either_knuckle() {
    let files = parts!(
        "uaz/chassis/UAZBUS_Chassis",
        "uaz/chassis/UAZ469_Chassis",
        "uaz/suspension/UAZBUS_FrontLeafspringAxle",
        "uaz/suspension/UAZ469_FrontLeafspringAxle",
        "uaz/suspension/UAZBUS_RearLeafspringAxle",
        "uaz/wheel/UAZBUS_Wheel",
        "uaz/brake/UAZBUS_BrakeSimple_Front",
        "uaz/brake/UAZBUS_BrakeSimple_Rear",
        "uaz/steering/UAZBUS_RotaryArm",
        "uaz/steering/UAZ469_RotaryArm",
        "uaz/driveline/UAZBUS_Driveline2WD",
    );
    for (manifest, side, spacing, point) in [
        (
            file!("uaz/vehicle/UAZBUS_Vehicle"),
            0,
            2.3,
            Vec3::new(0., 0.5325, 0.2),
        ),
        (
            file!("uaz/vehicle/UAZ469_Vehicle"),
            1,
            2.38,
            Vec3::new(0.2, -0.5325, 0.2),
        ),
    ] {
        let spec = VehicleSpec::from_json(manifest, &files).unwrap();
        let mut world = System::new(-9.81 * Vec3::Z);
        world.joint_solver = Solver::BarzilaiBorwein;
        let mut train = Train::default();
        let mut links = Couplings::default();
        let frame = Frame::new(
            Vec3::new(2., -1., 0.4),
            Quat::from_axis_angle(Vec3::Z, 0.53),
        );
        let car = spec
            .install(&mut world, &mut train, &mut links, frame, 2., [5.; 4])
            .unwrap();
        let (Axle::Leaf(front), Axle::Leaf(rear), Steering::Rotary(arm)) =
            (&car.front, &car.rear, car.steering)
        else {
            panic!()
        };
        assert!(rear.steering.is_none());
        let rear_center = frame.inverse_transform_point(world.body(rear.tube).unwrap().position);
        assert!((rear_center + spacing * Vec3::X).norm() < 1e-10);
        let bar = front.steering.as_ref().unwrap();
        assert_eq!(bar.actuated, side);
        let Joint::Anchored {
            a,
            b,
            local_a,
            rotation: Rotation::LockSpherical { .. },
            ..
        } = world.joints[bar.draglink_ball]
        else {
            panic!()
        };
        assert_eq!((a, b), (bar.draglink, arm.link));
        let ball = world.body(a).unwrap().point_to_world(local_a);
        assert!((ball - world.body(b).unwrap().point_to_world(arm.draglink)).norm() < 1e-10);
        let Joint::Anchored {
            a,
            b,
            local_b,
            rotation: Rotation::Universal { .. },
            ..
        } = world.joints[bar.draglink_knuckle]
        else {
            panic!()
        };
        assert_eq!((a, b), (bar.draglink, bar.knuckles[side]));
        assert!(
            (world.body(b).unwrap().point_to_world(local_b) - frame.transform_point(point)).norm()
                < 1e-10
        );

        // Both stops are compressed equally at 0.2 m in these files.
        let preload = 102643.885771329 * (0.2621225507207084 - 0.2);
        for spring in front.springs.into_iter().chain(rear.springs) {
            assert!((world.spring_state(spring).unwrap().force - preload).abs() < 1e-6);
        }
        let mut motor = motor::Motor::new(0.0001);
        for i in 1..=5 {
            let input = 0.0002 * f64::from(i);
            assert!(set_steering(&mut world, arm.actuator, input));
            links.step(&mut world, &mut train, 0.0001).unwrap();
            let state = steering_state(&world, arm.actuator).unwrap();
            let expected = motor.step(-input * 12.5_f64.to_radians());
            assert!((state.displacement - expected).abs() < 1e-9);
        }
        let tube = world.body(front.tube).unwrap();
        for id in front.spindles {
            let y = tube.direction_to_local(world.body(id).unwrap().direction_to_world(Vec3::Y));
            assert!((-y.x).atan2(y.y) > 1e-4, "actuated side {side}, axis {y:?}");
        }
    }
}

#[test]
fn both_axles_inherit_chassis_twist_and_mirror_alignment() {
    for file in [TRAILER, FRONT] {
        let (mut world, mut train, mut links) = stand();
        let base = world.body_mut(0).unwrap();
        base.fixed = false;
        base.velocity = Vec3::new(2., -1., 0.5);
        base.angular_velocity = Vec3::new(0.2, -0.4, 0.7);
        let mut spec = LeafSpec::from_json(file).unwrap();
        spec.camber = 0.02;
        spec.toe = -0.03;
        let spin = [4., -2.];
        let axle = spec
            .install(&mut world, &mut train, &mut links, 0, -Vec3::X, spin, None)
            .unwrap();
        let base = world.body(0).unwrap();
        for (i, sign) in [-1., 1.].into_iter().enumerate() {
            // ChLeafspringAxle aligns the spindle itself. ChToeBarLeafspringAxle
            // aligns the knuckle and leaves the spindle parallel to the chassis.
            let expected = base.direction_to_world(Vec3::new(
                -sign * spec.toe.sin() * spec.camber.cos(),
                spec.toe.cos() * spec.camber.cos(),
                sign * spec.camber.sin(),
            ));
            let spindle = world.body(axle.spindles[i]).unwrap();
            let axis = spindle.direction_to_world(Vec3::Y);
            if let Some(steering) = axle.steering {
                let knuckle = world.body(steering.knuckles[i]).unwrap();
                assert!((knuckle.direction_to_world(Vec3::Y) - expected).norm() < 1e-10);
                assert!((axis - base.direction_to_world(Vec3::Y)).norm() < 1e-10);
            } else {
                assert!((axis - expected).norm() < 1e-10);
            }
            assert!((spindle.velocity - base.velocity_at(spindle.position)).norm() < 1e-10);
            assert!(
                (spindle.angular_velocity - base.angular_velocity - spin[i] * axis).norm() < 1e-10
            );
            assert!(
                (train.shafts[axle.shafts[i]].speed + spindle.angular_velocity.dot(axis)).abs()
                    < 1e-10
            );
            assert!(world.spring_state(axle.shocks[i]).unwrap().velocity.abs() < 1e-10);
        }
    }
}
