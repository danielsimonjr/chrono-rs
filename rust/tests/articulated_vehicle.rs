//! The ACV steers by rotating its two chassis halves at the connector.
#[path = "common/motor.rs"]
mod motor;
use chrono_rs::{
    brake::{brake_state, set_braking},
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    vehicle_core::DriverCommands,
    wheeled::{Steering, VehicleSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

macro_rules! acv {
    ($part:literal) => {
        include_str!(concat!(
            "../../data/vehicle/articulated_chassis/ACV_",
            $part,
            ".json"
        ))
    };
}

fn spec() -> VehicleSpec {
    macro_rules! files {
        ($($part:literal),+) => {
            BTreeMap::from([$( (concat!("articulated_chassis/ACV_", $part, ".json"), acv!($part)) ),+])
        };
    }
    let parts = files!(
        "FrontChassis",
        "RearChassis",
        "Connector",
        "RigidSuspension",
        "BrakeSimple",
        "Wheel",
        "Driveline2WD"
    );
    VehicleSpec::from_json(acv!("Vehicle"), &parts).unwrap()
}

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    (world, Train::default(), Couplings::default())
}

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
}

#[test]
fn rear_axle_uses_rear_reference_and_inherits_motion() {
    let (mut world, mut train, mut links) = setup();
    let rotation = Quat::from_axis_angle(Vec3::Z, 0.8) * Quat::from_axis_angle(Vec3::Y, 0.2);
    let frame = Frame::new(Vec3::new(-1., 2., 3.), rotation);
    let spin = [1., 2., 3., -4.];
    let car = spec()
        .install(&mut world, &mut train, &mut links, frame, 6., spin)
        .unwrap();
    let rear = car.rear_chassis.unwrap();
    let Steering::Articulated {
        link,
        joint,
        actuator,
    } = car.steering
    else {
        panic!()
    };
    assert_eq!(link, rear.body);
    assert_eq!(car.steering.link(), link);
    assert_eq!(car.steering.actuator(), actuator);
    let Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        ..
    } = world.joints[joint]
    else {
        panic!()
    };
    // The front chassis carries the position rows, as body 2 of the Chrono motor.
    assert_eq!((a, b), (rear.body, car.chassis.body));
    let pivot = frame.transform_point(Vec3::new(-1., 0., 0.1));
    near(world.body(a).unwrap().point_to_world(local_a), pivot);
    near(world.body(b).unwrap().point_to_world(local_b), pivot);

    // Declared wheelbase counts the two local half-metre axle offsets.
    // The connector adds another two metres between the reference frames.
    assert_eq!(car.wheelbase, 1.);
    let velocity = rotation.rotate(6. * Vec3::X);
    for (index, (chassis, axle, x)) in [(car.chassis, &car.front, 0.5), (rear, &car.rear, -2.5)]
        .into_iter()
        .enumerate()
    {
        let reference = chassis.reference_frame(&world).unwrap();
        near(
            reference.position,
            frame.transform_point(-2. * index as f64 * Vec3::X),
        );
        near(reference.rotation.rotate(Vec3::Z), rotation.rotate(Vec3::Z));
        near(world.body(chassis.body).unwrap().velocity, velocity);
        for (side, y) in [1.1, -1.1].into_iter().enumerate() {
            let i = 2 * index + side;
            let wheel = world.wheel_state(car.wheels[i]).unwrap();
            near(wheel.position, frame.transform_point(Vec3::new(x, y, 0.)));
            near(wheel.velocity, velocity);
            near(wheel.angular_velocity, rotation.rotate(spin[i] * Vec3::Y));
            assert!((train.shafts[axle.shafts()[side]].speed + spin[i]).abs() < 1e-9);
            let Joint::Anchored { a, b, .. } = world.joints[axle.hubs()[side]] else {
                panic!()
            };
            assert_eq!((a, b), (chassis.body, axle.spindles()[side]));
        }
    }
}

#[test]
fn front_drive_and_rear_brakes_during_articulation() {
    let (mut world, mut train, mut links) = setup();
    let car = spec()
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            3.,
            [10.; 4],
        )
        .unwrap();
    assert_eq!(car.driven, [0]);
    let Some(([_, b, c], _)) = train.links[car.line.differentials[0]].planetary_parts() else {
        panic!()
    };
    assert_eq!([b, c], car.front.shafts());
    train.shafts[car.line.drive].torque = 120.;
    for &id in &car.brakes[2..] {
        assert!(set_braking(&mut world, id, 0.025));
        assert_eq!(brake_state(&world, id).unwrap().capacity, 100.);
    }
    let actuator = car.steering.actuator();
    let mut motor = motor::Motor::constant(0.001);
    for i in 1..=10 {
        assert!(set_steering(&mut world, actuator, i as f64 * 0.001));
        links.step(&mut world, &mut train, 0.001).unwrap();
        motor.step(-(i as f64) * 0.001 * 30_f64.to_radians());
    }
    let angle = -0.01 * 30_f64.to_radians();
    let state = steering_state(&world, actuator).unwrap();
    assert!((state.target - angle).abs() < 1e-12);
    assert!((state.displacement - motor.angle).abs() < 1e-7);
    let front = car.chassis.reference_frame(&world).unwrap();
    let rear = car.rear_chassis.unwrap().reference_frame(&world).unwrap();
    let forward = front
        .rotation
        .conjugate()
        .rotate(rear.rotation.rotate(Vec3::X));
    assert!((forward.y.atan2(forward.x) - motor.angle).abs() < 1e-7);
    for id in car.front.shafts() {
        assert!(train.shafts[id].speed < -10.);
    }
    for id in car.rear.shafts() {
        assert!(train.shafts[id].speed > -10.);
    }
}

#[test]
fn last_brake_failure_preserves_existing_assembly() {
    let (mut world, mut train, mut links) = setup();
    let mut vehicle = spec();
    vehicle
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4],
        )
        .unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    vehicle.axles[1].brakes[1].tracked = true;
    assert!(vehicle
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4]
        )
        .is_none());
    assert_eq!(before, links.checkpoint(&world, &train).unwrap());
}

/// `ChChassisConnectorArticulated::Synchronize` sets a ChFunctionConst, whose value the motor reads in its next Update:
/// with `set_steering_lag` a step turns the chassis halves by the input of the step before, and by default by its own.
#[test]
fn the_steering_lag_delays_the_articulation_by_one_step() {
    let install = |lag: bool| {
        let (mut world, mut train, mut links) = setup();
        let systems = (&mut world, &mut train, &mut links);
        let car = WheeledVehicle::install(&spec(), None, systems, Frame::IDENTITY, 0.).unwrap();
        car.set_steering_lag(&mut world, lag).unwrap();
        (world, train, links, car)
    };
    let drive = |lag: bool, inputs: [f64; 3]| {
        let (mut world, mut train, mut links, mut car) = install(lag);
        inputs.map(|input| {
            let mut driver = DriverCommands::default();
            assert!(driver.set_steering(input));
            car.synchronize(&mut world, &mut train, &driver).unwrap();
            car.advance(&mut world, &mut train, &mut links, 1e-3)
                .unwrap();
            let actuator = car.car.steering.actuator();
            steering_state(&world, actuator).unwrap().displacement
        })
    };
    let present = drive(false, [0., 1e-4, 3e-4]);
    let travel = -30_f64.to_radians();
    for (angle, input) in present.into_iter().zip([0., 1e-4, 3e-4]) {
        assert!((angle - travel * input).abs() < 1e-9, "{angle} for {input}");
    }
    let late = drive(true, [1e-4, 3e-4, 0.]);
    // The first step has no input before it and takes its own.
    for (angle, input) in late.into_iter().zip([1e-4, 1e-4, 3e-4]) {
        assert!((angle - travel * input).abs() < 1e-9, "{angle} for {input}");
    }
}
