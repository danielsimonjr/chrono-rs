//! Gator with a steerable single wishbone, rigid driven rear and four brakes.
use chrono_rs::{
    brake::{brake_state, set_braking},
    coupled::{Coupling, Couplings},
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::{checkpoint::Train, Link},
    steering::{set_steering, steering_state},
    wheeled::{Axle, BrakePart, ShaftVehicle, ShaftVehicleSpec, VehicleSpec, WheelBrake},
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
const GATOR: &str = file!("gator/json/Gator_Vehicle");

fn files() -> BTreeMap<&'static str, &'static str> {
    parts!(
        "gator/json/Gator_Chassis",
        "gator/json/Gator_SingleWishboneFront",
        "gator/json/Gator_RigidSuspensionRear",
        "gator/json/Gator_RackPinion",
        "gator/json/Gator_Wheel",
        "gator/json/Gator_Driveline2WD",
        "gator/json/Gator_BrakeShafts",
        "generic/brake/BrakeSimple",
    )
}

fn install(spec: &ShaftVehicleSpec, frame: Frame) -> (System, Train, Couplings, ShaftVehicle) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = spec
        .install(&mut world, &mut train, &mut links, frame, 3., [10.; 4])
        .unwrap();
    (world, train, links, car)
}

#[test]
fn gator_uses_mount_coordinates_and_steers_about_kingpins() {
    let spec = ShaftVehicleSpec::from_json(GATOR, &files()).unwrap();
    let frame = Frame::new(Vec3::new(1., -4., 2.), Quat::from_axis_angle(Vec3::Z, 0.45));
    let (mut world, mut train, mut links, car) = install(&spec, frame);
    // The declared wheelbase differs from the separation of the actual hubs.
    assert_eq!(car.wheelbase, 2.776);
    let chassis = world.body(car.chassis.body).unwrap();
    assert!(
        (chassis.position - frame.transform_point(Vec3::new(-0.184, 0., 0.359))).norm() < 1e-10
    );
    assert!((chassis.velocity - frame.rotation.rotate(3. * Vec3::X)).norm() < 1e-10);
    let Axle::Single(front) = &car.front else {
        panic!()
    };
    assert!(matches!(car.rear, Axle::Rigid(_)));
    assert_eq!(car.front.antiroll_supports(), Some(front.arms));
    let link = car.steering.link();
    assert!(
        (world.body(link).unwrap().position - frame.transform_point(Vec3::new(0.92, 0., 0.08)))
            .norm()
            < 1e-10
    );
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let spindle = |id| frame.inverse_transform_point(world.body(id).unwrap().position);
        assert!((spindle(front.spindles[i]) - Vec3::new(0.97, 0.56 * side, -0.02)).norm() < 1e-10);
        assert!(
            (spindle(car.rear.spindles()[i]) - Vec3::new(-0.97, 0.62 * side, 0.)).norm() < 1e-10
        );
        let Joint::DistanceAt { a, b, length, .. } = world.joints[front.tierods[i].unwrap()] else {
            panic!()
        };
        assert_eq!((a, b), (link, front.uprights[i]));
        assert!((length - 0.27).abs() < 1e-10);
    }
    let actuator = car.steering.actuator();
    for i in 1..=5 {
        assert!(set_steering(&mut world, actuator, 0.0002 * f64::from(i)));
        links.step(&mut world, &mut train, 0.0001).unwrap();
    }
    let state = steering_state(&world, actuator).unwrap();
    assert!((state.displacement + 0.001 * 0.035 * 55_f64.to_radians()).abs() < 1e-8);
    let chassis = world.body(car.chassis.body).unwrap();
    let heading = |id| {
        let axis = chassis.direction_to_local(world.body(id).unwrap().direction_to_world(Vec3::Y));
        (-axis.x).atan2(axis.y)
    };
    for id in front.spindles {
        assert!(heading(id) > 1e-4);
    }
    for id in car.rear.spindles() {
        assert!(heading(id).abs() < 1e-7);
    }
}

#[test]
fn rear_differential_and_four_independent_shaft_brakes() {
    assert!(VehicleSpec::from_json(GATOR, &files()).is_none());
    let spec = ShaftVehicleSpec::from_json(GATOR, &files()).unwrap();
    let (mut world, mut train, mut links, car) = install(&spec, Frame::IDENTITY);
    assert_eq!(car.driven, [1]);
    let Some(([_, b, c], _)) = train.links[car.line.differentials[0]].planetary_parts() else {
        panic!()
    };
    assert_eq!([b, c], car.rear.shafts());

    let axles = [car.front.shafts(), car.rear.shafts()];
    for (i, brake) in car.brakes.iter().enumerate() {
        let WheelBrake::Shaft(brake) = brake else {
            panic!()
        };
        assert_eq!(
            links.links[brake.coupling],
            Coupling::Rotation {
                shaft: brake.shaft,
                body: car.chassis.body,
                axis: -Vec3::Y
            }
        );
        assert_eq!(train.shafts[brake.shaft].inertia, 0.4);
        let Link::Clutch { a, b, .. } = train.links[brake.clutch] else {
            panic!()
        };
        assert_eq!((a, b), (brake.shaft, axles[i / 2][i % 2]));
        assert_eq!(brake.limit(&train), Some(0.));
        assert!(brake.set(&mut train, 0.125 * (i + 1) as f64));
    }
    links.step(&mut world, &mut train, 0.0001).unwrap();
    for (i, brake) in car.brakes.iter().enumerate() {
        let WheelBrake::Shaft(brake) = brake else {
            panic!()
        };
        // Positive forward wheel spin corresponds to negative axle speed.
        let torque = brake.axle_torque(&train).unwrap();
        assert!((torque - 100. * (i + 1) as f64).abs() < 1e-5);
    }
}

#[test]
fn mixed_brakes_and_failed_second_install_leave_original_vehicle_intact() {
    let mixed = GATOR.replacen(
        "gator/json/Gator_BrakeShafts.json",
        "generic/brake/BrakeSimple.json",
        1,
    );
    let mut spec = ShaftVehicleSpec::from_json_without_contact(&mixed, &files()).unwrap();
    let (mut world, mut train, mut links, car) = install(&spec, Frame::IDENTITY);
    let [WheelBrake::Hub(hub), WheelBrake::Shaft(right), WheelBrake::Shaft(_), WheelBrake::Shaft(_)] =
        car.brakes
    else {
        panic!()
    };
    assert!(set_braking(&mut world, hub, 0.05));
    assert!(right.set(&mut train, 0.25));
    assert_eq!(brake_state(&world, hub).unwrap().capacity, 200.);
    links.step(&mut world, &mut train, 0.0001).unwrap();
    // ChBrakeSimple.cpp:49-58 builds the brake on the bodies and markers of the hub, a ChLinkLockRevolute(spindle,
    // upright) (ChSingleWishbone.cpp:164): the reaction is the full capacity, signed in that order.
    assert!((world.drive_reaction(hub).unwrap() + 200.).abs() < 1e-5);
    assert!((right.axle_torque(&train).unwrap() - 200.).abs() < 1e-5);
    for wheel in &car.wheels[..2] {
        assert!(world.wheel_state(*wheel).unwrap().omega < 10.);
    }

    let before = links.checkpoint(&world, &train).unwrap();
    let BrakePart::Shaft(last) = &mut spec.axles[1].brakes[1] else {
        panic!()
    };
    last.inertia = 0.;
    assert!(spec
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

#[test]
fn gator_shaft_brakes_react_on_each_articulated_chassis_section() {
    let parts = parts!(
        "articulated_chassis/ACV_FrontChassis",
        "articulated_chassis/ACV_RearChassis",
        "articulated_chassis/ACV_Connector",
        "articulated_chassis/ACV_RigidSuspension",
        "articulated_chassis/ACV_BrakeSimple",
        "articulated_chassis/ACV_Wheel",
        "articulated_chassis/ACV_Driveline2WD",
    );
    let mut spec =
        ShaftVehicleSpec::from_json(file!("articulated_chassis/ACV_Vehicle"), &parts).unwrap();
    let gator = ShaftVehicleSpec::from_json(GATOR, &files()).unwrap();
    for axle in &mut spec.axles {
        axle.brakes[0] = gator.axles[0].brakes[0];
    }
    let (_, train, links, car) = install(&spec, Frame::IDENTITY);
    let rear = car.rear_chassis.unwrap();
    assert_ne!(rear.body, car.chassis.body);
    for (i, (body, axle)) in [(car.chassis.body, &car.front), (rear.body, &car.rear)]
        .into_iter()
        .enumerate()
    {
        let WheelBrake::Shaft(left) = car.brakes[2 * i] else {
            panic!()
        };
        assert!(matches!(car.brakes[2 * i + 1], WheelBrake::Hub(_)));
        assert_eq!(
            links.links[left.coupling],
            Coupling::Rotation {
                shaft: left.shaft,
                body,
                axis: -Vec3::Y
            }
        );
        let Link::Clutch { a, b, .. } = train.links[left.clutch] else {
            panic!()
        };
        assert_eq!((a, b), (left.shaft, axle.shafts()[0]));
    }
}
