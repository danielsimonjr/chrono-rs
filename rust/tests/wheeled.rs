//! Assemble Chrono vehicle manifests with caller-supplied parts.
#[path = "common/motor.rs"]
mod motor;
use chrono_rs::{
    brake::brake_state,
    coupled::Couplings,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::{checkpoint::Train, Link},
    steering::{set_steering, steering_state},
    wheel::FialaTire,
    wheeled::{Axle, Steering, VehicleSpec},
};
use std::collections::BTreeMap;

type Parts = BTreeMap<&'static str, &'static str>;
macro_rules! vehicle {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path, ".json"))
    };
}
macro_rules! parts {
    ($folder:literal, $($part:literal),+ $(,)?) => {
        BTreeMap::from([$( (concat!($part,".json"),include_str!(concat!("../../data/vehicle/",$folder,$part,".json"))) ),+])
    };
}
const FOUR: &str = vehicle!("hmmwv/vehicle/HMMWV_Vehicle_4WD");
const TIRE: &str = vehicle!("hmmwv/tire/HMMWV_FialaTire");
fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-7, "{a} vs {b}");
}

fn check(text: &str, parts: &Parts, base: f64, driven: &[usize], rack: bool) {
    let spec =
        VehicleSpec::from_json(text, parts).unwrap_or_else(|| panic!("failed to parse {text}"));
    let mut world = System::new(Vec3::ZERO);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let frame = Frame::new(Vec3::new(-1., 2., 3.), Quat::from_axis_angle(Vec3::Z, 0.45));
    let spin = [2., 4., 6., 8.];
    let vehicle = spec
        .install(&mut world, &mut train, &mut links, frame, 5., spin)
        .unwrap_or_else(|| panic!("failed to install {text}"));
    close(vehicle.wheelbase, base);
    assert_eq!(vehicle.driven, driven);
    assert_eq!(vehicle.line.carriers.len(), driven.len());
    assert_eq!(vehicle.line.gears.len(), driven.len());
    assert_eq!(matches!(vehicle.steering, Steering::Rack(_)), rack);
    match &vehicle.rear {
        Axle::Rigid(rear) => {
            assert!(text.contains("RigidSuspension.json") || text.contains("RigidPinnedAxle.json"));
            assert_eq!(rear.pin.is_some(), text.contains("RigidPinnedAxle.json"));
            assert_eq!(rear.tube.is_some(), rear.pin.is_some());
        }
        Axle::Double(_) => assert!(
            !text.contains("RigidPinnedAxle.json") && !text.contains("RigidSuspension.json")
        ),
        _ => panic!("unexpected rear axle"),
    }
    let Axle::Double(front) = &vehicle.front else {
        panic!()
    };
    if text.contains("_bushings.json") {
        assert!(front.links.is_some());
        assert!(front.bushings.iter().flatten().all(Option::is_some));
    }
    for side in 0..2 {
        let support = if let Some(links) = &front.links {
            let Joint::Anchored { a, b, .. } = world.joints[links[side].universal.unwrap()] else {
                panic!("expected universal joint at tie rod support")
            };
            assert_eq!(b, links[side].body);
            a
        } else {
            let Joint::DistanceAt { a, .. } = world.joints[front.tierods[side].unwrap()] else {
                panic!("expected distance constraint at tie rod support")
            };
            a
        };
        assert_eq!(support, vehicle.steering.link());
    }
    let pose = vehicle.chassis.reference_frame(&world).unwrap();
    close((pose.position - frame.position).norm(), 0.);
    let axles = [&vehicle.front, &vehicle.rear];
    for (corner, rate) in spin.into_iter().enumerate() {
        let axle = axles[corner / 2];
        let side = corner % 2;
        let shaft = axle.shafts()[side];
        let body = world.body(axle.spindles()[side]).unwrap();
        let wheel = world.wheel_state(vehicle.wheels[corner]).unwrap();
        close((wheel.position - body.position).norm(), 0.);
        close(
            (body.velocity - frame.rotation.rotate(5. * Vec3::X)).norm(),
            0.,
        );
        close(wheel.omega, rate);
        close(train.shafts[shaft].speed, -rate);
        let brake = brake_state(&world, vehicle.brakes[corner]).unwrap();
        assert!(!brake.locked && brake.modulation == 0. && brake.capacity == 0.);
        assert!(matches!(
            world.joints[axle.hubs()[side]],
            Joint::Anchored { .. }
        ));
    }
    // Check the actual connected shafts, accounting for the center
    // differential at the start of the 4WD differential list.
    for (i, &index) in driven.iter().enumerate() {
        let id = vehicle.line.differentials[i + driven.len() - 1];
        let Link::Planetary { a, b, c, .. } = train.links[id] else {
            panic!()
        };
        assert_eq!(a, vehicle.line.carriers[i]);
        assert_eq!([b, c], axles[index].shafts());
        close(train.shafts[a].speed, if index == 0 { -3. } else { -7. });
    }
    assert!(links.checkpoint(&world, &train).is_some());
}
fn nissan_patrol() -> Parts {
    parts!(
        "",
        "Nissan_Patrol/json/suv_BrakeSimple_Front",
        "Nissan_Patrol/json/suv_BrakeSimple_Rear",
        "Nissan_Patrol/json/suv_Chassis",
        "Nissan_Patrol/json/suv_DoubleWishboneFront",
        "Nissan_Patrol/json/suv_DoubleWishboneRear",
        "Nissan_Patrol/json/suv_Driveline2WD",
        "Nissan_Patrol/json/suv_PitmanArm",
        "Nissan_Patrol/json/suv_Wheel",
    )
}
#[test]
fn nissan_patrol_assemblies() {
    let parts = nissan_patrol();
    check(
        vehicle!("Nissan_Patrol/json/suv_Vehicle"),
        &parts,
        3.34545,
        &[0],
        false,
    );
}
fn audi() -> Parts {
    parts!(
        "",
        "audi/json/audi_BrakeSimple",
        "audi/json/audi_Chassis",
        "audi/json/audi_DoubleWishbone",
        "audi/json/audi_Driveline2WD",
        "audi/json/audi_RackPinion",
        "audi/json/audi_Wheel",
    )
}
#[test]
fn audi_assemblies() {
    let parts = audi();
    check(
        vehicle!("audi/json/audi_Vehicle"),
        &parts,
        2.776,
        &[0],
        true,
    );
}
fn wheeled_vehicle() -> Parts {
    parts!(
        "fmi/wheeled_vehicle/",
        "BrakeSimple_Front",
        "BrakeSimple_Rear",
        "Chassis",
        "DoubleWishboneFront",
        "DoubleWishboneRear",
        "Driveline2WD",
        "PitmanArm",
        "Wheel",
    )
}
#[test]
fn wheeled_vehicle_assemblies() {
    let parts = wheeled_vehicle();
    check(
        vehicle!("fmi/wheeled_vehicle/Vehicle"),
        &parts,
        3.378,
        &[1],
        false,
    );
}
fn wheeled_vehicle_ptrain() -> Parts {
    parts!(
        "fmi/wheeled_vehicle_ptrain/",
        "BrakeSimple_Front",
        "BrakeSimple_Rear",
        "Chassis",
        "DoubleWishboneFront",
        "DoubleWishboneRear",
        "Driveline2WD",
        "PitmanArm",
        "Wheel",
    )
}
#[test]
fn wheeled_vehicle_ptrain_assemblies() {
    let parts = wheeled_vehicle_ptrain();
    check(
        vehicle!("fmi/wheeled_vehicle_ptrain/Vehicle"),
        &parts,
        3.378,
        &[1],
        false,
    );
}
fn generic() -> Parts {
    parts!(
        "",
        "generic/brake/BrakeSimple",
        "generic/chassis/Chassis",
        "generic/driveline/Driveline2WD",
        "generic/steering/PitmanArm",
        "generic/suspension/DoubleWishbone",
        "generic/suspension/DoubleWishboneCurve",
        "generic/suspension/RigidPinnedAxle",
        "generic/suspension/RigidSuspension",
        "generic/wheel/WheelSimple",
    )
}
#[test]
fn generic_assemblies() {
    let parts = generic();
    check(
        vehicle!("generic/vehicle/Vehicle_DoubleWishbones"),
        &parts,
        2.5,
        &[1],
        false,
    );
    check(
        vehicle!("generic/vehicle/Vehicle_RigidPinnedAxle"),
        &parts,
        2.5,
        &[1],
        false,
    );
    check(
        vehicle!("generic/vehicle/Vehicle_RigidSuspension"),
        &parts,
        2.5,
        &[1],
        false,
    );
}
fn hmmwv() -> Parts {
    parts!(
        "",
        "hmmwv/brake/HMMWV_BrakeSimple_Front",
        "hmmwv/brake/HMMWV_BrakeSimple_Rear",
        "hmmwv/chassis/HMMWV_Chassis",
        "hmmwv/driveline/HMMWV_Driveline2WD",
        "hmmwv/driveline/HMMWV_Driveline4WD",
        "hmmwv/steering/HMMWV_PitmanArm",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock",
        "hmmwv/suspension/HMMWV_DoubleWishboneRear",
        "hmmwv/suspension/HMMWV_DoubleWishboneRear_bushings",
        "hmmwv/suspension/HMMWV_DoubleWishboneRear_mapShock",
        "hmmwv/wheel/HMMWV_Wheel",
    )
}
#[test]
fn hmmwv_assemblies() {
    let parts = hmmwv();
    check(
        vehicle!("hmmwv/vehicle/HMMWV_Vehicle"),
        &parts,
        3.378,
        &[1],
        false,
    );
    check(
        vehicle!("hmmwv/vehicle/HMMWV_Vehicle_4WD"),
        &parts,
        3.378,
        &[0, 1],
        false,
    );
    check(
        vehicle!("hmmwv/vehicle/HMMWV_Vehicle_balanced"),
        &parts,
        3.378,
        &[1],
        false,
    );
    check(
        vehicle!("hmmwv/vehicle/HMMWV_Vehicle_bushings"),
        &parts,
        3.378,
        &[1],
        false,
    );
    check(
        vehicle!("hmmwv/vehicle/HMMWV_Vehicle_mapShock"),
        &parts,
        3.378,
        &[1],
        false,
    );
}
fn sedan() -> Parts {
    parts!(
        "",
        "sedan/brake/Sedan_BrakeSimple",
        "sedan/chassis/Sedan_Chassis",
        "sedan/driveline/Sedan_Driveline2WD",
        "sedan/steering/Sedan_RackPinion",
        "sedan/suspension/Sedan_DoubleWishbone",
        "sedan/wheel/Sedan_Wheel",
    )
}
#[test]
fn sedan_assemblies() {
    let parts = sedan();
    check(
        vehicle!("sedan/vehicle/Sedan_Vehicle"),
        &parts,
        2.776,
        &[1],
        true,
    );
}

#[test]
fn fiala_tires_and_pitman_arm_respond_to_a_smooth_command() {
    let mut spec = VehicleSpec::from_json(FOUR, &hmmwv()).unwrap();
    spec.tire = Some(FialaTire::from_json(TIRE).unwrap());
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    // Spindles sit 26 mm below the suspension origin.
    let pose = Frame::new(0.476 * Vec3::Z, Quat::IDENTITY);
    let vehicle = spec
        .install(&mut world, &mut train, &mut links, pose, 4.5, [10.; 4])
        .unwrap();
    for id in vehicle.wheels {
        let wheel = world.wheel_state(id).unwrap();
        close(wheel.depth, 0.02);
        close(wheel.force.z, 3477.);
    }
    let actuator = vehicle.steering.actuator();
    let link = vehicle.steering.link();
    let start = world.body(link).unwrap().position;
    let mut motor = motor::Motor::new(0.00005);
    for i in 1..=80 {
        let input = 0.005 * (1. - (std::f64::consts::PI * i as f64 / 80.).cos());
        assert!(set_steering(&mut world, actuator, input));
        links.step(&mut world, &mut train, 0.00005).unwrap();
        let steering = steering_state(&world, actuator).unwrap();
        close(
            steering.displacement,
            motor.step(-input * std::f64::consts::PI / 6.),
        );
    }
    assert!(world.body(link).unwrap().position.y < start.y - 0.0001);
    for id in vehicle.front.spindles() {
        assert!(world.body(id).unwrap().direction_to_world(Vec3::Y).x < 0.);
    }
}

fn primaxx() -> Parts {
    parts!(
        "",
        "generic/brake/BrakeSimple",
        "generic/chassis/Chassis",
        "generic/driveline/Driveline2WD",
        "generic/steering/PitmanArm",
        "generic/suspension/HendricksonPRIMAXX",
        "generic/wheel/WheelSimple",
    )
}

/// The 126 free rows of this vehicle are redundant, and the projected solver leaves them 1e-2 m/s off. The correction must
/// reach the absolute tolerance from every such start: with one linear solution per step, 13 of 100 inputs fail.
#[test]
fn primaxx_steering_holds_a_command_under_drive_torque() {
    let text = vehicle!("generic/vehicle/Vehicle_HendricksonPRIMAXX");
    let spec = VehicleSpec::from_json(text, &primaxx()).unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let vehicle = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [1., 2., 3., 4.],
        )
        .unwrap();
    let actuator = vehicle.steering.actuator();
    train.shafts[vehicle.line.drive].torque = 10.;
    for i in 0..20 {
        let input = 1e-4 * (1. + 1e-3 * i as f64);
        let (mut world, mut train, mut links) = (world.clone(), train.clone(), links.clone());
        assert!(set_steering(&mut world, actuator, input));
        for step in 1..=3 {
            links
                .step(&mut world, &mut train, 1e-4)
                .unwrap_or_else(|e| {
                    panic!("input {i} step {step}: {e:?}, {:?}", world.step_failure())
                });
            // The exact motor law ends step 1 past the target by a third-order term of the residual, 2 (tan h - h).
            let steering = steering_state(&world, actuator).unwrap();
            assert!((steering.displacement - steering.target).abs() < 1e-13);
        }
    }
}

#[test]
fn failed_install_does_not_append_parts_to_an_existing_vehicle() {
    let mut spec = VehicleSpec::from_json(FOUR, &hmmwv()).unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut train = Train::default();
    let mut links = Couplings::default();
    spec.install(
        &mut world,
        &mut train,
        &mut links,
        Frame::IDENTITY,
        0.,
        [0.; 4],
    )
    .unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    // A bad last corner fails after the driveline and first three wheels.
    spec.axles[1].brakes[1].tracked = true;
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
    spec.axles[1].brakes[1].tracked = false;
    spec.driven = vec![1];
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
fn mounted_tmeasy_wheels_retain_independent_tread_state_with_driveline() {
    let spec = VehicleSpec::from_json(FOUR, &hmmwv()).unwrap();
    let tire =
        chrono_rs::wheel::TMeasyTire::from_json(vehicle!("hmmwv/tire/HMMWV_TMeasyTire")).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::new(0.476 * Vec3::Z, Quat::IDENTITY),
            0.15,
            [0.; 4],
        )
        .unwrap();
    for id in car.wheels {
        world.fit_tmeasy(id, tire).unwrap();
        let wheel = world.wheel_state(id).unwrap();
        close(wheel.depth, 0.0199);
        close(wheel.force.z, 4685.555875576031);
        close(wheel.force.x, -750.);
    }
    // Drop away the road beneath one tire before the first coupled step.
    assert!(world.set_wheel_road(car.wheels[1], -Vec3::Z, Vec3::Z, 0.8));
    links.step(&mut world, &mut train, 0.00005).unwrap();
    assert_eq!(world.tmeasy_bristles(car.wheels[1]), Some([0.; 2]));
    assert!(world.tmeasy_bristles(car.wheels[0]).unwrap()[0] > 0.);
    let bytes = links.checkpoint(&world, &train).unwrap();
    let (mut replay, mut bodies, mut shafts) = Couplings::restore(&bytes).unwrap();
    for _ in 0..8 {
        links.step(&mut world, &mut train, 0.00005).unwrap();
        replay.step(&mut bodies, &mut shafts, 0.00005).unwrap();
    }
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        replay.checkpoint(&bodies, &shafts).unwrap()
    );
}
