//! Complete vehicles with an algebraic drive and either hub or shaft brakes.
use chrono_rs::{
    brake::{brake_state, set_braking},
    coupled::{Coupling, Couplings},
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::{checkpoint::Train, Link},
    wheeled::{Axle, SimpleVehicleSpec, Steering, VehicleSpec, WheelBrake},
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
const POLARIS: &str = file!("Polaris/Polaris");
const HMMWV: &str = file!("hmmwv/vehicle/HMMWV_Vehicle_simple");
type Parts = BTreeMap<&'static str, &'static str>;

fn polaris() -> Parts {
    parts!(
        "Polaris/Polaris_Chassis",
        "Polaris/Polaris_Front_DoubleWishbone",
        "Polaris/Polaris_Rear_TrailingArm",
        "Polaris/Polaris_Antirollbar",
        "Polaris/Polaris_Wheel",
        "Polaris/Polaris_PitmanArm",
        "Polaris/Polaris_BrakeShafts",
        "Polaris/Polaris_DrivelineSimple",
    )
}

fn hmmwv() -> Parts {
    parts!(
        "hmmwv/chassis/HMMWV_Chassis",
        "hmmwv/suspension/HMMWV_DoubleWishboneFront",
        "hmmwv/suspension/HMMWV_DoubleWishboneRear",
        "hmmwv/wheel/HMMWV_Wheel",
        "hmmwv/brake/HMMWV_BrakeSimple_Front",
        "hmmwv/brake/HMMWV_BrakeSimple_Rear",
        "hmmwv/steering/HMMWV_PitmanArm",
        "hmmwv/driveline/HMMWV_DrivelineSimple",
    )
}

fn setup() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    (world, Train::default(), Couplings::default())
}

#[test]
fn polaris_geometry_and_chassis_mounted_shaft_brakes() {
    let spec = SimpleVehicleSpec::from_json(POLARIS, &polaris()).unwrap();
    let (mut world, mut train, mut links) = setup();
    let frame = Frame::new(Vec3::new(1., -4., 2.), Quat::from_axis_angle(Vec3::Z, 0.45));
    let car = spec
        .install(&mut world, &mut train, &mut links, frame, 4., [10.; 4])
        .unwrap();
    // Both suspension origins are at x=0. The rear arm's hardpoints
    // provide the physical wheel separation, not the manifest wheelbase.
    assert_eq!(car.wheelbase, 0.);
    assert!(matches!(car.steering, Steering::Pitman(_)));
    let Axle::Double(front) = &car.front else {
        panic!()
    };
    let Axle::Three(rear) = &car.rear else {
        panic!()
    };
    assert_eq!(car.front.antiroll_supports(), Some(front.lower));
    assert_eq!(car.rear.antiroll_supports(), Some(rear.arms));
    let [None, Some(bar)] = car.bars else {
        panic!()
    };
    for i in 0..2 {
        let Joint::DistanceAt { a, b, .. } = world.joints[bar.droplinks[i]] else {
            panic!()
        };
        assert_eq!((a, b), (bar.arms[i], rear.arms[i]));
        // ChThreeLinkIRS.cpp:189: the hub is a ChLinkLockRevolute(spindle, arm).
        let Joint::Anchored { a, b, .. } = world.joints[rear.hubs[i]] else {
            panic!()
        };
        assert_eq!((a, b), (rear.spindles[i], rear.arms[i]));
    }
    for (i, brake) in car.brakes.iter().enumerate() {
        let wheel = world.wheel_state(car.wheels[i]).unwrap();
        let (x, z) = if i < 2 {
            (0., 0.397)
        } else {
            (-2.71526, 0.40504)
        };
        let y = if i % 2 == 0 { 0.616 } else { -0.616 };
        assert!((frame.inverse_transform_point(wheel.position) - Vec3::new(x, y, z)).norm() < 1e-9);
        let WheelBrake::Shaft(brake) = brake else {
            panic!()
        };
        let Coupling::Rotation { shaft, body, axis } = links.links[brake.coupling] else {
            panic!()
        };
        assert_eq!(
            (shaft, body, axis),
            (brake.shaft, car.chassis.body, -Vec3::Y)
        );
        assert_eq!(train.shafts[shaft].inertia, 0.4);
        let Link::Clutch { a, b, .. } = train.links[brake.clutch] else {
            panic!()
        };
        assert_eq!((a, b), (shaft, car.line.axles[i]));
        assert!(brake.set(&mut train, 0.25));
        assert_eq!(brake.limit(&train), Some(500.));
    }
    links.step(&mut world, &mut train, 0.0001).unwrap();
    for brake in &car.brakes {
        let WheelBrake::Shaft(brake) = brake else {
            panic!()
        };
        assert!((brake.axle_torque(&train).unwrap() - 500.).abs() < 1e-5);
    }
}

#[test]
fn hmmwv_uses_independent_hub_brakes_without_extra_shafts() {
    let spec = SimpleVehicleSpec::from_json(HMMWV, &hmmwv()).unwrap();
    let (mut world, mut train, mut links) = setup();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4],
        )
        .unwrap();
    assert_eq!(car.wheelbase, 3.378);
    assert_eq!(car.bars, [None, None]);
    assert!(matches!(car.front, Axle::Double(_)) && matches!(car.rear, Axle::Double(_)));
    assert_eq!(train.shafts.len(), 4);
    assert!(train.links.is_empty());
    for (i, brake) in car.brakes.iter().enumerate() {
        let WheelBrake::Hub(id) = brake else { panic!() };
        assert!(set_braking(&mut world, *id, 0.125 * i as f64));
    }
    for (i, brake) in car.brakes.iter().enumerate() {
        let WheelBrake::Hub(id) = brake else { panic!() };
        assert_eq!(brake_state(&world, *id).unwrap().capacity, 500. * i as f64);
    }
}

#[test]
fn differential_bias_threshold_and_release_act_on_axles_only() {
    for (manifest, parts) in [(HMMWV, hmmwv()), (POLARIS, polaris())] {
        let spec = SimpleVehicleSpec::from_json(manifest, &parts).unwrap();
        let (mut world, mut train, mut links) = setup();
        let car = spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                Frame::IDENTITY,
                0.,
                [2., 4., 8., 8.],
            )
            .unwrap();
        let [fl, fr] = car.front.shafts();
        let [rl, rr] = car.rear.shafts();
        assert_eq!(car.line.axles, [fl, fr, rl, rr]);
        let torques = |train: &Train| car.line.axles.map(|id| train.shafts[id].torque);
        // At a 2:1 front bias and 1:1 rear split, 120 N m through both
        // quarter-ratio gears gives 240 N m at each axle.
        assert_eq!(
            car.line.apply(&mut train, 120.),
            Some((-1.375, Some([160., 80., 120., 120.])))
        );
        assert_eq!(car.line.apply(&mut train, -19.99), Some((-1.375, None)));
        assert_eq!(torques(&train), [-160., -80., -120., -120.]);
        let before = links.checkpoint(&world, &train).unwrap();
        assert!(car.line.apply(&mut train, f64::NAN).is_none());
        assert!(car.line.apply(&mut train, f64::MAX).is_none());
        assert_eq!(before, links.checkpoint(&world, &train).unwrap());
        // Compare one step with identical suspension preload and with
        // the same four torques explicitly released in the coasting copy.
        let (mut free_links, mut free_world, mut free_train) = Couplings::restore(&before).unwrap();
        assert!(car.line.release(&mut free_train));
        assert_eq!(torques(&free_train), [0.; 4]);
        links.step(&mut world, &mut train, 0.0001).unwrap();
        free_links
            .step(&mut free_world, &mut free_train, 0.0001)
            .unwrap();
        for (id, wheel) in car.line.axles.into_iter().zip(car.wheels) {
            let speed = train.shafts[id].speed;
            assert!(speed < free_train.shafts[id].speed);
            assert!((world.wheel_state(wheel).unwrap().omega + speed).abs() < 1e-7);
        }
        for brake in car.brakes {
            if let WheelBrake::Shaft(b) = brake {
                assert_eq!(train.shafts[b.shaft].torque, 0.);
            }
        }
    }
}

#[test]
fn malformed_manifest_and_last_wheel_failure_preserve_the_scene() {
    let mut parts = polaris();
    assert!(VehicleSpec::from_json(POLARIS, &parts).is_none());
    for order in ["[1]", "[1,0]", "[0,0]"] {
        assert!(
            SimpleVehicleSpec::from_json(&POLARIS.replace("[ 0, 1 ]", order), &parts).is_none()
        );
    }
    let mut spec = SimpleVehicleSpec::from_json(POLARIS, &parts).unwrap();
    parts.remove("Polaris/Polaris_BrakeShafts.json");
    assert!(SimpleVehicleSpec::from_json(POLARIS, &parts).is_none());
    let (mut world, mut train, mut links) = setup();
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
    spec.axles[1].wheels[1].mass = -1.;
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
