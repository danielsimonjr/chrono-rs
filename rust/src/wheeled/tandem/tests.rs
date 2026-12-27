//! Attachment and drive order on vehicles with tandem or separately steered axles.
use super::{MultiAxleSpec, MultiAxleVehicle};
use crate::{
    coupled::Couplings,
    joints::{Joint, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, ShaftVehicleSpec, Steering, WheelBrake},
};
use std::collections::BTreeMap;

macro_rules! generic {
    ($name:literal) => {
        include_str!(concat!("../../../../data/vehicle/generic/", $name, ".json"))
    };
}

const STRUTS: &str = generic!("vehicle/Vehicle_ThreeAxles");
const SHARED: &str = generic!("vehicle_multisteer/Vehicle_DualFront_Shared");
const INDEPENDENT: &str = generic!("vehicle_multisteer/Vehicle_DualFront_Independent");

fn parts() -> BTreeMap<&'static str, &'static str> {
    macro_rules! files {
        ($($name:literal),+ $(,)?) => {
            BTreeMap::from([$( (concat!("generic/", $name, ".json"), generic!($name)) ),+])
        };
    }
    files!(
        "chassis/Chassis",
        "suspension/MacPhersonStrut",
        "suspension/SolidAxle",
        "steering/PitmanArm",
        "steering/RackPinion",
        "wheel/WheelSimple",
        "brake/BrakeSimple",
        "driveline/Driveline2WD",
        "driveline/Driveline4WD",
    )
}

fn scene() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    (world, Train::default(), Couplings::default())
}

// Differential carriers are followed by the left and right shafts of the
// selected axle. An undriven axle still has two shafts, wheels and brakes.
fn check_drive(car: &MultiAxleVehicle, train: &Train, expected: &[usize]) {
    assert_eq!(car.driven, expected);
    let count = car.axles.len();
    assert_eq!(car.brakes.len(), 2 * count);
    assert_eq!(car.wheels.len(), 2 * count);
    assert_eq!(car.outer_wheels, vec![None; count]);
    assert_eq!(car.bars, vec![None; count]);
    assert!(car.brakes.iter().all(|b| matches!(b, WheelBrake::Hub(_))));
    assert_eq!(car.line.gears.len(), expected.len());
    let axles = &car.line.differentials[car.line.differentials.len() - expected.len()..];
    for (&id, &index) in axles.iter().zip(expected) {
        let Some(([_, b, c], _)) = train.links[id].planetary_parts() else {
            panic!("expected axle differential")
        };
        assert_eq!([b, c], car.axles[index].shafts());
    }
}

#[test]
fn three_struts_mount_at_their_own_origins_and_drive_only_the_first_two_axles() {
    let spec = MultiAxleSpec::from_json(STRUTS, &parts()).unwrap();
    let (mut world, mut train, mut links) = scene();
    let pose = Frame::new(Vec3::new(1., -3., 0.7), Quat::from_axis_angle(Vec3::Z, 0.4));
    let spin = [1., 2., 3., 4., 5., 6.];
    let car = spec
        .install(&mut world, &mut train, &mut links, pose, 2., &spin)
        .unwrap();
    assert_eq!(car.wheelbase, 3.75);
    assert_eq!(car.steering_indices, [Some(0), None, None]);
    let [Steering::Pitman(arm)] = car.steering.as_slice() else {
        panic!()
    };
    check_drive(&car, &train, &[0, 1]);
    for (i, x) in [3., 0., -1.5].into_iter().enumerate() {
        let Axle::Strut(axle) = &car.axles[i] else {
            panic!()
        };
        for (j, sign) in [1., -1.].into_iter().enumerate() {
            let Joint::DistanceAt { a, b, .. } = world.joints[axle.tierods[j].unwrap()] else {
                panic!()
            };
            assert_eq!(a, if i == 0 { arm.link } else { car.chassis.body });
            assert_eq!(b, axle.uprights[j]);
            let corner = 2 * i + j;
            let wheel = world.wheel_state(car.wheels[corner]).unwrap();
            let center = Vec3::new(x - 0.04000403, sign * 1.09999965, -0.32602507);
            assert!((wheel.position - pose.transform_point(center)).norm() < 1e-10);
            assert!((wheel.omega - spin[corner]).abs() < 1e-10);
            assert!((train.shafts[axle.shafts[j]].speed + spin[corner]).abs() < 1e-10);
        }
    }
}

#[test]
fn two_front_axles_can_share_a_rack_or_use_distinct_actuators() {
    for (text, second) in [(SHARED, 0), (INDEPENDENT, 1)] {
        let spec = MultiAxleSpec::from_json(text, &parts()).unwrap();
        let (mut world, mut train, mut links) = scene();
        let car = spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                Frame::IDENTITY,
                0.,
                &[0.; 6],
            )
            .unwrap();
        check_drive(&car, &train, &[2]);
        assert_eq!(car.wheelbase, 3.25);
        assert_eq!(car.steering.len(), 1 + second);
        assert_eq!(car.steering_indices, [Some(0), Some(second), None]);
        for (i, x) in [1.25, -1.25, -3.].into_iter().enumerate() {
            let Axle::Solid(axle) = &car.axles[i] else {
                panic!()
            };
            let Joint::Anchored {
                a,
                b,
                local_a,
                rotation: Rotation::LockSpherical { .. },
                ..
            } = world.joints[axle.draglink_ball]
            else {
                panic!()
            };
            let support = car.steering_indices[i]
                .map_or(car.chassis.body, |index| car.steering[index].link());
            assert_eq!((a, b), (axle.draglink, support));
            let ball = world.body(a).unwrap().point_to_world(local_a);
            assert!((ball - Vec3::new(x + 0.385, 0.45, -0.23)).norm() < 1e-10);
        }
        // Opposite commands must remain independent when the steering file is reused.
        for (rack, input) in car.steering.iter().zip([0.0001, -0.0001]) {
            assert!(set_steering(&mut world, rack.actuator(), input));
        }
        let saved = links.checkpoint(&world, &train).unwrap();
        let (mut copy, mut bodies, mut shafts) = Couplings::restore(&saved).unwrap();
        links.step(&mut world, &mut train, 0.0001).unwrap();
        copy.step(&mut bodies, &mut shafts, 0.0001).unwrap();
        assert_eq!(
            links.checkpoint(&world, &train).unwrap(),
            copy.checkpoint(&bodies, &shafts).unwrap()
        );
        for (rack, input) in car.steering.iter().zip([0.0001, -0.0001]) {
            let state = steering_state(&world, rack.actuator()).unwrap();
            assert!((state.displacement + 0.1 * 30_f64.to_radians() * input).abs() < 1e-8);
        }
    }
}

#[test]
fn two_axle_assembly_matches_the_fixed_size_api() {
    let text = generic!("vehicle/Vehicle_MacPhersonStruts");
    let files = parts();
    let spin = [1., 2., 3., 4.];
    let (mut a, mut b, mut c) = scene();
    ShaftVehicleSpec::from_json(text, &files)
        .unwrap()
        .install(&mut a, &mut b, &mut c, Frame::IDENTITY, 1., spin)
        .unwrap();
    let (mut world, mut train, mut links) = scene();
    MultiAxleSpec::from_json(text, &files)
        .unwrap()
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            1.,
            &spin,
        )
        .unwrap();
    assert_eq!(
        c.checkpoint(&a, &b).unwrap(),
        links.checkpoint(&world, &train).unwrap()
    );
}

#[test]
fn four_axles_can_drive_a_noncontiguous_pair_and_default_to_outer_spacing() {
    let files = parts();
    let (axles, _) = STRUTS.split_once("\"Steering Subsystems\"").unwrap();
    let last = &axles[axles.rfind('{').unwrap()..=axles.rfind('}').unwrap()];
    let fourth = last.replace("-1.50", "-3.0");
    let manifest = STRUTS
        .replace(last, &format!("{last},{fourth}"))
        .replace(r#""Wheelbase": 3.75,"#, "")
        .replace("[ 0, 1 ]", "[ 1, 3 ]");
    let fifth = fourth.replace("-3.0", "-4.5");
    let too_many = manifest.replace(&fourth, &format!("{fourth},{fifth}"));
    assert!(MultiAxleSpec::from_json(&too_many, &files).is_none());
    let spec = MultiAxleSpec::from_json(&manifest, &files).unwrap();
    let (mut world, mut train, mut links) = scene();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            &[0.; 8],
        )
        .unwrap();
    assert_eq!(car.axles.len(), 4);
    assert_eq!(car.wheelbase, 6.);
    check_drive(&car, &train, &[1, 3]);
}

#[test]
fn manifest_validation_rejects_invalid_assignments_and_unsupported_fields() {
    let mut files = parts();
    for bad in [
        STRUTS.replace("[ 0, 1 ]", "[ 1, 0 ]"),
        STRUTS.replace("[ 0, 1 ]", "[ 0, 0 ]"),
        STRUTS.replace("[ 0, 1 ]", "[ 0, 3 ]"),
        STRUTS.replace("[ 0, 1 ]", "[ 0, 1.5 ]"),
        STRUTS.replace("[ 0, 1 ]", "[ 1 ]"),
        STRUTS.replace("-1.50", "0.0"),
        STRUTS.replace(r#""Wheelbase": 3.75"#, r#""Wheelbase": 0"#),
        INDEPENDENT.replace(r#""Steering Index": 1"#, r#""Steering Index": 0"#),
        STRUTS.replace(r#""Steering Index": 0"#, r#""Steering Index": 1"#),
        STRUTS.replace(r#""Steering Index": 0"#, r#""Steering Index": 0.5"#),
        STRUTS.replace(r#""Steering Index": 0"#, r#""Steering Index": -2"#),
        STRUTS.replace(
            r#""Steering Index": 0"#,
            r#""Steering Index": 0, "Subchassis Index": 0"#,
        ),
        STRUTS.replacen('{', r#"{"Rear Chassis": [],"#, 1),
        STRUTS.replacen('{', r#"{"Unexpected": 1,"#, 1),
    ] {
        assert_ne!(bad, STRUTS);
        assert!(MultiAxleSpec::from_json(&bad, &files).is_none(), "{bad}");
    }
    let chassis = generic!("chassis/Chassis").replacen('{', r#"{"Contact": {},"#, 1);
    files.insert("generic/chassis/Chassis.json", &chassis);
    assert!(MultiAxleSpec::from_json(STRUTS, &files).is_none());
    assert!(MultiAxleSpec::from_json_without_contact(STRUTS, &files).is_some());
}

#[test]
fn late_failure_or_invalid_vector_keeps_existing_vehicle_unchanged() {
    let mut spec = MultiAxleSpec::from_json(STRUTS, &parts()).unwrap();
    let (mut world, mut train, mut links) = scene();
    spec.install(
        &mut world,
        &mut train,
        &mut links,
        Frame::IDENTITY,
        0.,
        &[0.; 6],
    )
    .unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut reject = |spec: &MultiAxleSpec, spin: &[f64]| {
        assert!(spec
            .install(
                &mut world,
                &mut train,
                &mut links,
                Frame::IDENTITY,
                0.,
                spin
            )
            .is_none());
        assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
    };
    reject(&spec, &[0.; 5]);
    reject(&spec, &[0.; 7]);
    reject(&spec, &[0., 0., 0., 0., 0., f64::NAN]);
    // An axle twice carries two differentials; the order is front to back.
    spec.driven.swap(0, 1);
    reject(&spec, &[0.; 6]);
    spec.driven.swap(0, 1);
    spec.steering_indices[2] = Some(usize::MAX);
    reject(&spec, &[0.; 6]);
    spec.steering_indices.pop();
    reject(&spec, &[0.; 6]);
    spec.steering_indices.push(None);
    let steering = spec.steering.pop().unwrap();
    spec.steering_indices[0] = None;
    reject(&spec, &[0.; 6]);
    spec.steering.push(steering);
    spec.steering_indices[0] = Some(0);
    spec.axles[2].wheels[1].mass = -1.;
    reject(&spec, &[0.; 6]);
}
