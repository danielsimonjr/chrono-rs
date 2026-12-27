//! Independent rear suspensions and anti-roll bar mounts from vehicle manifests.
use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Mode, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, Vehicle, VehicleSpec},
};
use std::collections::BTreeMap;

macro_rules! file {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path, ".json"))
    };
}
macro_rules! parts {
    ($($path:literal),+ $(,)?) => {
        BTreeMap::from([$((concat!($path,".json"),file!($path))),+])
    };
}

const BAR: &str = file!("generic/vehicle/Vehicle_DoubleWishbones_ARB");
const THREE: &str = file!("generic/vehicle/Vehicle_ThreeLinkIRS");
const SEMI: &str = file!("generic/vehicle/Vehicle_SemiTrailingArm");
const VAN: &str = file!("VW_microbus/json/van_Vehicle");

fn generic() -> BTreeMap<&'static str, &'static str> {
    parts!(
        "generic/chassis/Chassis",
        "generic/suspension/DoubleWishbone",
        "generic/suspension/DoubleWishboneCurve",
        "generic/suspension/SemiTrailingArm",
        "generic/suspension/ThreeLinkIRS",
        "generic/steering/PitmanArm",
        "generic/antirollbar/AntirollBarRSD",
        "generic/wheel/WheelSimple",
        "generic/brake/BrakeSimple",
        "generic/driveline/Driveline2WD",
    )
}

fn mount(spec: VehicleSpec) -> (System, Train, Couplings, Vehicle) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let frame = Frame::new(Vec3::new(-1., 3., 1.), Quat::from_axis_angle(Vec3::Z, 0.4));
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            frame,
            2.,
            [3., 4., 5., 6.],
        )
        .unwrap();
    assert_eq!(car.driven, [1]);
    let Some(([_, b, c], _)) = train.links[car.line.differentials[0]].planetary_parts() else {
        panic!("missing rear differential")
    };
    assert_eq!([b, c], car.rear.shafts());
    (world, train, links, car)
}

fn check_hubs(world: &System, rear: &Axle, supports: [usize; 2]) {
    for (i, support) in supports.into_iter().enumerate() {
        let spindle = rear.spindles()[i];
        let Joint::Anchored { a, b, rotation, .. } = world.joints[rear.hubs()[i]] else {
            panic!("missing rear hub")
        };
        let body = world.body(spindle).unwrap();
        let hinge = -body.orientation.rotate(Vec3::Y);
        match rotation {
            // ChDoubleWishbone.cpp:205, ChThreeLinkIRS.cpp:189, ChSemiTrailingArm.cpp:136: a ChLinkLockRevolute(spindle,
            // support) on spindleRot * QuatFromAngleX(pi / 2), whose Z axis is the hinge.
            Rotation::LockRevolute { marker_a, .. } => {
                assert_eq!((a, b), (spindle, support));
                let axis = (body.orientation * marker_a).rotate(Vec3::Z);
                assert!((axis.dot(hinge) - 1.).abs() < 1e-12);
            }
            _ => panic!("missing rear hub"),
        }
    }
}

fn check_bar(
    world: &System,
    car: &Vehicle,
    index: usize,
    supports: [usize; 2],
    center: Vec3,
    reach: f64,
) {
    let bar = car.bars[index].unwrap();
    let pose = car.chassis.reference_frame(world).unwrap();
    for (i, side) in [1., -1.].into_iter().enumerate() {
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            mode: Mode::Rod,
        } = world.joints[bar.droplinks[i]]
        else {
            panic!("missing droplink")
        };
        assert_eq!((a, b), (bar.arms[i], supports[i]));
        let end = center + Vec3::new(0.4, side * reach, 0.);
        let tip = world.body(a).unwrap().point_to_world(local_a);
        let foot = world.body(b).unwrap().point_to_world(local_b);
        assert!((tip - pose.transform_point(end)).norm() < 1e-10);
        assert!((foot - pose.transform_point(end - 0.04 * Vec3::Z)).norm() < 1e-10);
        assert!((length - 0.04).abs() < 1e-10);
    }
}

fn step(mut world: System, mut train: Train, mut links: Couplings, car: Vehicle) {
    let actuator = car.steering.actuator();
    assert!(set_steering(&mut world, actuator, 0.0001));
    for _ in 0..2 {
        links.step(&mut world, &mut train, 0.0001).unwrap();
    }
    let state = steering_state(&world, actuator).unwrap();
    assert!(state.target.abs() > 1e-6 && (state.displacement - state.target).abs() < 1e-7);
    for (id, shaft) in car.wheels[2..].iter().zip(car.rear.shafts()) {
        let wheel = world.wheel_state(*id).unwrap();
        assert!((wheel.omega + train.shafts[shaft].speed).abs() < 1e-5);
    }
    assert!(links.checkpoint(&world, &train).is_some());
}

#[test]
fn front_antiroll_bar_mounts_on_lower_arms_in_vehicle_coordinates() {
    let spec = VehicleSpec::from_json(BAR, &generic()).unwrap();
    let (world, train, links, car) = mount(spec);
    let (Axle::Double(front), Axle::Double(rear)) = (&car.front, &car.rear) else {
        panic!()
    };
    check_bar(
        &world,
        &car,
        0,
        front.lower,
        Vec3::new(0.6586, 0., -0.2364),
        0.70,
    );
    assert!(car.bars[1].is_none());
    check_hubs(&world, &car.rear, rear.uprights);
    step(world, train, links, car);
}

#[test]
fn distinct_trailing_arm_manifests_share_a_name_but_install_different_linkages() {
    for (text, three) in [(THREE, true), (SEMI, false)] {
        let spec = VehicleSpec::from_json(text, &generic()).unwrap();
        let (world, train, links, car) = mount(spec);
        assert_eq!(car.bars, [None, None]);
        let arms = match &car.rear {
            Axle::Three(rear) if three => rear.arms,
            Axle::Semi(rear) if !three => rear.arms,
            _ => panic!("wrong rear suspension"),
        };
        check_hubs(&world, &car.rear, arms);
        step(world, train, links, car);
    }
}

#[test]
fn rear_bars_follow_trailing_arms_and_require_both_manifest_fields() {
    for text in [THREE, SEMI] {
        let with_bar = text.replace(
            r#""Suspension Location": [ -1.25, 0, 0.0 ]"#,
            r#"
            "Suspension Location": [ -1.25, 0, 0.0 ],
            "Antirollbar Input File": "generic/antirollbar/AntirollBarRSD.json",
            "Antirollbar Location": [-1.4,0,0.04]"#,
        );
        let spec = VehicleSpec::from_json(&with_bar, &generic()).unwrap();
        let (world, _, _, car) = mount(spec);
        assert!(car.bars[0].is_none());
        let arms = match &car.rear {
            Axle::Three(rear) => rear.arms,
            Axle::Semi(rear) => rear.arms,
            _ => panic!(),
        };
        check_bar(&world, &car, 1, arms, Vec3::new(-1.4, 0., 0.04), 0.70);
        for key in ["Antirollbar Location", "Antirollbar Input File"] {
            let invalid: String = with_bar
                .lines()
                .filter(|line| !line.contains(key))
                .collect();
            assert!(VehicleSpec::from_json(&invalid, &generic()).is_none());
        }
    }
}

#[test]
fn van_requires_explicit_omission_of_chassis_mesh_contact() {
    let parts = parts!(
        "VW_microbus/json/van_Chassis",
        "VW_microbus/json/van_DoubleWishboneFront",
        "VW_microbus/json/van_SemiTrailingArm",
        "VW_microbus/json/van_RackPinion",
        "VW_microbus/json/van_AntirollBarRSD",
        "VW_microbus/json/van_Wheel",
        "VW_microbus/json/van_BrakeSimple_Front",
        "VW_microbus/json/van_BrakeSimple_Rear",
        "VW_microbus/json/van_Driveline2WD",
    );
    assert!(VehicleSpec::from_json(VAN, &parts).is_none());
    let spec = VehicleSpec::from_json_without_contact(VAN, &parts).unwrap();
    let (world, train, links, car) = mount(spec);
    let (Axle::Double(front), Axle::Semi(rear)) = (&car.front, &car.rear) else {
        panic!()
    };
    check_bar(
        &world,
        &car,
        0,
        front.lower,
        Vec3::new(-0.3, 0., -0.05),
        0.50,
    );
    assert!(car.bars[1].is_none());
    check_hubs(&world, &car.rear, rear.arms);
    step(world, train, links, car);
}
