//! Truck steering mounts, suspension ordering and analytical axle loads.
use crate::{
    coupled::Couplings,
    joints::{Joint, Rotation, Solver},
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, SimpleVehicleSpec, Steering, WheelBrake, XwdVehicleSpec},
};
use std::collections::BTreeMap;

macro_rules! vehicle {
    ($name:literal) => {
        include_str!(concat!("../../../../data/vehicle/", $name, ".json"))
    };
}

const MAN5: &str = vehicle!("MAN/vehicle/MAN_5t_Vehicle_4WD");
const MAN7: &str = vehicle!("MAN/vehicle/MAN_7t_Vehicle_6WD");
const MAN10: &str = vehicle!("MAN/vehicle/MAN_10t_Vehicle_8WD");
const TRUCK: &str = vehicle!("truck/json/truck_Vehicle");

fn parts() -> BTreeMap<&'static str, &'static str> {
    macro_rules! files {
        ($($name:literal),+ $(,)?) => {
            BTreeMap::from([$( (concat!($name, ".json"), vehicle!($name)) ),+])
        };
    }
    files!(
        "MAN/chassis/MAN_5t_Chassis",
        "MAN/chassis/MAN_7t_Chassis",
        "MAN/chassis/MAN_10t_Chassis",
        "MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle",
        "MAN/suspension/MAN_5t_RearSolidThreeLinkAxle",
        "MAN/suspension/MAN_7t_RearSolidThreeLinkAxle",
        "MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle",
        "MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle",
        "MAN/steering/MAN_5t_RotaryArm",
        "MAN/steering/MAN_10t_RotaryArm2",
        "MAN/wheel/MAN_5t_Wheel",
        "MAN/brake/MAN_5t_BrakeSimple",
        "MAN/driveline/MAN_5t_DrivelineSimple",
        "MAN/driveline/MAN_5t_DrivelineSimpleXWD",
        "truck/json/truck_Chassis",
        "truck/json/truck_FrontSolidThreeLinkAxle",
        "truck/json/truck_RearSolidThreeLinkAxle",
        "truck/json/truck_RotaryArm",
        "truck/json/truck_Wheel",
        "truck/json/truck_BrakeSimple",
        "truck/json/truck_DrivelineSimpleXWD",
    )
}

fn scene() -> (System, Train, Couplings) {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    (world, Train::default(), Couplings::default())
}

// Left spindle and steering ball Y coordinates in the suspension frame.
const MAN_Y: [f64; 2] = [1.035, -0.217];
const TRUCK_Y: [f64; 2] = [1.185, -0.067];

fn check_axle(
    world: &System,
    axle: &Axle,
    steering: Option<Steering>,
    x: f64,
    [half_track, ball_y]: [f64; 2],
) {
    let Axle::Truck(truck) = axle else { panic!() };
    for (id, y) in truck.spindles.into_iter().zip([half_track, -half_track]) {
        assert!((world.body(id).unwrap().position - Vec3::new(x, y, 0.)).norm() < 1e-10);
    }
    assert_eq!(truck.steering.is_some(), steering.is_some());
    if let Some(linkage) = &truck.steering {
        let Steering::Rotary(arm) = steering.unwrap() else {
            panic!()
        };
        let Joint::Anchored {
            a,
            b,
            local_b,
            rotation: Rotation::LockSpherical { .. },
            ..
        } = world.joints[linkage.draglink_ball]
        else {
            panic!()
        };
        assert_eq!((a, b), (linkage.draglink, arm.link));
        let ball = world.body(b).unwrap().point_to_world(local_b);
        assert!((ball - Vec3::new(x + 0.741, ball_y, 0.089)).norm() < 1e-10);
    }
}

#[test]
fn man_5t_uses_the_weighted_two_axle_drive() {
    let files = parts();
    assert!(XwdVehicleSpec::from_json(MAN5, &files).is_none());
    let spec = SimpleVehicleSpec::from_json(MAN5, &files).unwrap();
    let (mut world, mut train, mut links) = scene();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [4., 4., 8., 8.],
        )
        .unwrap();
    assert_eq!(car.wheelbase, 4.5);
    check_axle(&world, &car.front, Some(car.steering), 0., MAN_Y);
    check_axle(&world, &car.rear, None, -4.5, MAN_Y);
    let [fl, fr] = car.front.shafts();
    let [rl, rr] = car.rear.shafts();
    assert_eq!(car.line.axles, [fl, fr, rl, rr]);
    let (speed, torque) = car.line.apply(&mut train, 100.).unwrap();
    assert!((speed + 1.67).abs() < 1e-12);
    assert_eq!(torque.unwrap(), [66., 66., 134., 134.]);
}

fn check_xwd(
    spec: XwdVehicleSpec,
    positions: &[f64],
    wheelbase: f64,
    lateral: [f64; 2],
    limits: &[f64],
    driven: &[usize],
) {
    let (mut world, mut train, mut links) = scene();
    let n = positions.len();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            &vec![2.; 2 * n],
        )
        .unwrap();
    assert_eq!(car.axles.len(), n);
    assert_eq!(car.wheelbase, wheelbase);
    assert_eq!(car.wheels.len(), 2 * n);
    assert_eq!(car.brakes.len(), 2 * n);
    assert!(car.brakes.iter().all(|b| matches!(b, WheelBrake::Hub(_))));
    assert_eq!(car.driven, driven);
    assert_eq!(car.line.bias, 2.);
    assert_eq!(
        car.line.axles,
        driven
            .iter()
            .flat_map(|&i| car.axles[i].shafts())
            .collect::<Vec<_>>()
    );
    assert_eq!(car.steering.len(), limits.len());
    for (i, &x) in positions.iter().enumerate() {
        assert_eq!(car.steering_indices[i], (i < limits.len()).then_some(i));
        check_axle(
            &world,
            &car.axles[i],
            car.steering.get(i).copied(),
            x,
            lateral,
        );
    }
    let (speed, torques) = car.line.apply(&mut train, 12.).unwrap();
    assert!((speed + 2.).abs() < 1e-12);
    assert_eq!(torques, vec![6. / driven.len() as f64; 2 * driven.len()]);
    for arm in &car.steering {
        assert!(set_steering(&mut world, arm.actuator(), 0.0001));
    }
    links.step(&mut world, &mut train, 0.0001).unwrap();
    for (arm, limit) in car.steering.iter().zip(limits) {
        let angle = steering_state(&world, arm.actuator()).unwrap().displacement;
        let expected = -0.0001 * limit.to_radians();
        assert!((angle - expected).abs() < 1e-8, "{angle} vs {expected}");
    }
}

#[test]
fn man_7t_and_10t_drive_all_axles_and_use_their_own_rotary_arm_limits() {
    let files = parts();
    // The 7t title says 6x4, but its explicit driven list includes the front axle.
    check_xwd(
        XwdVehicleSpec::from_json(MAN7, &files).unwrap(),
        &[0., -3.8, -5.2],
        4.5,
        MAN_Y,
        &[39.],
        &[0, 1, 2],
    );
    check_xwd(
        XwdVehicleSpec::from_json(MAN10, &files).unwrap(),
        &[0., -1.93, -5.6, -7.],
        6.3,
        MAN_Y,
        &[39., 28.37],
        &[0, 1, 2, 3],
    );
}

#[test]
fn truck_6x4_needs_explicit_contact_omission_and_drives_only_the_rear_pair() {
    let files = parts();
    assert!(XwdVehicleSpec::from_json(TRUCK, &files).is_none());
    check_xwd(
        XwdVehicleSpec::from_json_without_contact(TRUCK, &files).unwrap(),
        &[0., -5.946, -7.848],
        6.897,
        TRUCK_Y,
        &[49.],
        &[1, 2],
    );
}

#[test]
fn nonadjacent_driven_axles_exclude_intermediate_speeds_and_preserve_their_loads() {
    let text = MAN10.replace("[ 0, 1, 2, 3 ]", "[ 0, 3 ]");
    let spec = XwdVehicleSpec::from_json(&text, &parts()).unwrap();
    let (mut world, mut train, mut links) = scene();
    let spin = [1., 3., 50., 50., 75., 75., 9., 7.];
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            &spin,
        )
        .unwrap();
    let shafts: Vec<_> = car.axles.iter().flat_map(Axle::shafts).collect();
    for &id in &shafts {
        train.shafts[id].torque = 42.;
    }
    let loads = |train: &Train| {
        shafts
            .iter()
            .map(|&i| train.shafts[i].torque)
            .collect::<Vec<_>>()
    };
    assert_eq!(
        car.line.apply(&mut train, 18.),
        Some((-5., vec![6., 3., 3., 6.]))
    );
    assert_eq!(loads(&train), [-6., -3., 42., 42., 42., 42., -3., -6.]);
    assert!(car.line.release(&mut train));
    assert_eq!(loads(&train), [0., 0., 42., 42., 42., 42., 0., 0.]);
}

#[test]
fn invalid_xwd_layout_and_late_wheel_error_leave_the_existing_truck_unchanged() {
    let files = parts();
    for indices in ["[]", "[ 0, 0 ]", "[ 2, 1 ]", "[ 0, 3 ]", "[ 1.5 ]"] {
        let text = MAN7.replace("[ 0, 1, 2 ]", indices);
        assert!(
            XwdVehicleSpec::from_json(&text, &files).is_none(),
            "{indices}"
        );
    }
    let rear_steering = MAN7.replace(
        r#""Suspension Location": [ -3.8, 0, 0 ],"#,
        r#""Suspension Location": [ -3.8, 0, 0 ], "Steering Index": 0,"#,
    );
    assert!(XwdVehicleSpec::from_json(&rear_steering, &files).is_none());
    let mut spec = XwdVehicleSpec::from_json(MAN7, &files).unwrap();
    let (mut world, mut train, mut links) = scene();
    let spin = [0.; 6];
    spec.install(
        &mut world,
        &mut train,
        &mut links,
        Frame::IDENTITY,
        0.,
        &spin,
    )
    .unwrap();
    let before = links.checkpoint(&world, &train).unwrap();
    let mut reject = |spec: &XwdVehicleSpec, spin: &[f64]| {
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
        assert_eq!(before, links.checkpoint(&world, &train).unwrap());
    };
    reject(&spec, &[0.; 5]);
    spec.line = f64::NAN;
    reject(&spec, &spin);
    spec.line = 2.;
    spec.driven[2] = 1;
    reject(&spec, &spin);
    spec.driven[2] = 2;
    spec.axles[2].wheels[1].mass = -1.;
    reject(&spec, &spin);
}
