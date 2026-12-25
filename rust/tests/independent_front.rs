//! Steerable MacPherson and multi-link installations use the same hardpoints
//! in both axles, but only the front tie rods follow the Pitman steering link.
#[path = "common/motor.rs"]
mod motor;
use chrono_rs::{
    coupled::Couplings,
    joints::{Joint, Mode, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, VehicleSpec},
};
use std::collections::BTreeMap;

macro_rules! generic {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/generic/", $path, ".json"))
    };
}
macro_rules! parts {
    ($($path:literal),+ $(,)?) => {
        BTreeMap::from([$((concat!("generic/", $path, ".json"), generic!($path))),+])
    };
}

struct Geometry {
    spindle: Vec3,
    inner: Vec3,
    outer: Vec3,
}

fn exercise(manifest: &str, geometry: Geometry) {
    let files = parts!(
        "chassis/Chassis",
        "suspension/MacPhersonStrut",
        "suspension/MultiLink",
        "steering/PitmanArm",
        "wheel/WheelSimple",
        "brake/BrakeSimple",
        "driveline/Driveline2WD",
    );
    let spec = VehicleSpec::from_json(manifest, &files).unwrap();
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let frame = Frame::new(
        Vec3::new(-4., 2., 1.),
        Quat::from_axis_angle(Vec3::Z, 0.72) * Quat::from_axis_angle(Vec3::Y, -0.18),
    );
    let spin = [3., 4., 5., 6.];
    let car = spec
        .install(&mut world, &mut train, &mut links, frame, 2., spin)
        .unwrap();
    assert_eq!(car.driven, [1]);
    for (index, axle) in [&car.front, &car.rear].into_iter().enumerate() {
        let (uprights, rods, supports) = match axle {
            Axle::Strut(a) => (a.uprights, a.tierods.map(Option::unwrap), a.lower),
            Axle::Multi(a) => (a.uprights, a.tierods.map(Option::unwrap), a.trailing),
            _ => panic!("unexpected suspension"),
        };
        assert_eq!(axle.antiroll_supports(), Some(supports));
        let mount = Vec3::new([1.25, -1.25][index], 0., -0.21);
        let inner_body = [car.steering.link(), car.chassis.body][index];
        for (i, side) in [1., -1.].into_iter().enumerate() {
            let point = |p: Vec3| frame.transform_point(mount + Vec3::new(p.x, side * p.y, p.z));
            let spindle = world.body(axle.spindles()[i]).unwrap();
            assert!((spindle.position - point(geometry.spindle)).norm() < 1e-10);
            let omega = spin[2 * index + i];
            assert!(
                (spindle.angular_velocity - frame.rotation.rotate(Vec3::Y) * omega).norm() < 1e-10
            );
            assert!((train.shafts[axle.shafts()[i]].speed + omega).abs() < 1e-10);
            let Joint::DistanceAt {
                a,
                b,
                local_a,
                local_b,
                length,
                mode: Mode::Rod,
            } = world.joints[rods[i]]
            else {
                panic!("expected tie rod");
            };
            assert_eq!((a, b), (inner_body, uprights[i]));
            let inner = world.body(a).unwrap().point_to_world(local_a);
            let outer = world.body(b).unwrap().point_to_world(local_b);
            assert!((inner - point(geometry.inner)).norm() < 1e-10);
            assert!((outer - point(geometry.outer)).norm() < 1e-10);
            assert!((length - (geometry.inner - geometry.outer).norm()).abs() < 1e-10);
        }
    }

    // Reverse the Pitman input from identical initial states to isolate
    // steering response from suspension preload and bump steer.
    let steer = |sign: f64| {
        let (mut world, mut train, mut links) = (world.clone(), train.clone(), links.clone());
        let actuator = car.steering.actuator();
        let mut motor = motor::Motor::new(0.0001);
        for i in 1..=6 {
            let input = sign * f64::from(i) * 0.0001;
            assert!(set_steering(&mut world, actuator, input));
            links.step(&mut world, &mut train, 0.0001).unwrap();
            motor.step(-input * 30_f64.to_radians());
        }
        let state = steering_state(&world, actuator).unwrap();
        assert!((state.displacement - motor.angle).abs() < 1e-7);
        let inverse = car
            .chassis
            .reference_frame(&world)
            .unwrap()
            .rotation
            .conjugate();
        [&car.front, &car.rear].map(|axle| {
            axle.spindles().map(|id| {
                let axis = inverse.rotate(world.body(id).unwrap().direction_to_world(Vec3::Y));
                (-axis.x).atan2(axis.y)
            })
        })
    };
    let left = steer(1.);
    let right = steer(-1.);
    for side in 0..2 {
        let front = left[0][side] - right[0][side];
        let rear = left[1][side] - right[1][side];
        assert!(
            front > 1e-4 && rear.abs() < 0.05 * front,
            "front {front}, rear {rear}"
        );
    }
}

#[test]
fn macpherson_pitman_steers_only_front() {
    exercise(
        generic!("vehicle/Vehicle_MacPhersonStruts"),
        Geometry {
            spindle: Vec3::new(-0.04000403, 1.09999965, -0.02602507),
            inner: Vec3::new(-0.300, 0.520, -0.059),
            outer: Vec3::new(-0.2373756, 0.89495045, -0.01605418),
        },
    );
}

#[test]
fn multi_link_pitman_steers_only_front() {
    exercise(
        generic!("vehicle/Vehicle_MultiLinks"),
        Geometry {
            spindle: Vec3::new(0., 0.950, 0.),
            inner: Vec3::new(-0.257, 0.320, -0.116),
            outer: Vec3::new(-0.144, 0.862, -0.056),
        },
    );
}
