//! Complete vehicles with a push pipe, a planar Panhard axle or a Watt linkage.
#[path = "common/motor.rs"]
mod motor;
use chrono_rs::{
    axle::AxleGuidance,
    coupled::Couplings,
    joints::{Joint, Rotation, Solver},
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, ShaftVehicleSpec, Steering, WheelBrake},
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Model {
    Uaz,
    G500,
    Duro,
}

fn vehicle(model: Model) -> ShaftVehicleSpec {
    let (manifest, files) = match model {
        Model::Uaz => (
            file!("uaz/vehicle/UAZBUS_VehicleT"),
            parts!(
                "uaz/chassis/UAZBUS_Chassis",
                "uaz/suspension/UAZBUS_FrontPushPipeAxle",
                "uaz/suspension/UAZBUS_RearPushPipeAxle",
                "uaz/wheel/UAZBUS_Wheel",
                "uaz/brake/UAZBUS_BrakeSimple_Front",
                "uaz/brake/UAZBUS_BrakeSimple_Rear",
                "uaz/steering/UAZBUS_RotaryArm",
                "uaz/driveline/UAZBUS_Driveline2WD",
            ),
        ),
        Model::G500 => (
            file!("gclass/vehicle/G500_Vehicle"),
            parts!(
                "gclass/chassis/G500_Chassis",
                "gclass/suspension/G500_FrontAxle",
                "gclass/suspension/G500_RearAxle",
                "gclass/wheel/G500_Wheel",
                "gclass/brake/G500_BrakeShafts_Front",
                "gclass/brake/G500_BrakeShafts_Rear",
                "gclass/steering/G500_RotaryArm",
                "gclass/driveline/G500_Driveline4WD",
            ),
        ),
        Model::Duro => (
            file!("duro/vehicle/duro_vehicle"),
            parts!(
                "duro/chassis/duro_chassis",
                "duro/suspension/duro_toebar_dedion",
                "duro/suspension/duro_dedion_axle",
                "duro/wheels/duro_wheel",
                "duro/brakes/duro_brake_shafts",
                "duro/steering/duro_steering",
                "duro/drivelines/duro_driveline_4x4",
            ),
        ),
    };
    ShaftVehicleSpec::from_json(manifest, &files).unwrap()
}

fn exercise(model: Model) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let frame = Frame::new(
        Vec3::new(1., -2., 0.6),
        Quat::from_axis_angle(Vec3::Z, 0.37),
    );
    let car = vehicle(model)
        .install(&mut world, &mut train, &mut links, frame, 2., [5.; 4])
        .unwrap();
    let (Axle::Guided(front), Axle::Guided(rear), Steering::Rotary(arm)) =
        (&car.front, &car.rear, car.steering)
    else {
        panic!("unexpected steering or suspension for {model:?}")
    };
    // G500 declares a 2.3 m wheelbase but actually places its rear axle at -2.85 m.
    let (wheelbase, spacing) = match model {
        Model::Uaz => (2.3, 2.3),
        Model::G500 => (2.3, 2.85),
        Model::Duro => (3.88, 3.88),
    };
    assert_eq!(car.wheelbase, wheelbase);
    assert_eq!(
        car.driven,
        if model == Model::Uaz {
            vec![1]
        } else {
            vec![0, 1]
        }
    );
    for brake in car.brakes {
        assert_eq!(matches!(brake, WheelBrake::Hub(_)), model == Model::Uaz);
    }
    for (axle, x) in [(front, 0.), (rear, -spacing)] {
        let position = world.body(axle.base.tube).unwrap().position;
        assert!((frame.inverse_transform_point(position) - x * Vec3::X).norm() < 1e-10);
        match &axle.guidance {
            AxleGuidance::Panhard(rod) => {
                assert_ne!(model, Model::Duro);
                assert_eq!(rod.bar.is_some(), model == Model::G500);
            }
            AxleGuidance::DeDion(_) => assert_eq!(model, Model::Duro),
        }
    }

    assert!(rear.base.steering.is_none());
    let bar = front.base.steering.unwrap();
    let (side, point) = if model == Model::Duro {
        (1, Vec3::new(0.22, -0.59, 0.1))
    } else {
        (0, Vec3::new(0., 0.5325, 0.2))
    };
    assert_eq!(bar.actuated, side);
    let Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation,
    } = world.joints[bar.draglink_knuckle]
    else {
        panic!("missing knuckle connection")
    };
    assert_eq!((a, b), (bar.draglink, bar.knuckles[side]));
    if model == Model::Duro {
        assert!(matches!(rotation, Rotation::LockSpherical { .. }));
    } else {
        assert!(matches!(rotation, Rotation::Universal { .. }));
    }
    let at = |world: &System, id, local| world.body(id).unwrap().point_to_world(local);
    assert!((at(&world, b, local_b) - frame.transform_point(point)).norm() < 1e-10);

    // Ramp steering while lifting the left front spindle. Restore mid-ramp,
    // then compare both coupled systems after applying the remaining loads.
    let input = |i| f64::from(i) * 0.0002;
    let advance = |i, world: &mut System, train: &mut Train, links: &mut Couplings| {
        assert!(set_steering(world, arm.actuator, input(i)));
        world
            .body_mut(front.base.spindles[0])
            .unwrap()
            .apply_force(9000. * Vec3::Z);
        links.step(world, train, 0.0001).unwrap();
    };
    for i in 1..=4 {
        advance(i, &mut world, &mut train, &mut links);
    }
    let bytes = links.checkpoint(&world, &train).unwrap();
    let (mut copy, mut bodies, mut shafts) = Couplings::restore(&bytes).unwrap();
    for i in 5..=8 {
        advance(i, &mut world, &mut train, &mut links);
        advance(i, &mut bodies, &mut shafts, &mut copy);
    }
    assert_eq!(
        links.checkpoint(&world, &train).unwrap(),
        copy.checkpoint(&bodies, &shafts).unwrap()
    );
    let angle = steering_state(&world, arm.actuator).unwrap().displacement;
    let mut motor = motor::Motor::new(0.0001);
    let expected = (1..=8)
        .map(|i| motor.step(-input(i) * 12.5_f64.to_radians()))
        .last();
    assert!((angle - expected.unwrap()).abs() < 1e-9);
    assert!((at(&world, a, local_a) - at(&world, b, local_b)).norm() < 1e-6);
    let tube = world.body(front.base.tube).unwrap();
    for id in front.base.spindles {
        let axis = tube.direction_to_local(world.body(id).unwrap().direction_to_world(Vec3::Y));
        assert!(
            (-axis.x).atan2(axis.y) > 1e-4,
            "{model:?} spindle axis {axis:?}"
        );
    }
    let [left, right] = front
        .base
        .springs
        .map(|id| world.spring_state(id).unwrap().length);
    assert!(left < right, "{model:?} lengths {left}, {right}");
}

#[test]
fn uaz_push_pipe_with_hub_brakes() {
    exercise(Model::Uaz);
}

#[test]
fn g500_panhard_with_integrated_antiroll_bars() {
    exercise(Model::G500);
}

#[test]
fn duro_watt_with_right_hand_drag_link() {
    exercise(Model::Duro);
}
