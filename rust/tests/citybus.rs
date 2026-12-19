//! Dual wheels share each rear spindle's rotation and inertia in ChAxle.
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    wheeled::{Steering, VehicleSpec},
};
use std::collections::BTreeMap;

macro_rules! parts {
    ($($name:literal),+) => {
        BTreeMap::from([$((concat!("citybus/", $name, ".json"), include_str!(concat!("../../data/vehicle/citybus/", $name, ".json")))),+])
    };
}

const BUS: &str = include_str!("../../data/vehicle/citybus/vehicle/CityBus_Vehicle.json");

fn files() -> BTreeMap<&'static str, &'static str> {
    parts!(
        "chassis/CityBus_Chassis",
        "suspension/CityBus_ToeLeafspringAxle",
        "suspension/CityBus_LeafspringAxle",
        "wheel/CityBus_Wheel",
        "brake/CityBus_BrakeSimple",
        "steering/CityBus_RotaryArm",
        "driveline/CityBus_Driveline2WD"
    )
}

#[test]
fn six_rims_have_four_hubs_and_mirrored_offsets() {
    let model = VehicleSpec::from_json(BUS, &files()).unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let frame = Frame::new(Vec3::new(1., -3., 2.), Quat::from_axis_angle(Vec3::Z, 0.75));
    let bus = model
        .install(
            &mut world,
            &mut train,
            &mut links,
            frame,
            0.,
            [1., 2., 3., 4.],
        )
        .unwrap();
    assert!(matches!(bus.steering, Steering::Rotary(_)));
    assert_eq!(bus.wheels, [0, 1, 2, 3]);
    assert_eq!(bus.outer_wheels, [None, Some([4, 5])]);
    assert_eq!(bus.driven, [1]);
    for (i, sign) in [1., -1.].into_iter().enumerate() {
        let spindle = world.body(bus.rear.spindles()[i]).unwrap();
        assert!((spindle.mass() - 120.2905).abs() < 1e-10);
        assert!((spindle.inertia - Vec3::new(1.4700752, 1.7422912, 1.4700752)).norm() < 1e-10);
        for (id, offset) in [
            (bus.wheels[2 + i], -0.16764),
            (bus.outer_wheels[1].unwrap()[i], 0.16764),
        ] {
            let wheel = world.wheel_state(id).unwrap();
            let expected = Vec3::new(-7.184, sign * (0.93986 + offset), 0.545);
            assert!((wheel.position - frame.transform_point(expected)).norm() < 1e-10);
            assert!((wheel.omega - [3., 4.][i]).abs() < 1e-10);
        }
    }
    let bytes = links.checkpoint(&world, &train).unwrap();
    let (mut copy, mut bodies, mut shafts) = Couplings::restore(&bytes).unwrap();
    links.step(&mut world, &mut train, 0.0001).unwrap();
    copy.step(&mut bodies, &mut shafts, 0.0001).unwrap();
    assert_eq!(
        copy.checkpoint(&bodies, &shafts),
        links.checkpoint(&world, &train)
    );
}

#[test]
fn invalid_wheel_layouts_are_rejected_and_late_failures_are_atomic() {
    let files = files();
    for bad in [
        BUS.replace("0.33528", "0"),
        BUS.replace("0.33528", "-0.1"),
        BUS.replace("\"Wheel Separation\": 0.33528,", ""),
        BUS.replace("Right Outside Wheel Input File", "Right Wheel Input File"),
        BUS.replace(
            "\"Wheel Separation\"",
            "\"Left Wheel Input File\": \"citybus/wheel/CityBus_Wheel.json\", \"Wheel Separation\"",
        ),
    ] {
        assert!(VehicleSpec::from_json(&bad, &files).is_none());
    }
    let mut model = VehicleSpec::from_json(BUS, &files).unwrap();
    let mut world = System::new(Vec3::ZERO);
    let mut train = Train::default();
    let mut links = Couplings::default();
    let before = links.checkpoint(&world, &train).unwrap();
    model.axles[1].dual.as_mut().unwrap().outer[1].mass = -1.;
    assert!(model
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4]
        )
        .is_none());
    assert_eq!(links.checkpoint(&world, &train).unwrap(), before);
}
