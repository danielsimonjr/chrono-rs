//! The wheeled vehicle classes CityBus_Vehicle, HMMWV_VehicleFull,
//! HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle, read from
//! their descriptions in [chrono_rs::vehicle_models], whose `Input File` keys
//! name the descriptions of their parts in the other tables, by the existing
//! ShaftVehicleSpec reader, and installed at the origin. Generator:
//! src/tests/rust/models-vehicles.sh, which initializes each C++ vehicle at the
//! origin. models-vehicles.csv: variant, total mass of the bodies [kg],
//! wheelbase [m], minimum turning radius [m], maximum steering angle [rad],
//! number of axles, steering link position xyz [m], driven axle indexes as
//! compiled (-1 for none). models-vehicles-wheels.csv: variant, axle, wheel (0
//! left, 1 right, 2 outer left, 3 outer right), spindle position xyz and wheel
//! position xyz [m], kind (0 simple, 1 shafts) and maximum torque [N.m] of the
//! brake of its side as compiled. The turning radius and steering angle are
//! compared with the description keys, which the readers do not use; the
//! brakes with the description that [chrono_rs::vehicle_models::wheeled_json]
//! gives with `compiled_quirks`.
//!
//! UAZBUS_Vehicle connects both differentials of its 4WD driveline to the rear
//! axle (UAZBUS_Vehicle.cpp:127); its description drives axles 0 and 1, the
//! documented default, because the readers require one index per axle in
//! order. The positions and masses do not depend on it. It also builds the
//! front brake classes on its rear axle (UAZBUS_Vehicle.cpp:89-90, 95-96);
//! the description has the rear classes, and
//! [chrono_rs::vehicle_models::wheeled_json] gives the compiled brakes with
//! `compiled_quirks`.
//!
//! Tolerance, declared before the comparison: 1e-12 relative to
//! max(1, |value|), for positions that the port computes from the same
//! hardpoints and for the mass sum.
use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    vehicle_models,
    wheeled::{BrakePart, ShaftVehicle, ShaftVehicleSpec},
};
use std::collections::BTreeMap;

const TOLERANCE: f64 = 1e-12;
/// Descriptions of the variants, in the order of the generator.
const VARIANTS: [&str; 7] = [
    "CityBus_Vehicle",
    "HMMWV_VehicleFull",
    "HMMWV_VehicleFull_RWD_Shafts_RackPinion",
    "HMMWV_VehicleReduced",
    "mrole_VehicleReduced",
    "UAZBUS_Vehicle",
    "UAZBUS_Vehicle_Shafts",
];

fn rows(text: &str) -> Vec<Vec<f64>> {
    text.lines()
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// The spec of a variant; `compiled_quirks` gives the parts that the class builds.
fn spec(name: &str, compiled_quirks: bool) -> ShaftVehicleSpec {
    let text = vehicle_models::wheeled_json(name, compiled_quirks).unwrap();
    let mut files = vehicle_models::input_files(name).unwrap();
    for brake in ["UAZBUS_BrakeSimpleFront", "UAZBUS_BrakeShaftsFront"] {
        if text.contains(brake) {
            files.insert(brake, vehicle_models::json(brake).unwrap());
        }
    }
    let parts: BTreeMap<&str, &str> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    ShaftVehicleSpec::from_json(&text, &parts).unwrap()
}

/// The number that follows `"key":` in a description.
fn number(text: &str, key: &str) -> f64 {
    let start = text.find(&format!("\"{key}\":")).unwrap() + key.len() + 3;
    let rest = &text[start..];
    rest[..rest.find([',', '}']).unwrap()].parse().unwrap()
}

fn install(spec: &ShaftVehicleSpec) -> (System, ShaftVehicle) {
    let mut world = System::new(Vec3::ZERO);
    let (mut train, mut links) = (Train::default(), Couplings::default());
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
    (world, car)
}

#[test]
fn model_vehicles_match_cpp() {
    let vehicles = rows(include_str!("models-vehicles.csv"));
    let wheels = rows(include_str!("models-vehicles-wheels.csv"));
    assert_eq!(vehicles.len(), VARIANTS.len());
    let mut worst = 0_f64;
    let mut close = |actual: f64, expected: f64, label: &str| {
        let err = (actual - expected).abs() / expected.abs().max(1.);
        worst = worst.max(err);
        assert!(err < TOLERANCE, "{label}: {actual} against {expected}");
    };
    let mut count = 0;
    for (n, row) in vehicles.iter().enumerate() {
        let name = VARIANTS[n];
        assert_eq!((row.len(), row[0], row[5]), (11, n as f64, 2.), "{name}");
        let (spec, compiled) = (spec(name, false), spec(name, true));
        let (world, car) = install(&spec);
        close(car.wheelbase, row[2], &format!("{name} wheelbase"));
        let text = vehicle_models::json(name).unwrap();
        close(number(&text, "Minimum Turning Radius"), row[3], name);
        close(
            number(&text, "Maximum Steering Angle (deg)").to_radians(),
            row[4],
            name,
        );
        let link = world.body(car.steering.link()).unwrap().position;
        for (k, x) in [link.x, link.y, link.z].into_iter().enumerate() {
            close(x, row[6 + k], &format!("{name} steering link {k}"));
        }
        // UAZBUS_Vehicle.cpp:127 drives the rear axle twice; the description
        // drives axles 0 and 1.
        let driven: Vec<f64> = (0..2)
            .map(|i| car.driven.get(i).map_or(-1., |&a| a as f64))
            .collect();
        let expected = if name.starts_with("UAZBUS_Vehicle") {
            assert_eq!(row[9..11], [1., 1.], "{name}");
            vec![0., 1.]
        } else {
            row[9..11].to_vec()
        };
        assert_eq!(driven, expected, "{name}");
        let mass: f64 = world.bodies().iter().map(|b| b.mass()).sum();
        close(mass, row[1], &format!("{name} mass"));
        let axles = [car.front.spindles(), car.rear.spindles()];
        for w in wheels.iter().filter(|w| w[0] == n as f64) {
            let (axle, wheel) = (w[1] as usize, w[2] as usize);
            let side = wheel % 2;
            let spindle = world.body(axles[axle][side]).unwrap().position;
            let spindle = [spindle.x, spindle.y, spindle.z];
            let id = if wheel < 2 {
                car.wheels[2 * axle + side]
            } else {
                car.outer_wheels[axle].unwrap()[side]
            };
            let position = world.wheel_state(id).unwrap().position;
            let position = [position.x, position.y, position.z];
            for k in 0..3 {
                close(
                    spindle[k],
                    w[3 + k],
                    &format!("{name} spindle {axle} {wheel} {k}"),
                );
                close(
                    position[k],
                    w[6 + k],
                    &format!("{name} wheel {axle} {wheel} {k}"),
                );
            }
            let (kind, torque) = match &compiled.axles[axle].brakes[side] {
                BrakePart::Hub(b) => (0., b.max_torque),
                BrakePart::Shaft(b) => (1., b.max_torque),
            };
            assert_eq!(kind, w[9], "{name} brake {axle} {wheel}");
            close(torque, w[10], &format!("{name} brake {axle} {wheel}"));
            count += 1;
        }
    }
    assert_eq!(count, wheels.len());
    assert_eq!(count, 30);
    eprintln!(
        "{} vehicles, {count} wheels, largest relative error {worst:e}",
        vehicles.len()
    );
}

#[test]
fn vehicle_descriptions_name_table_parts() {
    // The catalog holds exactly the classes that the description names.
    let files = vehicle_models::input_files("UAZBUS_Vehicle").unwrap();
    assert_eq!(
        files.keys().copied().collect::<Vec<_>>(),
        [
            "UAZBUS_BrakeSimpleFront",
            "UAZBUS_BrakeSimpleRear",
            "UAZBUS_Chassis",
            "UAZBUS_Driveline4WD",
            "UAZBUS_LeafspringAxle",
            "UAZBUS_RotaryArm",
            "UAZBUS_ToeBarLeafspringAxle",
            "UAZBUS_Wheel"
        ]
    );
    assert!(vehicle_models::input_files("UAZBUS_Unknown").is_none());
    // A part missing from the catalog, or a repeated driven axle as compiled
    // in UAZBUS_Vehicle.cpp, is rejected.
    let text = vehicle_models::json("UAZBUS_Vehicle").unwrap();
    let mut parts: BTreeMap<&str, &str> = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    assert!(ShaftVehicleSpec::from_json(&text, &parts).is_some());
    let twice = text.replace(
        "\"Suspension Indexes\":[0.0,1.0]",
        "\"Suspension Indexes\":[1.0,1.0]",
    );
    assert_ne!(twice, text);
    assert!(ShaftVehicleSpec::from_json(&twice, &parts).is_none());
    // The rear brakes: the rear classes by default, the front classes of
    // UAZBUS_Vehicle.cpp with compiled_quirks.
    let torques = |text: &str| {
        let spec = ShaftVehicleSpec::from_json(text, &parts).unwrap();
        spec.axles.map(|a| match &a.brakes[0] {
            BrakePart::Hub(b) => b.max_torque,
            BrakePart::Shaft(_) => f64::NAN,
        })
    };
    let quirk = vehicle_models::wheeled_json("UAZBUS_Vehicle", true).unwrap();
    assert_eq!(
        vehicle_models::wheeled_json("UAZBUS_Vehicle", false).unwrap(),
        text
    );
    assert_eq!(text.matches("UAZBUS_BrakeSimpleRear").count(), 2);
    assert_eq!(quirk.matches("UAZBUS_BrakeSimpleFront").count(), 4);
    assert_eq!(torques(&text), [1600., 1500.]);
    assert_eq!(torques(&quirk), [1600., 1600.]);
    let shafts = vehicle_models::wheeled_json("UAZBUS_Vehicle_Shafts", true).unwrap();
    assert_eq!(shafts.matches("UAZBUS_BrakeShaftsFront").count(), 4);
    // Other classes have no quirk to give.
    assert_eq!(
        vehicle_models::wheeled_json("CityBus_Vehicle", true),
        vehicle_models::json("CityBus_Vehicle")
    );
    assert!(vehicle_models::wheeled_json("UAZBUS_Unknown", true).is_none());
    parts.remove("UAZBUS_RotaryArm");
    assert!(ShaftVehicleSpec::from_json(&text, &parts).is_none());
}
