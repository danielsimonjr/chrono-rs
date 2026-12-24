//! `WheeledVehicle::GetMinTurningRadius` and `GetMaxSteeringAngle` of the
//! JSON HMMWV and eight variants of its vehicle file, of the three-axle
//! generic vehicle and of the MTV walking-beam vehicle, with and without a
//! declared angle, against `vehicle-steering-limits.csv` from
//! `src/tests/rust/vehicle-steering-limits.sh`. WheeledVehicle::Create keeps
//! any number: a zero or negative radius or angle too.

use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    wheeled::{MultiAxleSpec, VehicleSpec, WalkingBeamSpec, WheeledVehicle},
};
use std::collections::BTreeMap;

// Tolerances, declared before the comparison. The radius is copied from the
// file or the default, so it must match exactly. A declared angle is the same
// product of the degrees and pi / 180; the estimate takes the track from the
// installed spindles, which carry roundoff of the chassis transform.
const RADIUS: f64 = 0.;
const DECLARED_ANGLE: f64 = 0.;
const ESTIMATED_ANGLE: f64 = 1e-14;

const RADIUS_LINE: &str = "  \"Minimum Turning Radius\": 7.62,\n";
const ANGLE_LINE: &str = "  \"Maximum Steering Angle (deg)\": 30.23,\n";

fn file(path: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
}

fn data(path: &str) -> String {
    file(&format!("hmmwv/{path}"))
}

/// Parts of the three-axle generic vehicle and of the MTV.
const THREE: [&str; 7] = [
    "generic/chassis/Chassis",
    "generic/suspension/MacPhersonStrut",
    "generic/suspension/SolidAxle",
    "generic/steering/PitmanArm",
    "generic/wheel/WheelSimple",
    "generic/brake/BrakeSimple",
    "generic/driveline/Driveline4WD",
];
const MTV: [&str; 11] = [
    "mtv/chassis/FMTV_Chassis",
    "mtv/chassis/MTV_RearChassis",
    "mtv/chassis/MTV_ChassisConnector",
    "mtv/chassis/MTV_Balancer",
    "mtv/suspension/FMTV_ToeBarLeafSpringAxle",
    "mtv/suspension/MTV_SolidThreeLinkAxleF",
    "mtv/suspension/MTV_SolidThreeLinkAxleR",
    "mtv/wheel/FMTV_Wheel",
    "mtv/brake/FMTV_BrakeShafts",
    "mtv/driveline/FMTV_Driveline4WD",
    "mtv/steering/FMTV_RotaryArm",
];
/// MTV_Solid3LinkAxle1.cpp and 2.cpp: the rear JSON spindles have no inertia.
const MTV_SPINDLE: Vec3 = Vec3::new(0.2700752, 0.4822912, 0.2700752);
const THREE_ANGLE: &str = "  \"Maximum Steering Angle (deg)\": 25,\n";
const MTV_ANGLE: &str = "  \"Maximum Steering Angle (deg)\": 0.43,\n";

fn catalog(names: &[&str]) -> Vec<(String, String)> {
    names
        .iter()
        .map(|p| (format!("{p}.json"), file(p)))
        .collect()
}

const PARTS: [&str; 8] = [
    "chassis/HMMWV_Chassis",
    "steering/HMMWV_PitmanArm",
    "suspension/HMMWV_DoubleWishboneFront",
    "suspension/HMMWV_DoubleWishboneRear",
    "wheel/HMMWV_Wheel",
    "brake/HMMWV_BrakeSimple_Front",
    "brake/HMMWV_BrakeSimple_Rear",
    "driveline/HMMWV_Driveline4WD",
];

/// The vehicle file of each generator variant.
fn variant(n: usize) -> String {
    let text = data("vehicle/HMMWV_Vehicle_4WD");
    assert_eq!(text.matches(RADIUS_LINE).count(), 1);
    assert_eq!(text.matches(ANGLE_LINE).count(), 1);
    match n {
        0 => text,
        1 => text.replace(RADIUS_LINE, ""),
        2 => text.replace(ANGLE_LINE, ""),
        3 => text.replace(RADIUS_LINE, "").replace(ANGLE_LINE, ""),
        4 => text
            .replace(ANGLE_LINE, "")
            .replace(RADIUS_LINE, "  \"Minimum Turning Radius\": 2,\n"),
        5 => text.replace(RADIUS_LINE, "  \"Minimum Turning Radius\": 0,\n"),
        6 => text.replace(RADIUS_LINE, "  \"Minimum Turning Radius\": -7.62,\n"),
        7 => text.replace(ANGLE_LINE, "  \"Maximum Steering Angle (deg)\": 0,\n"),
        8 => text.replace(ANGLE_LINE, "  \"Maximum Steering Angle (deg)\": -30.23,\n"),
        _ => unreachable!(),
    }
}

fn spec(text: &str) -> Option<VehicleSpec> {
    let texts: Vec<(String, String)> = PARTS
        .iter()
        .map(|p| (format!("hmmwv/{p}.json"), data(p)))
        .collect();
    let parts: BTreeMap<&str, &str> = texts
        .iter()
        .map(|(k, v)| (k.as_str(), v.as_str()))
        .collect();
    VehicleSpec::from_json(text, &parts)
}

fn install(spec: &VehicleSpec, frame: Frame) -> WheeledVehicle {
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    WheeledVehicle::install(spec, None, (&mut world, &mut train, &mut links), frame, 0.).unwrap()
}

/// Radius and angle of variant `n` installed at `pose`, with the wheelbase of its spec.
fn limits(n: usize, pose: Frame) -> (f64, Option<f64>, f64) {
    let mut world = System::new(-9.81 * Vec3::Z);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    match n {
        0..=8 => {
            let spec = spec(&variant(n)).unwrap();
            let car = install(&spec, pose);
            (
                car.min_turning_radius(),
                car.max_steering_angle(),
                spec.wheelbase,
            )
        }
        9 | 10 => {
            let texts = catalog(&THREE);
            let parts = texts
                .iter()
                .map(|(k, v)| (k.as_str(), v.as_str()))
                .collect();
            let mut text = file("generic/vehicle/Vehicle_ThreeAxles");
            assert_eq!(text.matches(THREE_ANGLE).count(), 1);
            if n == 10 {
                text = text.replace(THREE_ANGLE, "");
            }
            let spec = MultiAxleSpec::from_json(&text, &parts).unwrap();
            let car = spec
                .install(&mut world, &mut train, &mut links, pose, 0., &[0.; 6])
                .unwrap();
            (car.turning_radius, car.steering_angle, spec.wheelbase)
        }
        11 | 12 => {
            let texts = catalog(&MTV);
            let parts = texts
                .iter()
                .map(|(k, v)| (k.as_str(), v.as_str()))
                .collect();
            let mut text = file("mtv/vehicle/MTV_Vehicle_WalkingBeam");
            assert_eq!(text.matches(MTV_ANGLE).count(), 1);
            if n == 12 {
                text = text.replace(MTV_ANGLE, "");
            }
            let spec = WalkingBeamSpec::from_json_with_spindle_inertia(&text, &parts, MTV_SPINDLE)
                .unwrap();
            let car = spec
                .install(&mut world, &mut train, &mut links, pose, 0., &[0.; 6])
                .unwrap();
            let car = car.vehicle;
            (
                car.turning_radius,
                car.steering_angle,
                spec.vehicle.wheelbase,
            )
        }
        _ => unreachable!(),
    }
}

#[test]
fn limits_match_the_compiled_vehicle() {
    let rows: Vec<Vec<f64>> = include_str!("vehicle-steering-limits.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 13);
    // A turned and raised pose must not change the estimate.
    let poses = [
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        Frame::new(Vec3::new(3., -2., 1.), Quat::from_axis_angle(Vec3::Z, 0.7)),
    ];
    for (n, row) in rows.iter().enumerate() {
        assert_eq!(row[0], n as f64);
        for pose in poses {
            let (radius, angle, wheelbase) = limits(n, pose);
            assert_eq!(wheelbase, row[3], "variant {n}");
            assert!(
                (radius - row[1]).abs() <= RADIUS,
                "variant {n}: radius {radius} against {}",
                row[1]
            );
            let bound = match n {
                0 | 1 | 5..=9 | 11 => DECLARED_ANGLE,
                _ => ESTIMATED_ANGLE,
            };
            match angle {
                Some(angle) => assert!(
                    (angle - row[2]).abs() <= bound,
                    "variant {n}: angle {angle} against {}",
                    row[2]
                ),
                None => assert!(row[2].is_nan(), "variant {n}: no angle against {}", row[2]),
            }
        }
    }
}

#[test]
fn limits_that_are_not_numbers_are_rejected() {
    let text = variant(0);
    for (old, new) in [
        (RADIUS_LINE, "  \"Minimum Turning Radius\": \"7.62\",\n"),
        (ANGLE_LINE, "  \"Maximum Steering Angle (deg)\": [30.23],\n"),
    ] {
        assert!(spec(&text.replace(old, new)).is_none(), "{new}");
    }
    // The valid file still loads, so the rejections above come from the edits.
    assert!(spec(&text).is_some());
}
