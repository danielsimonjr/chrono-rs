//! `WheeledVehicle::GetMinTurningRadius` and `GetMaxSteeringAngle` of the
//! JSON HMMWV and four variants of its vehicle file, against
//! `vehicle-steering-limits.csv` from
//! `src/tests/rust/vehicle-steering-limits.sh`.

use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    wheeled::{VehicleSpec, WheeledVehicle},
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

fn data(path: &str) -> String {
    std::fs::read_to_string(format!(
        "{}/../data/vehicle/hmmwv/{path}.json",
        env!("CARGO_MANIFEST_DIR")
    ))
    .unwrap()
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

#[test]
fn limits_match_the_compiled_vehicle() {
    let rows: Vec<Vec<f64>> = include_str!("vehicle-steering-limits.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 5);
    // A turned and raised pose must not change the estimate.
    let poses = [
        Frame::new(Vec3::new(0., 0., 0.5), Quat::IDENTITY),
        Frame::new(Vec3::new(3., -2., 1.), Quat::from_axis_angle(Vec3::Z, 0.7)),
    ];
    for (n, row) in rows.iter().enumerate() {
        assert_eq!(row[0], n as f64);
        let spec = spec(&variant(n)).unwrap();
        assert_eq!(spec.wheelbase, row[3]);
        for pose in poses {
            let car = install(&spec, pose);
            let radius = car.min_turning_radius();
            assert!(
                (radius - row[1]).abs() <= RADIUS,
                "variant {n}: radius {radius} against {}",
                row[1]
            );
            let bound = match n {
                0 | 1 => DECLARED_ANGLE,
                _ => ESTIMATED_ANGLE,
            };
            match car.max_steering_angle() {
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
fn invalid_limits_are_rejected() {
    let text = variant(0);
    for (old, new) in [
        (RADIUS_LINE, "  \"Minimum Turning Radius\": 0,\n"),
        (RADIUS_LINE, "  \"Minimum Turning Radius\": -7.62,\n"),
        (RADIUS_LINE, "  \"Minimum Turning Radius\": \"7.62\",\n"),
        (ANGLE_LINE, "  \"Maximum Steering Angle (deg)\": 0,\n"),
        (ANGLE_LINE, "  \"Maximum Steering Angle (deg)\": -30.23,\n"),
        (ANGLE_LINE, "  \"Maximum Steering Angle (deg)\": [30.23],\n"),
    ] {
        assert!(spec(&text.replace(old, new)).is_none(), "{new}");
    }
    // The valid file still loads, so the rejections above come from the edits.
    assert!(spec(&text).is_some());
}
