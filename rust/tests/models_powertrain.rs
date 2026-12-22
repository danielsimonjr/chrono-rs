//! Replay of the EngineSimpleMap and AutomaticTransmissionSimpleMap classes of
//! the HMMWV, Sedan and CityBus models in a ChPowertrainAssembly. Generator:
//! src/tests/rust/models-powertrain.sh. Columns: variant (0 HMMWV, 1 Sedan,
//! 2 CityBus), step, drive mode (0 forward, 1 neutral, 2 reverse), throttle,
//! driveshaft speed [rad/s], then gear, gear ratio, motorshaft speed [rad/s],
//! engine torque [N.m] and driveshaft torque [N.m]. Each pair is built from its
//! descriptions in [chrono_rs::vehicle_models]. models-powertrain-shift.csv holds
//! rows 1e-9 (relative) on each side of every shift point.
//!
//! Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|).
//! The descriptions hold speeds in RPM, as the templates read them, so the
//! map knots and shift points differ from the class by the rounding of one RPM
//! conversion (1.2e-14 relative in the C++ round trip of the generator).
//! Gears are compared exactly.
use chrono_rs::{
    powertrain::{ConfiguredPowertrain, DriveMode},
    vehicle_models,
};

const COLUMNS: usize = 10;
const TOLERANCE: f64 = 1e-11;
const VARIANTS: [&str; 3] = ["HMMWV", "Sedan", "CityBus"];

fn powertrain(prefix: &str) -> ConfiguredPowertrain {
    let engine = vehicle_models::json(&format!("{prefix}_EngineSimpleMap")).unwrap();
    let gearbox =
        vehicle_models::json(&format!("{prefix}_AutomaticTransmissionSimpleMap")).unwrap();
    ConfiguredPowertrain::from_json(&engine, &gearbox).unwrap()
}

// Replay a table and return the number of forward gear changes.
fn replay(text: &str) -> usize {
    let mut worst = 0_f64;
    let mut variant = usize::MAX;
    let mut seen = Vec::new();
    let mut power = None;
    let mut shifts = 0;
    for (n, line) in text.lines().enumerate() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), COLUMNS, "row {n}");
        if row[0] as usize != variant {
            variant = row[0] as usize;
            seen.push(variant);
            power = Some(powertrain(VARIANTS[variant]));
        }
        let p = power.as_mut().unwrap();
        let mode = [DriveMode::Forward, DriveMode::Neutral, DriveMode::Reverse][row[2] as usize];
        let before = p.gear();
        let out = p.synchronize(row[4], row[3], mode).unwrap();
        shifts += usize::from(mode == DriveMode::Forward && before > 0 && p.gear() != before);
        assert_eq!(
            p.gear(),
            row[5] as i32,
            "{} row {n}: gear",
            VARIANTS[variant]
        );
        let actual = [
            out.ratio,
            out.motor_speed,
            out.motor_torque,
            out.shaft_torque,
        ];
        for (i, a) in actual.iter().enumerate() {
            let e = row[6 + i];
            let err = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(err);
            assert!(
                err < TOLERANCE,
                "{} row {n} column {}: {a} against {e}",
                VARIANTS[variant],
                6 + i
            );
        }
    }
    assert_eq!(seen, vec![0, 1, 2]);
    eprintln!(
        "{} rows, {shifts} shifts, largest relative error {worst:e}",
        text.lines().count()
    );
    shifts
}

#[test]
fn model_powertrains_match_cpp() {
    // The sweep shifts up and down through the forward gears of all three.
    assert_eq!(replay(include_str!("models-powertrain.csv")), 70);
}

#[test]
fn model_shift_points_match_cpp() {
    // Five upshifts and five downshifts of each gearbox.
    assert_eq!(replay(include_str!("models-powertrain-shift.csv")), 30);
}

#[test]
fn descriptions_reject_a_missing_class() {
    assert!(vehicle_models::json("Sedan_EngineShafts").is_none());
    let engine = vehicle_models::json("Sedan_EngineSimpleMap").unwrap();
    let tire = vehicle_models::json("Sedan_TMeasyTire").unwrap();
    assert!(ConfiguredPowertrain::from_json(&engine, &tire).is_none());
}
