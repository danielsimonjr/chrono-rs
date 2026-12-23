//! Replay of the EngineSimpleMap, EngineSimple and
//! AutomaticTransmissionSimpleMap classes, and HMMWV_AutomaticTransmissionSimpleCVT,
//! of the ARTcar, BMW E90, CityBus,
//! FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee, Sedan, MAN, mrole and
//! UAZBUS models in a
//! ChPowertrainAssembly. Generator: src/tests/rust/models-powertrain.sh.
//! Columns: variant (the engine and transmission pairs of [VARIANTS]), step, drive mode (0 forward, 1 neutral, 2 reverse), throttle,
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
/// Forward gear changes in models-powertrain-shift.csv, as the C++ rows give
/// them (the gear of every row is also compared).
const SHIFTS: usize = 172;
const TOLERANCE: f64 = 1e-11;
/// Engine and transmission classes of each variant, in the order of the generator.
const VARIANTS: [(&str, &str); 21] = [
    (
        "ARTcar_EngineSimpleMap",
        "ARTcar_AutomaticTransmissionSimpleMap",
    ),
    (
        "BMW_E90_EngineSimpleMap",
        "BMW_E90_AutomaticTransmissionSimpleMap",
    ),
    (
        "CityBus_EngineSimpleMap",
        "CityBus_AutomaticTransmissionSimpleMap",
    ),
    (
        "FEDA_EngineSimpleMap",
        "FEDA_AutomaticTransmissionSimpleMap",
    ),
    ("Gator_EngineSimple", "Gator_AutomaticTransmissionSimple"),
    (
        "Gator_EngineSimpleMap",
        "Gator_AutomaticTransmissionSimpleMap",
    ),
    (
        "G500_EngineSimpleMap",
        "G500_AutomaticTransmissionSimpleMap",
    ),
    (
        "Generic_EngineSimpleMap",
        "Generic_AutomaticTransmissionSimpleMap",
    ),
    (
        "Generic_EngineSimple",
        "Generic_AutomaticTransmissionSimpleMap",
    ),
    (
        "HMMWV_EngineSimpleMap",
        "HMMWV_AutomaticTransmissionSimpleMap",
    ),
    (
        "Cherokee_EngineSimpleMap",
        "Cherokee_AutomaticTransmissionSimpleMap",
    ),
    (
        "Sedan_EngineSimpleMap",
        "Sedan_AutomaticTransmissionSimpleMap",
    ),
    // Block of the HMMWV, MAN, mrole and UAZBUS pairs.
    ("HMMWV_EngineSimple", "HMMWV_AutomaticTransmissionSimpleMap"),
    (
        "MAN_5t_EngineSimpleMap",
        "MAN_5t_AutomaticTransmissionSimpleMap",
    ),
    ("MAN_5t_EngineSimple", "MAN_5t_AutomaticTransmissionSimple"),
    (
        "MAN_7t_EngineSimpleMap",
        "MAN_7t_AutomaticTransmissionSimpleMap",
    ),
    ("MAN_7t_EngineSimple", "MAN_7t_AutomaticTransmissionSimple"),
    (
        "mrole_EngineSimpleMap",
        "mrole_AutomaticTransmissionSimpleMap",
    ),
    ("mrole_EngineSimple", "mrole_AutomaticTransmissionSimpleMap"),
    (
        "UAZBUS_EngineSimpleMap",
        "UAZBUS_AutomaticTransmissionSimpleMap",
    ),
    ("HMMWV_EngineSimple", "HMMWV_AutomaticTransmissionSimpleCVT"),
];

fn powertrain((engine, gearbox): (&str, &str)) -> ConfiguredPowertrain {
    let engine = vehicle_models::json(engine).unwrap();
    let gearbox = vehicle_models::json(gearbox).unwrap();
    ConfiguredPowertrain::from_json(&engine, &gearbox).unwrap()
}

// Replay a table, check that it holds the variants `expected` in order, and
// return the number of forward gear changes.
fn replay(text: &str, expected: &[usize]) -> usize {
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
            "{:?} row {n}: gear",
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
                "{:?} row {n} column {}: {a} against {e}",
                VARIANTS[variant],
                6 + i
            );
        }
    }
    assert_eq!(seen, expected);
    eprintln!(
        "{} rows, {shifts} shifts, largest relative error {worst:e}",
        text.lines().count()
    );
    shifts
}

#[test]
fn model_powertrains_match_cpp() {
    // The sweep shifts up and down through the forward gears of every box.
    let all: Vec<usize> = (0..VARIANTS.len()).collect();
    assert_eq!(replay(include_str!("models-powertrain.csv"), &all), 337);
}

#[test]
fn model_shift_points_match_cpp() {
    // Every upshift and downshift of each gearbox; the one-gear boxes of
    // ARTcar, Gator_AutomaticTransmissionSimple, MAN_5t_AutomaticTransmissionSimple
    // and MAN_7t_AutomaticTransmissionSimple (variants 0, 4, 14 and 16) and the
    // HMMWV CVT (variant 20) have none.
    let shifting: Vec<usize> = (0..VARIANTS.len())
        .filter(|v| ![0, 4, 14, 16, 20].contains(v))
        .collect();
    assert_eq!(
        replay(include_str!("models-powertrain-shift.csv"), &shifting),
        SHIFTS
    );
}

#[test]
fn descriptions_reject_a_missing_class() {
    assert!(vehicle_models::json("Sedan_EngineShafts").is_none());
    let engine = vehicle_models::json("Sedan_EngineSimpleMap").unwrap();
    let tire = vehicle_models::json("Sedan_TMeasyTire").unwrap();
    assert!(ConfiguredPowertrain::from_json(&engine, &tire).is_none());
}

#[test]
fn one_gear_boxes_have_no_shift_points() {
    // ChAutomaticTransmissionSimpleMap::Initialize asks for shift bands only
    // with more than one forward gear, so the classes hold none.
    for class in [
        "ARTcar_AutomaticTransmissionSimpleMap",
        "Gator_AutomaticTransmissionSimple",
        "MAN_5t_AutomaticTransmissionSimple",
        "MAN_7t_AutomaticTransmissionSimple",
    ] {
        let text = vehicle_models::json(class).unwrap();
        assert!(text.contains(r#""Shift Points Map RPM":[]"#), "{text}");
    }
}
