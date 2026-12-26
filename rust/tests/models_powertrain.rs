//! Replay of the EngineSimpleMap, EngineSimple and
//! AutomaticTransmissionSimpleMap classes of the ARTcar, BMW E90, CityBus,
//! FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of
//! the Kraz, MTV and Unimog U401 models, then of the HMMWV, MAN, mrole and
//! UAZBUS models with HMMWV_AutomaticTransmissionSimpleCVT, in a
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
//!
//! models-powertrain-shafts.csv: the EngineShafts and
//! AutomaticTransmissionShafts classes of the Duro, FMTV and Generic and
//! Generic_ManualTransmissionShafts, one row each
//! (see the generator), against the ShaftPowertrainSpec read from their
//! descriptions; 1e-12 relative to max(1, |value|), for the same RPM
//! conversion.
use chrono_rs::{
    powertrain::{ConfiguredPowertrain, DriveMode, ShaftPowertrainSpec},
    vehicle_models,
};

const COLUMNS: usize = 10;
/// Forward gear changes in models-powertrain-shift.csv, as the C++ rows give
/// them (the gear of every row is also compared).
const SHIFTS: usize = 210;
const TOLERANCE: f64 = 1e-11;
/// Engine and transmission classes of each variant, in the order of the generator.
const VARIANTS: [(&str, &str); 25] = [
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
    (
        "Kraz_tractor_EngineSimpleMap",
        "Kraz_tractor_AutomaticTransmissionSimpleMap",
    ),
    (
        "FMTV_EngineSimpleMap",
        "FMTV_AutomaticTransmissionSimpleMap",
    ),
    ("FMTV_EngineSimple", "FMTV_AutomaticTransmissionSimple"),
    (
        "U401_EngineSimpleMap",
        "U401_AutomaticTransmissionSimpleMap",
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
    assert_eq!(replay(include_str!("models-powertrain.csv"), &all), 417);
}

#[test]
fn model_shift_points_match_cpp() {
    // Every upshift and downshift of each gearbox; the one-gear boxes of
    // ARTcar, Gator_AutomaticTransmissionSimple, FMTV_AutomaticTransmissionSimple,
    // MAN_5t_AutomaticTransmissionSimple and MAN_7t_AutomaticTransmissionSimple
    // (variants 0, 4, 14, 18 and 20) and the HMMWV CVT (variant 24) have none.
    let shifting: Vec<usize> = (0..VARIANTS.len())
        .filter(|v| ![0, 4, 14, 18, 20, 24].contains(v))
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
        "FMTV_AutomaticTransmissionSimple",
        "MAN_5t_AutomaticTransmissionSimple",
        "MAN_7t_AutomaticTransmissionSimple",
    ] {
        let text = vehicle_models::json(class).unwrap();
        assert!(text.contains(r#""Shift Points Map RPM":[]"#), "{text}");
    }
}

// A count then that many (x, y) points, from a row of the shafts CSV.
fn points(row: &[f64], at: &mut usize) -> Vec<f64> {
    let n = row[*at] as usize;
    let p = row[*at + 1..*at + 1 + 2 * n].to_vec();
    *at += 1 + 2 * n;
    p
}

fn shaft_rows() -> Vec<Vec<f64>> {
    let rows: Vec<Vec<f64>> = include_str!("models-powertrain-shafts.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 8);
    for (i, row) in rows.iter().enumerate() {
        assert_eq!(row[0] as usize, i);
    }
    rows
}

fn array<'a>(json: &'a str, key: &str) -> &'a str {
    let start = json.find(&format!("\"{key}\":")).unwrap() + key.len() + 3;
    let end = start + json[start..].find("]]").unwrap() + 2;
    &json[start..end]
}

/// Compare the ShaftPowertrainSpec read from an engine and a transmission
/// description with the class numbers `e` and `t` of the shafts CSV (index
/// column removed); returns the largest relative error.
fn compare_shafts(engine: &str, transmission: &str, e: &[f64], t: &[f64], label: &str) -> f64 {
    const SHAFTS_TOLERANCE: f64 = 1e-12;
    let rpm = std::f64::consts::TAU / 60.;
    let mut at = 2;
    let torque = points(e, &mut at);
    let losses = points(e, &mut at);
    assert_eq!(at, e.len());
    let forward = &t[6..6 + t[5] as usize];
    let mut at = 6 + forward.len();
    let (up, down, latency) = (t[at], t[at + 1], t[at + 2]);
    at += 3;
    let capacity = points(t, &mut at);
    let ratio = points(t, &mut at);
    assert_eq!(at, t.len());
    let spec = ShaftPowertrainSpec::from_json(engine, transmission).unwrap();
    // The fields of ShaftPowertrainSpec are private: its Debug text lists
    // their numbers in declaration order: the engine and transmission motor
    // inertias, the engine and transmission block inertias, then the input and
    // drive shaft inertias.
    let mut expected = vec![e[1], t[2], e[0], t[0], t[1], t[3]];
    expected.extend(&torque);
    expected.extend(&losses);
    expected.extend(forward);
    expected.push(t[4]);
    expected.extend(&capacity);
    expected.extend(&ratio);
    expected.extend([down * rpm, up * rpm, latency]);
    let text = format!("{spec:?}");
    assert!(text.contains("Automatic"), "{text}");
    // The axis of the motor block is no number of these classes: ChPowertrainAssembly takes it from the driveline.
    let (text, axis) = text.split_once(", block_axis: ").unwrap();
    assert_eq!(axis, "Vec3 { x: 1.0, y: 0.0, z: 0.0 } }");
    let actual: Vec<f64> = text
        .split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | 'e')))
        .filter_map(|t| t.parse().ok())
        .collect();
    assert_eq!(actual.len(), expected.len(), "{label}: {text}");
    let mut worst = 0_f64;
    for (i, (a, x)) in actual.iter().zip(&expected).enumerate() {
        let err = (a - x).abs() / x.abs().max(1.);
        worst = worst.max(err);
        assert!(
            err < SHAFTS_TOLERANCE,
            "{label} number {i}: {a} against {x}"
        );
    }
    worst
}

#[test]
fn model_shaft_powertrains_match_cpp() {
    let rows = shaft_rows();
    let json = |c: &str| vehicle_models::json(c).unwrap();
    let (duro_engine, duro_box) = (
        json("Duro_EngineShafts"),
        json("Duro_AutomaticTransmissionShafts"),
    );
    let mut worst = compare_shafts(
        &duro_engine,
        &duro_box,
        &rows[0][1..],
        &rows[1][1..],
        "Duro",
    );
    // FMTV_AutomaticTransmissionShafts.cpp fills its torque converter capacity factor map, documented as a function
    // of the speed ratio, with the engine torque map of FMTV_EngineShafts (speeds from -100 to 2700 RPM in rad/s,
    // factors 200 to -400). The description holds the map of the FMTV data file (row 4 of the CSV), the compiled
    // description the map of the class (row 3); both run.
    let fmtv_engine = json("FMTV_EngineShafts");
    let fmtv_box = json("FMTV_AutomaticTransmissionShafts");
    let key = "Capacity Factor Map";
    assert!(array(&fmtv_box, key).starts_with("[[0.0,6.962]"));
    worst = worst.max(compare_shafts(
        &fmtv_engine,
        &fmtv_box,
        &rows[2][1..],
        &rows[4][1..],
        "FMTV",
    ));
    let compiled = vehicle_models::compiled_json("FMTV_AutomaticTransmissionShafts", true).unwrap();
    assert!(array(&compiled, key).starts_with("[[-10.47197551196597"));
    worst = worst.max(compare_shafts(
        &fmtv_engine,
        &compiled,
        &rows[2][1..],
        &rows[3][1..],
        "FMTV compiled",
    ));
    worst = worst.max(compare_shafts(
        &json("Generic_EngineShafts"),
        &json("Generic_AutomaticTransmissionShafts"),
        &rows[5][1..],
        &rows[6][1..],
        "Generic",
    ));
    // Row 7, Generic_ManualTransmissionShafts: the inertias, gears and clutch
    // torque limit in the Debug text of the spec with the Generic engine.
    let manual = ShaftPowertrainSpec::from_json(
        &json("Generic_EngineShafts"),
        &json("Generic_ManualTransmissionShafts"),
    )
    .unwrap();
    let t = &rows[7][1..];
    let e = &rows[5][1..];
    let forward = &t[6..6 + t[5] as usize];
    let mut expected = vec![e[1], t[2], e[0], t[0], t[1], t[3]];
    let mut at = 2;
    expected.extend(points(e, &mut at));
    expected.extend(points(e, &mut at));
    expected.extend(forward);
    expected.push(t[4]);
    expected.push(t[6 + forward.len()]);
    let text = format!("{manual:?}");
    assert!(text.contains("Manual"), "{text}");
    let (text, axis) = text.split_once(", block_axis: ").unwrap();
    assert_eq!(axis, "Vec3 { x: 1.0, y: 0.0, z: 0.0 } }");
    let actual: Vec<f64> = text
        .split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | 'e')))
        .filter_map(|t| t.parse().ok())
        .collect();
    assert_eq!(actual.len(), expected.len(), "{text}");
    for (i, (a, x)) in actual.iter().zip(&expected).enumerate() {
        let err = (a - x).abs() / x.abs().max(1.);
        worst = worst.max(err);
        assert!(err < 1e-12, "Generic manual number {i}: {a} against {x}");
    }
    eprintln!("shaft parameters, largest relative error {worst:e}");
}
