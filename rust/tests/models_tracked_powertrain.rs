//! The engine and transmission classes of the M113 and Marder models against
//! their descriptions in [chrono_rs::vehicle_models]. Generator:
//! src/tests/rust/models-tracked-powertrain.sh.
//!
//! models-tracked-powertrain.csv: each simple engine and simple-map gearbox pair
//! of the classes in a ChPowertrainAssembly on a sweep of drive mode, throttle and
//! driveshaft speed and on two rows each side of every shift point, replayed by
//! [ConfiguredPowertrain]. Columns: variant (0 M113 simple, 1 M113 map, 2 Marder
//! simple, 3 Marder map), step, mode, throttle, driveshaft speed, then gear, gear
//! ratio, motorshaft speed, engine torque and driveshaft torque.
//!
//! models-tracked-shafts.csv: the parameters of the shaft classes (inertias, the
//! torque and losses maps, the gears, the shift speeds and latency, the torque
//! converter maps), against the [ShaftPowertrainSpec] read from the M113 and
//! Marder pairs and the wheeled HMMWV and mrole pairs, which combines the motorshaft and housing inertias of the
//! engine and the gearbox. The spec keeps its fields private; the replay reads
//! its numbers from the `Debug` text, in declaration order.
//!
//! Tolerance, declared before the comparison: 1e-11 relative to max(1, |value|),
//! as models_powertrain.rs (the map interpolation of the engine torque); 1e-12
//! for the shaft parameters, whose speeds go through RPM and back.
use chrono_rs::{
    powertrain::{ConfiguredPowertrain, DriveMode, ShaftPowertrainSpec},
    vehicle_models,
};

const COLUMNS: usize = 10;
const TOLERANCE: f64 = 1e-11;
const SHAFTS_TOLERANCE: f64 = 1e-12;
const PAIRS: [(&str, &str); 4] = [
    ("M113_EngineSimple", "M113_AutomaticTransmissionSimple"),
    (
        "M113_EngineSimpleMap",
        "M113_AutomaticTransmissionSimpleMap",
    ),
    ("Marder_EngineSimple", "Marder_AutomaticTransmissionSimple"),
    (
        "Marder_EngineSimpleMap",
        "Marder_AutomaticTransmissionSimpleMap",
    ),
];

fn powertrain(variant: usize) -> ConfiguredPowertrain {
    let (engine, gearbox) = PAIRS[variant];
    ConfiguredPowertrain::from_json(
        &vehicle_models::json(engine).unwrap(),
        &vehicle_models::json(gearbox).unwrap(),
    )
    .unwrap()
}

#[test]
fn tracked_powertrains_match_cpp() {
    let text = include_str!("models-tracked-powertrain.csv");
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
            power = Some(powertrain(variant));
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
            PAIRS[variant]
        );
        let actual = [
            out.ratio,
            out.motor_speed,
            out.motor_torque,
            out.shaft_torque,
        ];
        for (i, (a, e)) in actual.iter().zip(&row[6..]).enumerate() {
            let err = (a - e).abs() / e.abs().max(1.);
            worst = worst.max(err);
            assert!(
                err < TOLERANCE,
                "{:?} row {n} column {}: {a} against {e}",
                PAIRS[variant],
                6 + i
            );
        }
    }
    assert_eq!(seen, [0, 1, 2, 3]);
    // The map gearboxes shift up and down; the single-gear gearboxes never shift.
    assert!(shifts > 10, "{shifts}");
    eprintln!(
        "{} rows, largest relative error {worst:e}",
        text.lines().count()
    );
}

// The numbers of a Debug text, in order.
fn debug_numbers(text: &str) -> Vec<f64> {
    text.split(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | 'e')))
        .filter_map(|t| t.parse().ok())
        .collect()
}

// A count then that many (x, y) points, from a row of the shafts CSV.
fn points(row: &[f64], at: &mut usize) -> Vec<f64> {
    let n = row[*at] as usize;
    let p = row[*at + 1..*at + 1 + 2 * n].to_vec();
    *at += 1 + 2 * n;
    p
}

#[test]
fn tracked_shaft_powertrains_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("models-tracked-shafts.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 8);
    let rpm = std::f64::consts::TAU / 60.;
    let mut worst = 0_f64;
    // The tracked pairs, then the block of the wheeled HMMWV and mrole pairs.
    for (pair, prefix) in ["M113", "Marder", "HMMWV", "mrole"].iter().enumerate() {
        let (e, t) = (&rows[2 * pair][1..], &rows[2 * pair + 1][1..]);
        assert_eq!(rows[2 * pair][0] as usize, 2 * pair);
        let mut at = 2;
        let torque = points(e, &mut at);
        let losses = points(e, &mut at);
        assert_eq!(at, e.len());
        let forward_count = t[5] as usize;
        let forward = &t[6..6 + forward_count];
        let mut at = 6 + forward_count;
        let (up, down, latency) = (t[at], t[at + 1], t[at + 2]);
        at += 3;
        let capacity = points(t, &mut at);
        let ratio = points(t, &mut at);
        assert_eq!(at, t.len());
        // ShaftPowertrainSpec in declaration order: the engine and transmission
        // motor inertias, the engine and transmission block inertias, then the
        // input and drive shaft inertias.
        let mut expected = vec![e[1], t[2], e[0], t[0], t[1], t[3]];
        expected.extend(&torque);
        expected.extend(&losses);
        expected.extend(forward);
        expected.push(t[4]);
        expected.extend(&capacity);
        expected.extend(&ratio);
        expected.extend([down * rpm, up * rpm, latency]);
        let spec = ShaftPowertrainSpec::from_json(
            &vehicle_models::json(&format!("{prefix}_EngineShafts")).unwrap(),
            &vehicle_models::json(&format!("{prefix}_AutomaticTransmissionShafts")).unwrap(),
        )
        .unwrap();
        let text = format!("{spec:?}");
        assert!(text.contains("Automatic"), "{text}");
        // The axis of the motor block is no number of these classes: ChPowertrainAssembly takes it from the driveline.
        let (text, axis) = text.split_once(", block_axis: ").unwrap();
        assert_eq!(axis, "Vec3 { x: 1.0, y: 0.0, z: 0.0 } }");
        let actual = debug_numbers(text);
        assert_eq!(actual.len(), expected.len(), "{prefix}: {text}");
        for (i, (a, x)) in actual.iter().zip(&expected).enumerate() {
            let err = (a - x).abs() / x.abs().max(1.);
            worst = worst.max(err);
            assert!(
                err < SHAFTS_TOLERANCE,
                "{prefix} number {i}: {a} against {x}"
            );
        }
    }
    eprintln!("shaft parameters, largest relative error {worst:e}");
}

#[test]
fn single_gear_and_mixed_pairs() {
    // The single-gear gearbox stays in first gear past any engine speed.
    let mut p = powertrain(0);
    for speed in [0., 100., 1e4] {
        p.synchronize(speed, 1., DriveMode::Forward).unwrap();
        assert_eq!(p.gear(), 1);
    }
    // The single-gear classes have no shift points (ChAutomaticTransmissionSimpleMap
    // reads them only for more than one forward gear), and their descriptions
    // hold none. Several gears need one band each.
    let engine = vehicle_models::json("M113_EngineSimple").unwrap();
    for gearbox in [
        "M113_AutomaticTransmissionSimple",
        "Marder_AutomaticTransmissionSimple",
    ] {
        let text = vehicle_models::json(gearbox).unwrap();
        assert!(
            text.contains("\"Shift Points Map RPM\":[]"),
            "{gearbox}: {text}"
        );
    }
    let gearbox = |ratios: &str, shifts: &str| {
        format!(
            "{{\"Name\":\"g\",\"Type\":\"Transmission\",\"Template\":\"AutomaticTransmissionSimpleMap\",\
             \"Gear Box\":{{\"Reverse Gear Ratio\":-0.1,\"Forward Gear Ratios\":[{ratios}]{shifts}}}}}"
        )
    };
    let one = |shifts: &str| ConfiguredPowertrain::from_json(&engine, &gearbox("0.2", shifts));
    assert!(one(",\"Shift Points Map RPM\":[]").is_some());
    assert!(one(",\"Shift Points Map RPM\":[[100,200]]").is_some());
    // The C++ template reads the key whatever the gear count.
    assert!(one("").is_none());
    assert!(one(",\"Shift Points Map RPM\":[[100,200],[100,200]]").is_none());
    let two = |shifts: &str| ConfiguredPowertrain::from_json(&engine, &gearbox("0.2,0.4", shifts));
    assert!(two(",\"Shift Points Map RPM\":[]").is_none());
    assert!(two(",\"Shift Points Map RPM\":[[100,200]]").is_none());
    assert!(two(",\"Shift Points Map RPM\":[[100,200],[100,200]]").is_some());
    // A shaft engine is not a simple engine, and a map gearbox is not a shafts gearbox.
    let shafts = vehicle_models::json("M113_EngineShafts").unwrap();
    let map = vehicle_models::json("M113_AutomaticTransmissionSimpleMap").unwrap();
    assert!(ConfiguredPowertrain::from_json(&shafts, &map).is_none());
    assert!(ShaftPowertrainSpec::from_json(&shafts, &map).is_none());
    // A rejected update leaves the gear unchanged.
    let mut p = powertrain(1);
    p.synchronize(20., 1., DriveMode::Forward).unwrap();
    let gear = p.gear();
    assert!(p.synchronize(f64::NAN, 1., DriveMode::Forward).is_none());
    assert_eq!(p.gear(), gear);
}
