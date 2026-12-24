//! Replay the HMMWV speed sweep directly from the original engine and transmission maps.
use chrono_rs::powertrain::{ConfiguredPowertrain, DriveMode};
use std::{env, f64::consts::TAU, fs};

fn main() {
    let engine = include_str!("../../data/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.json");
    let transmission = include_str!(
        "../../data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"
    );
    let mut model = ConfiguredPowertrain::from_json(engine, transmission).unwrap();
    let csv = fs::read_to_string(env::args_os().nth(1).expect("expected powertrain.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    let mut shifts = vec![1];
    let rad_per_rpm = TAU / 60.;
    for i in 0..=640 {
        let rpm = 10. * f64::from(i.min(640 - i));
        let throttle = if i <= 320 { 0.85 } else { 0. };
        let state = model
            .synchronize(rpm * rad_per_rpm, throttle, DriveMode::Forward)
            .unwrap();
        let gear = model.gear();
        if shifts.last() != Some(&gear) {
            shifts.push(gear);
        }
        let expected = [
            f64::from(i),
            rpm,
            throttle,
            f64::from(gear),
            state.ratio,
            state.motor_speed / rad_per_rpm,
            state.motor_torque,
            state.shaft_torque,
        ];
        let mut fields = rows.next().expect("missing powertrain sample").split(',');
        for (j, value) in expected.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-7,
                "sample {i}, column {j}, native {value} vs Wasm {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    assert_eq!(shifts, [1, 2, 3, 4, 5, 6, 5, 4, 3, 2, 1]);
    println!("641 powertrain samples, maximum absolute difference {worst:e}");
}
