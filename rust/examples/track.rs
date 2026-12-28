//! Replay the M113 brake differential steering demo from a Wasm checkpoint.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    brake::ShaftBrake,
    driveline::track::{brake_inputs, sprocket_torques},
};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected track.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid M113 checkpoint");
    // The two brake assemblies follow the axle shafts, driveshaft, carrier,
    // differential, locking clutch and angled gearbox.
    let brakes = [0, 1].map(|i| ShaftBrake {
        shaft: i + 4,
        clutch: i + 2,
        coupling: i + 1,
    });
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    for i in 1..=320 {
        let steering = if i > 80 { 0.1 } else { 0. };
        let levels = brake_inputs(steering, 0.).unwrap();
        for (brake, level) in brakes.iter().zip(levels) {
            assert!(brake.set(&mut train, level));
        }
        couplings.step(&mut world, &mut train, 0.0025).unwrap();
        let [left, right] = sprocket_torques(&train, 0).unwrap();
        let expected = [
            world.time(),
            steering,
            train.shafts[2].speed,
            -train.shafts[0].speed,
            -train.shafts[1].speed,
            brakes[0].axle_torque(&train).unwrap(),
            brakes[1].axle_torque(&train).unwrap(),
            left,
            right,
        ];
        let mut fields = rows.next().expect("missing M113 sample").split(',');
        for (j, value) in expected.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-7,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            worst = worst.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("320 M113 samples, maximum absolute difference {worst:e}");
}
