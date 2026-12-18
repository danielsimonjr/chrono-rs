//! Replay the initial WebAssembly shaft checkpoint and compare the HMMWV
//! launch samples emitted by the converter, engine and automatic scripts with the native solver.
use chrono_rs::shaft::checkpoint::{load, save_train};
use std::{env, f64::consts::TAU, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected converter checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected launch CSV")).unwrap();
    let mut train = load(&bytes).expect("invalid converter checkpoint");
    assert_eq!(save_train(&train).unwrap(), bytes);
    let mut rows = csv.lines().skip(1);
    let dt = 0.001;
    let rpm = 60. / TAU;
    let mut max_error = 0_f64;
    let variable_throttle = !train.engines.is_empty() && train.transmissions.is_empty();
    let steps = if variable_throttle { 2500 } else { 5000 };
    for i in 0..=steps {
        if i > 0 {
            train.step(dt).unwrap();
        }
        // The launch script changes throttle at 1.5 s before sampling.
        if variable_throttle && i == 1500 {
            train.engines[0].throttle = 0.25;
        }
        if i % 25 != 0 {
            continue;
        }
        let state = train.converters[0].evaluate(&train.shafts).unwrap();
        let [a, b, c] = state.torques;
        let input = train.shafts[0].speed;
        let output = train.shafts[1].speed;
        let time = f64::from(i) * dt;
        let drive = train.shafts[3].speed * rpm;
        let expected = if let Some(transmission) = train.transmissions.first() {
            let motor = train.engines[0].evaluate(&train.shafts).unwrap();
            vec![
                time,
                f64::from(transmission.gear),
                transmission.ratio(transmission.gear).unwrap(),
                input * rpm,
                output * rpm,
                drive,
                motor.torque,
                state.speed_ratio,
                transmission.output_torque,
            ]
        } else if let Some(engine) = train.engines.first() {
            let motor = engine.evaluate(&train.shafts).unwrap();
            vec![
                time,
                engine.throttle,
                input * rpm,
                output * rpm,
                drive,
                motor.drive,
                motor.loss,
                motor.torque,
                state.speed_ratio,
                a,
                b,
                c,
            ]
        } else {
            vec![
                time,
                input * rpm,
                output * rpm,
                drive,
                state.speed_ratio,
                -b / a,
                a,
                b,
                c,
                -(a * input + b * output),
            ]
        };
        let mut fields = rows.next().expect("missing launch sample").split(',');
        for reference in expected {
            let value: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - reference).abs();
            assert!(error < 1e-7, "step {i} expected {reference}, got {value}");
            max_error = max_error.max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!(
        "{} launch samples, maximum absolute error {max_error:e}",
        steps / 25 + 1
    );
}
