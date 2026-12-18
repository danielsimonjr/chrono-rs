//! Replay the initial WebAssembly shaft checkpoint and compare the HMMWV
//! launch samples emitted by web/converter.mjs with the native solver.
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
    for i in 0..=5000 {
        if i > 0 {
            train.step(dt).unwrap();
        }
        if i % 25 != 0 {
            continue;
        }
        let state = train.converters[0].evaluate(&train.shafts).unwrap();
        let [a, b, c] = state.torques;
        let input = train.shafts[0].speed;
        let output = train.shafts[1].speed;
        let expected = [
            f64::from(i) * dt,
            input * rpm,
            output * rpm,
            train.shafts[3].speed * rpm,
            state.speed_ratio,
            -b / a,
            a,
            b,
            c,
            -(a * input + b * output),
        ];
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
    println!("201 launch samples, maximum absolute error {max_error:e}");
}
