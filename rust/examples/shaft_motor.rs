//! Replay a WebAssembly motor checkpoint using Chrono's quintic rise law.
#[path = "support/standalone.rs"]
mod resume;
use chrono_rs::functions::poly345;
use std::{env, f64::consts::TAU, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected shaft-motor.csv")).unwrap();
    let mut train = resume::restore(&bytes).expect("invalid motor checkpoint");
    let mut rows = csv.lines().skip(1);
    let dt = 0.001;
    let mut worst = [0_f64; 2];
    for i in 1..=2000 {
        let time = f64::from(i) * dt;
        let target = poly345(time, 3. * TAU, 2.)[0];
        assert!(train.links[0].set_motor_target(target));
        train.step(dt).unwrap();
        if i % 10 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing motor sample").split(',');
        let (a, b) = (train.shafts[0], train.shafts[1]);
        let expected = [
            time,
            target,
            a.angle,
            b.angle,
            a.speed,
            b.speed,
            train.reactions[0],
            train.reactions[1],
        ];
        for (j, value) in expected.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            // Torque depends on a second difference of position, amplifying
            // roundoff in independently evaluated commands by 1 / dt².
            let group = usize::from(j >= 6);
            let error = (value - measured).abs();
            assert!(
                error < [1e-8, 3e-6][group],
                "step {i}, column {j}: {value} vs {measured}"
            );
            worst[group] = worst[group].max(error);
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!(
        "200 samples, maximum motion error {:e}, torque error {:e} N m",
        worst[0], worst[1]
    );
}
