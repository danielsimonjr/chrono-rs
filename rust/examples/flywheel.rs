//! Replay the geared flywheel from the initial Wasm scene.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::math::Vec3;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected flywheel.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid flywheel checkpoint");
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    for i in 1..=1000 {
        if i == 501 {
            train.shafts[0].torque = -24.;
        }
        couplings.step(&mut world, &mut train, 0.002).unwrap();
        if i % 5 != 0 && i != 1 && i != 501 {
            continue;
        }
        let wheel = &world.bodies()[1];
        let speed = wheel
            .angular_velocity
            .dot(wheel.direction_to_world(Vec3::Z));
        let [input, output] = [train.shafts[0], train.shafts[1]];
        let expected = [
            world.time(),
            input.torque,
            input.speed,
            output.speed,
            speed,
            output.angle,
            couplings.reactions[0],
            input.torque / 2.,
            0.75 * speed * speed,
        ];
        let mut fields = rows.next().expect("missing flywheel sample").split(',');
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
    println!("202 flywheel samples, maximum absolute difference {worst:e}");
}
