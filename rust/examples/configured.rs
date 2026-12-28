//! Replay the JSON-configured FMTV front brake pulse from a Wasm checkpoint.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{brake::ShaftBrake, driveline::spindle_torque};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected configured.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid FMTV checkpoint");
    // Two front brakes follow four wheel shafts, five driveline shafts,
    // three differential/clutch pairs and two angled gearboxes.
    let brakes = [0, 1].map(|i| ShaftBrake {
        shaft: 9 + i,
        clutch: 6 + i,
        coupling: 2 + i,
    });
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    for i in 1..=200 {
        let command = if (81..=120).contains(&i) { 0.1 } else { 0. };
        for brake in &brakes {
            assert!(brake.set(&mut train, command));
        }
        couplings.step(&mut world, &mut train, 0.005).unwrap();
        let speed = |id: usize| train.shafts[id].speed;
        let torque = |link, right| spindle_torque(&train, link, link + 1, right).unwrap();
        let expected = [
            world.time(),
            command,
            speed(4),
            speed(5),
            speed(6),
            speed(0),
            speed(1),
            speed(2),
            speed(3),
            brakes[0].axle_torque(&train).unwrap(),
            brakes[1].axle_torque(&train).unwrap(),
            torque(2, false),
            torque(2, true),
            torque(4, false),
            torque(4, true),
        ];
        let mut fields = rows.next().expect("missing FMTV sample").split(',');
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
    println!("200 FMTV samples, maximum absolute difference {worst:e}");
}
