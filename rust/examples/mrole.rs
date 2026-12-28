//! Replay the MROLE front-axle engagement from a Wasm checkpoint.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{driveline::spindle_torque, shaft::Link};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected initial checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected mrole.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid MROLE checkpoint");
    // The six axle shafts precede the input, three branches and three carriers.
    assert_eq!(train.shafts.len(), 13);
    assert_eq!(train.links.len(), 9);
    let mut rows = csv.lines().skip(1);
    let mut worst = 0_f64;
    const ENGAGE: usize = 501;
    const HANG_ON: usize = 8;
    for i in 1..=1000 {
        if i == ENGAGE {
            let Link::Clutch { modulation, .. } = &mut train.links[HANG_ON] else {
                panic!("expected hang-on clutch");
            };
            *modulation = 1.;
        }
        couplings.step(&mut world, &mut train, 0.002).unwrap();
        if i % 5 != 0 && i != ENGAGE {
            continue;
        }
        let speed = |id: usize| train.shafts[id].speed;
        let torque = |link, right| spindle_torque(&train, link, link + 1, right).unwrap();
        let expected = [
            world.time(),
            if i >= ENGAGE { 1. } else { 0. },
            speed(6),
            speed(7),
            speed(8),
            speed(9),
            speed(6) - speed(7),
            train.reactions[HANG_ON],
            torque(2, false),
            torque(2, true),
            torque(4, false),
            torque(4, true),
            torque(6, false),
            torque(6, true),
        ];
        let mut fields = rows.next().expect("missing MROLE sample").split(',');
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
    println!("201 MROLE samples, maximum absolute difference {worst:e}");
}
