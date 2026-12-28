//! Resume a pulse on the left spindle of the full HMMWV front suspension.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::math::Vec3;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected suspension checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected double-wishbone.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid suspension checkpoint");
    // Header followed by one sample every four steps, starting at t = 0.
    let mut rows = csv.lines().skip(1 + 120 / 4);
    let mut worst_force = 0_f64;
    for i in 120..=320 {
        let load = if i <= 240 { 6000. } else { 0. };
        // Each side adds an upright, spindle, upper arm and lower arm.
        if i > 120 {
            world.body_mut(2).unwrap().apply_force(Vec3::Z * load);
            couplings.step(&mut world, &mut train, 0.00025).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let [left, right] = [1, 3].map(|id| world.spring_state(id).unwrap());
        let [a, b] = [0, 2].map(|id| world.spring_state(id).unwrap());
        let native = [
            world.time(),
            load,
            world.bodies()[2].position.z,
            world.bodies()[6].position.z,
            left.length,
            right.length,
            left.force,
            right.force,
            a.velocity,
            b.velocity,
            a.force,
            b.force,
        ];
        let mut fields = rows.next().expect("missing suspension sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = match j {
                6 | 7 | 10 | 11 => {
                    worst_force = worst_force.max(error);
                    1e-3 // N
                }
                8 | 9 => 5e-8, // m/s
                _ => 1e-8,
            };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("51 double wishbone samples, maximum force difference {worst_force:e} N");
}
