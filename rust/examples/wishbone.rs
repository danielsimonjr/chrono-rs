//! Resume the HMMWV front suspension while its left spindle is loaded.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::math::Vec3;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected suspension checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected wishbone.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid suspension checkpoint");
    // Skip header and steps 0, 4, ..., 116.
    let mut rows = csv.lines().skip(1 + 120 / 4);
    let mut worst_force = 0_f64;
    for i in 120..=320 {
        let load = if i <= 240 { 2000. } else { 0. };
        // Each side adds an upright followed by its spindle after the chassis.
        if i > 120 {
            world.body_mut(2).unwrap().apply_force(Vec3::Z * load);
            couplings.step(&mut world, &mut train, 0.00025).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let [a, b] = [0, 1].map(|id| world.spring_state(id).unwrap());
        let expected = [
            world.time(),
            load,
            world.bodies()[2].position.z,
            world.bodies()[4].position.z,
            a.length,
            b.length,
            a.velocity,
            b.velocity,
            a.force,
            b.force,
        ];
        let mut fields = rows.next().expect("missing wishbone sample").split(',');
        for (j, value) in expected.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            // The damper multiplies small solver differences in extension
            // speed by 60,068 N s/m. Allow 0.1 mN on the two force columns.
            let tolerance = if j >= 8 { 1e-4 } else { 1e-9 };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            if j >= 8 {
                worst_force = worst_force.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("51 wishbone samples, maximum shock force difference {worst_force:e} N");
}
