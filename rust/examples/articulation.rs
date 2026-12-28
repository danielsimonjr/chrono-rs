//! Resume the moving axle at step 60 and check every remaining Wasm sample.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::math::Vec3;
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected axle checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected articulation.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid axle checkpoint");
    // Skip the header and the samples at steps 0, 5, ..., 55.
    let mut rows = csv.lines().skip(1 + 60 / 5);
    let mut worst = 0_f64;
    for i in 60..=600 {
        if i > 60 {
            couplings.step(&mut world, &mut train, 0.0005).unwrap();
        }
        if i % 5 != 0 {
            continue;
        }
        // The tube follows the chassis in body order. Wheels are left, right.
        let tube = &world.bodies()[1];
        let axis = tube.direction_to_world(Vec3::Y);
        let [a, b] = [0, 1].map(|id| world.wheel_state(id).unwrap());
        let expected = [
            world.time(),
            axis.z.atan2(axis.y).to_degrees(),
            tube.angular_velocity.x,
            a.position.z,
            b.position.z,
            1000. * a.depth,
            1000. * b.depth,
            a.force.z,
            b.force.z,
        ];
        let mut fields = rows.next().expect("missing articulation sample").split(',');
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
    println!("109 articulation samples, maximum absolute difference {worst:e}");
}
