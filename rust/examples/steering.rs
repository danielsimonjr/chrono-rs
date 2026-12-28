//! Resume the HMMWV rack sweep and compare both spindle headings with Wasm.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    math::Vec3,
    steering::{set_steering, steering_state},
};
use std::{env, f64::consts::PI, fs};

fn command(i: i32) -> f64 {
    let t = f64::from(i);
    match i {
        ..=125 => 0.05 * (1. - (PI * t / 125.).cos()),
        126..=375 => 0.1 * (PI * (t - 125.) / 250.).cos(),
        _ => -0.05 * (1. + (PI * (t - 375.) / 125.).cos()),
    }
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected steering checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected steering.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid steering checkpoint");
    // Joint 0 guides the rack. Joint 1 drives it.
    const ACTUATOR: usize = 1;
    const DT: f64 = 0.00025;
    let mut rows = csv.lines().skip(1);
    let mut worst_yaw = 0_f64;
    for i in 0..=500 {
        let input = command(i);
        // The checkpoint contains the state after step 200.
        if i > 200 {
            assert!(set_steering(&mut world, ACTUATOR, input));
            couplings.step(&mut world, &mut train, DT).unwrap();
        }
        if i % 5 != 0 {
            continue;
        }
        let mut fields = rows.next().expect("missing steering sample").split(',');
        let measured: [f64; 7] = std::array::from_fn(|_| fields.next().unwrap().parse().unwrap());
        assert!(fields.next().is_none());
        assert!((measured[0] - f64::from(i) * DT).abs() < 1e-9);
        assert!((measured[1] - input).abs() < 1e-9);
        if i < 200 {
            continue;
        }
        let rack = steering_state(&world, ACTUATOR).unwrap();
        assert!((rack.input - input).abs() < 1e-12);
        // After chassis and rack, each side adds an upright and a spindle.
        let [left, right] = [3, 5].map(|id| {
            let axis = world.bodies()[id].direction_to_world(Vec3::Y);
            (-axis.x).atan2(axis.y).to_degrees()
        });
        if i == 375 {
            assert!(left < -0.5 && right < -0.5);
        }
        let native = [
            world.time(),
            rack.input,
            1000. * rack.target,
            1000. * rack.displacement,
            rack.velocity,
            left,
            right,
        ];
        for (j, value) in native.into_iter().enumerate() {
            let error = (value - measured[j]).abs();
            let tolerance = if j >= 5 { 1e-6 } else { 1e-8 };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {}",
                measured[j]
            );
            if j >= 5 {
                worst_yaw = worst_yaw.max(error);
            }
        }
    }
    assert!(rows.next().is_none(), "extra steering sample");
    println!("61 steering samples, maximum spindle heading difference {worst_yaw:e} deg");
}
