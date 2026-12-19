//! Resume the ACV steering sweep at 0.8 s, before the second reversal.
use chrono_rs::{
    math::Vec3,
    physics::System,
    steering::{set_steering, steering_state},
};
use std::{env, f64::consts::PI, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected ACV checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected articulated.csv")).unwrap();
    let mut world = System::from_checkpoint(&bytes).expect("invalid ACV checkpoint");
    let actuator = (0..world.joints.len())
        .find(|&id| steering_state(&world, id).is_some())
        .expect("missing steering drive");
    let mut rows = csv.lines().skip(1 + 800 / 20);
    let mut worst_gap = 0_f64;
    for i in 800..=2000 {
        let input = 0.8 * (PI * f64::from(i) / 1000.).sin().powi(3);
        if i > 800 {
            assert!(set_steering(&mut world, actuator, input));
            world.step(0.001).unwrap();
        }
        if i % 20 != 0 {
            continue;
        }

        let arm = steering_state(&world, actuator).unwrap();
        assert!((arm.input - input).abs() < 1e-12);
        assert!((arm.displacement.to_degrees() + 30. * input).abs() < 1e-4);
        // Each 2000 kg section has its center 0.3 m above the connector.
        // Use the original ACV dimensions independently of the saved joint.
        let front = &world.bodies()[0];
        let rear = &world.bodies()[1];
        let a = front.point_to_world(Vec3::new(-1., 0., -0.3));
        let b = rear.point_to_world(Vec3::new(1., 0., -0.3));
        let gap = (a - b).norm();
        let center = (front.position + rear.position) * 0.5;
        let drift = (center - Vec3::new(-1., 0., 0.4)).norm();
        assert!(drift < 1e-9 && gap < 1e-5);
        worst_gap = worst_gap.max(gap);
        let native = [
            world.time(),
            arm.input,
            arm.target.to_degrees(),
            arm.displacement.to_degrees(),
            arm.velocity,
            front.position.x,
            rear.position.x,
            a.y,
            gap,
            drift,
        ];
        let mut fields = rows.next().expect("missing articulation sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let tolerance = if matches!(j, 3 | 4) { 1e-7 } else { 1e-9 };
            assert!(
                (value - measured).abs() < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("61 articulation samples, maximum hitch gap {worst_gap:e} m");
}
