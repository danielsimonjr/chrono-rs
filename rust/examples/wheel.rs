//! Replay the Wasm HMMWV wheel test and resume from its mid-braking checkpoint.
use chrono_rs::{
    math::Vec3,
    physics::{Body, System},
    wheel::{FialaTire, WheelSpec},
};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected wheel checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected wheel.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let rim = WheelSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
    ))
    .unwrap();
    let tire = FialaTire::from_json(include_str!(
        "../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json"
    ))
    .unwrap();
    let mut world = System::new(Vec3::Z * -9.81);
    let mut spindle = Body::new(343.6, Vec3::Z * 0.45).unwrap();
    spindle.inertia = Vec3::new(2., 2., 2.);
    spindle.velocity = Vec3::new(12., 0., -0.6);
    spindle.angular_velocity = Vec3::Y * (12. / 0.45);
    let spindle = world.add_body(spindle);
    let wheel = world.add_wheel(spindle, rim, 0., Some(tire)).unwrap();
    assert!(world.set_wheel_road(wheel, Vec3::ZERO, Vec3::Z, 0.8));
    assert!((world.bodies()[spindle].mass() - 400.).abs() < 1e-10);
    assert!((world.bodies()[spindle].inertia.y - 9.3143).abs() < 1e-10);

    let mut worst = 0_f64;
    for i in 0..=2400 {
        let brake = if (1200..1800).contains(&i) {
            -1850.
        } else {
            0.
        };
        if i == 1500 {
            let saved = System::from_checkpoint(&bytes).expect("invalid wheel checkpoint");
            let a = world.wheel_state(wheel).unwrap();
            let b = saved.wheel_state(wheel).unwrap();
            assert!((saved.time() - world.time()).abs() < 1e-10);
            assert!((a.omega - b.omega).abs() < 1e-8);
            assert!((a.force - b.force).norm() < 1e-6);
            world = saved;
        }
        if i % 10 == 0 {
            let s = world.wheel_state(wheel).unwrap();
            let slip = (s.omega * s.position.z - s.velocity.x) / s.velocity.x;
            let expected = [
                world.time(),
                s.position.z,
                s.velocity.x,
                s.velocity.z,
                s.omega,
                s.depth,
                slip,
                brake,
                s.force.x,
                s.force.z,
                s.moment.y,
            ];
            let mut fields = rows.next().expect("missing wheel sample").split(',');
            for (j, value) in expected.into_iter().enumerate() {
                let measured: f64 = fields.next().unwrap().parse().unwrap();
                let error = (value - measured).abs();
                assert!(
                    error < 1e-6,
                    "step {i}, column {j}, native {value} vs Wasm {measured}"
                );
                worst = worst.max(error);
            }
            assert!(fields.next().is_none());
        }
        if i < 2400 {
            world
                .body_mut(spindle)
                .unwrap()
                .apply_torque(Vec3::Y * brake);
            world.step(0.00025).unwrap();
        }
    }
    assert!(rows.next().is_none());
    println!("241 wheel samples, maximum absolute difference {worst:e}");
}
