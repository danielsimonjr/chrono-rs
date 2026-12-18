//! Recreate a loaded revolute hub and resume its locked Wasm checkpoint.
use chrono_rs::{
    brake::{brake_state, set_braking, BrakeState, SimpleBrakeSpec},
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected locked checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected simple-brake.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut world = System::new(Vec3::ZERO);
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let base = world.add_body(base);
    let mut wheel = Body::new(50., Vec3::ZERO).unwrap();
    wheel.inertia = Vec3::new(6., 10., 6.);
    wheel.angular_velocity = Vec3::Y * 30.;
    let wheel = world.add_body(wheel);
    let hub = Joint::revolute(base, wheel, Vec3::ZERO, Vec3::Y, world.bodies()).unwrap();
    world.joints.push(hub);
    let brake = SimpleBrakeSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json"
    ))
    .unwrap()
    .install(&mut world, 0, true)
    .unwrap();

    let mut worst = 0_f64;
    for i in 1..=200 {
        let load = if i <= 120 { 200. } else { -200. };
        let pedal = match i {
            1..=72 => 0.25,
            73..=120 => 1.,
            121..=160 => 0.,
            _ => 0.075,
        };
        assert!(set_braking(&mut world, brake, pedal));
        world.body_mut(wheel).unwrap().apply_torque(Vec3::Y * load);
        world.step(0.005).unwrap();
        let BrakeState {
            modulation,
            capacity,
            locked,
        } = brake_state(&world, brake).unwrap();
        let speed = world.bodies()[wheel].angular_velocity.y;
        // Each sliding phase has constant angular acceleration. Full
        // application holds zero speed even while the drive supplies torque.
        let analytical = match i {
            1..=72 => 30. - 0.4 * f64::from(i),
            73..=120 => 0.,
            121..=160 => -0.1 * f64::from(i - 120),
            _ => -4. + 0.05 * f64::from(i - 160),
        };
        let expected = [
            world.time(),
            modulation,
            f64::from(locked),
            capacity,
            load,
            world.drive_reaction(brake).unwrap(),
            speed,
            analytical,
            5. * speed * speed,
        ];
        let mut fields = rows.next().expect("missing brake sample").split(',');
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
        if i == 100 {
            world = System::from_checkpoint(&bytes).expect("invalid locked checkpoint");
            assert!((world.time() - 0.5).abs() < 1e-10);
            assert_eq!(
                brake_state(&world, brake),
                Some(BrakeState {
                    modulation: 1.,
                    capacity: 4000.,
                    locked: true
                })
            );
        }
    }
    assert!(rows.next().is_none());
    println!("200 hub brake samples, maximum absolute difference {worst:e}");
}
