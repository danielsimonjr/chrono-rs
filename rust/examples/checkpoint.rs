//! Cross-runtime checkpoint fixture. Run the three commands documented in
//! rust/tests/checkpoint.mjs to verify native → WebAssembly → native replay.

use chrono_rs::{
    drive::Drive,
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
};
use std::{env, fs};

const DT: f64 = 0.005;
const SPEED: f64 = 16.;
const RADIUS: f64 = 0.05;
const MOTOR: usize = 1;
const PENDULUM: usize = 2;

fn advance(system: &mut System, steps: usize) {
    for _ in 0..steps {
        system.step(DT).unwrap();
    }
}

fn fixture() -> System {
    let mut world = System::new(-9.81 * Vec3::Y);
    let mut anchor = Body::new(1., Vec3::ZERO).unwrap();
    anchor.fixed = true;
    let ground = world.add_body(anchor);
    let rotor = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let bob = world.add_body(Body::new(2., Vec3::X).unwrap());
    // A left-handed screw spinning at two revolutions per second.
    let mut nut = Body::new(1., Vec3::X * 2.).unwrap();
    nut.angular_velocity = Vec3::Z * (2. * std::f64::consts::TAU);
    nut.velocity = Vec3::Z * -0.04;
    let nut = world.add_body(nut);
    // The rotor also lifts a 1 kg vertical rack against gravity.
    let start = Vec3::X * RADIUS;
    let rack = world.add_body(Body::new(1., start).unwrap());
    let bodies = world.bodies();
    world.joints = vec![
        Joint::revolute(ground, rotor, Vec3::ZERO, Vec3::Z, bodies).unwrap(),
        Joint::Drive(Drive::rotation(ground, rotor, Vec3::Z, SPEED, None, bodies).unwrap()),
        Joint::revolute(ground, bob, Vec3::ZERO, Vec3::Z, bodies).unwrap(),
        Joint::screw(ground, nut, Vec3::X * 2., Vec3::Z, -0.02, bodies).unwrap(),
        Joint::prismatic(ground, rack, start, Vec3::Y, bodies).unwrap(),
        // Orient the rack tangent downward so the lifting reaction is
        // negative and selects the opposite flank after restore.
        Joint::Drive(
            Drive::rack_pinion(rotor, rack, Vec3::Z, -Vec3::Y, RADIUS, bodies)
                .unwrap()
                .with_rack_angles(20_f64.to_radians(), 15_f64.to_radians())
                .unwrap(),
        ),
    ];
    world
        .add_torsion(ground, rotor, Vec3::Z, 1.5, 0.25, 0.5)
        .unwrap();
    advance(&mut world, 240);
    // After three full turns a quaternion alone cannot determine spring torque.
    assert!(SPEED * world.time() > 3. * std::f64::consts::TAU);
    // Leave both loads pending for the first step in WebAssembly.
    let bob = world.body_mut(bob).unwrap();
    bob.apply_force(Vec3::new(2., 5., 0.));
    bob.apply_torque(18. * Vec3::Z);
    world
}

fn compare(actual: &System, expected: &System) {
    // Native and WebAssembly math libraries can round trigonometry differently.
    assert!((actual.time() - expected.time()).abs() < 1e-12);
    assert_eq!(actual.bodies().len(), expected.bodies().len());
    for (index, (a, b)) in actual.bodies().iter().zip(expected.bodies()).enumerate() {
        assert_eq!(
            (a.mass(), a.inertia, a.fixed),
            (b.mass(), b.inertia, b.fixed)
        );
        let errors = [
            (a.position - b.position).norm(),
            (a.velocity - b.velocity).norm(),
            (a.angular_velocity - b.angular_velocity).norm(),
            (a.direction_to_world(Vec3::X) - b.direction_to_world(Vec3::X)).norm(),
            (a.direction_to_world(Vec3::Y) - b.direction_to_world(Vec3::Y)).norm(),
        ];
        assert!(
            errors.iter().all(|&e| e < 1e-8),
            "body {index} errors {errors:?}"
        );
    }
    let torque = actual.drive_reaction(MOTOR).unwrap();
    let angle_before_step = (expected.time() - DT) * SPEED;
    let expected_torque = 1.5 * angle_before_step + 0.25 * SPEED - 0.5 + 9.81 * RADIUS;
    assert!(
        (torque - expected_torque).abs() < 1e-8,
        "motor torque {torque} vs {expected_torque}"
    );
}

fn main() {
    let mut args = env::args_os().skip(1);
    let action = args.next().expect("expected save or verify");
    let path = args.next().expect("expected checkpoint file path");
    assert!(args.next().is_none(), "unexpected extra argument");
    let mut reference = fixture();
    match action.to_str() {
        Some("save") => fs::write(path, reference.checkpoint().unwrap()).unwrap(),
        Some("verify") => {
            let bytes = fs::read(path).unwrap();
            let mut replay = System::from_checkpoint(&bytes).expect("invalid Wasm checkpoint");
            advance(&mut reference, 60);
            compare(&replay, &reference);
            // Check that the load queued in JS survives the return trip and
            // that the restored joint and winding history keep evolving.
            reference
                .body_mut(PENDULUM)
                .unwrap()
                .apply_torque(-7. * Vec3::Z);
            for _ in 0..80 {
                advance(&mut reference, 1);
                advance(&mut replay, 1);
                compare(&replay, &reference);
            }
        }
        _ => panic!("expected save or verify"),
    }
}
