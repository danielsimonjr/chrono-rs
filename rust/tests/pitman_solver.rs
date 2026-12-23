//! Standalone steering linkages must solve without a shaft train or a solver override.
#[path = "common/motor.rs"]
mod motor;
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    steering::{set_steering, steering_state, PitmanSpec},
};

macro_rules! part {
    ($path:literal) => {
        include_str!(concat!("../../data/vehicle/", $path, ".json"))
    };
}

#[test]
fn default_solver_drives_standalone_pitman_linkages() {
    let hmmwv = part!("hmmwv/steering/HMMWV_PitmanArm");
    let tilted = Frame::new(
        Vec3::new(1.24498, 0., 0.101322),
        Quat::new(0.98699637, 0., 0.16074256, 0.),
    );
    for (text, mount) in [
        (hmmwv, tilted),
        (hmmwv, Frame::IDENTITY),
        (part!("generic/steering/PitmanArm"), Frame::IDENTITY),
        (part!("Polaris/Polaris_PitmanArm"), Frame::IDENTITY),
        (part!("Nissan_Patrol/json/suv_PitmanArm"), Frame::IDENTITY),
        (part!("fmi/wheeled_vehicle/PitmanArm"), Frame::IDENTITY),
        (
            part!("fmi/wheeled_vehicle_ptrain/PitmanArm"),
            Frame::IDENTITY,
        ),
    ] {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        let chassis = world.add_body(base);
        let spec = PitmanSpec::from_json(text).unwrap();
        let steering = spec.install(&mut world, chassis, mount).unwrap();
        let dt = 0.01;
        let mut motor = motor::Motor::new(dt);
        for input in [0.01, 0.01, -0.01] {
            assert!(set_steering(&mut world, steering.actuator, input));
            world.step(dt).unwrap();
            let state = steering_state(&world, steering.actuator).unwrap();
            let angle = motor.step(-input * spec.max_angle);
            assert!((state.displacement - angle).abs() < 1e-9);
            assert!((state.velocity - motor.speed).abs() < 1e-8);
        }
    }
}

#[test]
fn contradictory_angular_targets_still_fail_without_moving_the_linkage() {
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let chassis = world.add_body(base);
    let spec = PitmanSpec::from_json(part!("hmmwv/steering/HMMWV_PitmanArm")).unwrap();
    let steering = spec.install(&mut world, chassis, Frame::IDENTITY).unwrap();
    // The duplicate drive holds neutral while the first requests motion.
    world.joints.push(world.joints[steering.actuator]);
    assert!(set_steering(&mut world, steering.actuator, 0.01));
    let before = world.checkpoint().unwrap();
    assert!(world.step(0.01).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
}
