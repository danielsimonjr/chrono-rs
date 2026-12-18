//! Hydraulic force elements on moving rigid bodies.
use chrono_rs::{
    hydraulic::{Actuator, State, Throttle},
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::FRAC_PI_2;

fn near(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

fn moving_pair(actuator: Actuator, state: State) -> System {
    let mut world = System::new(Vec3::ZERO);
    let mut a = Body::new(2., -0.2 * Vec3::Y).unwrap();
    let mut b = Body::new(3., Vec3::X + 0.3 * Vec3::Y).unwrap();
    a.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    b.orientation = Quat::from_axis_angle(Vec3::Z, -FRAC_PI_2);
    a.velocity = 0.01 * Vec3::X;
    b.velocity = 0.02 * Vec3::X;
    a.angular_velocity = 0.2 * Vec3::Z;
    b.angular_velocity = -0.1 * Vec3::Z;
    world.add_body(a);
    world.add_body(b);
    // In world coordinates the anchors start at the origin and unit X.
    assert_eq!(
        world.add_hydraulic(0, 1, 0.2 * Vec3::X, 0.3 * Vec3::X, actuator, state),
        Some(0)
    );
    world
}

#[test]
fn rotated_anchors_transmit_balanced_impulses_and_moments() {
    let mut world = moving_pair(Actuator::default(), State::default());
    let (state, stroke, speed, response) = world.hydraulic_state(0).unwrap();
    assert_eq!(state, State::default());
    near(stroke, 0.);
    // Point velocities along X are 0.01 - 0.04 and 0.02 - 0.03.
    near(speed, 0.02);
    // Default static pressure force from ChHydraulicCylinder::EvalForce
    // plus viscous resistance of 100 kN s/m.
    let force = -1295.9069696057886 - 2000.;
    near(response.force, force);
    let dt = 1e-5;
    world.step(dt).unwrap();
    let a = world.body(0).unwrap();
    let b = world.body(1).unwrap();
    let impulse = dt * force;
    near(a.velocity.x, 0.01 - impulse / 2.);
    near(b.velocity.x, 0.02 + impulse / 3.);
    // Each body has unit inertia. Both torques point the same way.
    near(a.angular_velocity.z, 0.2 + 0.2 * impulse);
    near(b.angular_velocity.z, -0.1 + 0.3 * impulse);
    let momentum = a.linear_momentum() + b.linear_momentum();
    let angular = a.angular_momentum_about(Vec3::ZERO) + b.angular_momentum_about(Vec3::ZERO);
    near((momentum - 0.08 * Vec3::X).norm(), 0.);
    near(
        (angular - (0.2 - 0.1 + 0.2 * 0.02 - 0.3 * 0.06) * Vec3::Z).norm(),
        0.,
    );
    let (_, stroke, speed, _) = world.hydraulic_state(0).unwrap();
    let line = b.point_to_world(0.3 * Vec3::X) - a.point_to_world(0.2 * Vec3::X);
    let relative = b.point_velocity(0.3 * Vec3::X) - a.point_velocity(0.2 * Vec3::X);
    near(stroke, line.norm() - 1.);
    near(speed, relative.dot(line.normalized()));
}

#[test]
fn a_second_cylinder_running_out_of_travel_rolls_back_the_entire_step() {
    let mut world = moving_pair(Actuator::default(), State::default());
    assert!(world.set_hydraulic_command(0, 0.6));
    let mut base = Body::new(1., Vec3::Y).unwrap();
    base.fixed = true;
    let mut slider = Body::new(1e6, Vec3::Y + Vec3::X).unwrap();
    slider.velocity = 20. * Vec3::X;
    world.add_body(base);
    world.add_body(slider);
    assert_eq!(
        world.add_hydraulic(
            2,
            3,
            Vec3::ZERO,
            Vec3::ZERO,
            Actuator::default(),
            State::default()
        ),
        Some(1)
    );
    // Move only the second cylinder close to its 0.15 m extension limit.
    world.body_mut(3).unwrap().position.x += 0.14;
    near(world.hydraulic_state(1).unwrap().1, 0.14);
    let before = world.checkpoint().unwrap();
    // At 20 m/s the predicted stroke after 1 ms is 0.16 m.
    assert!(world.step(0.001).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
    let mut control = System::from_checkpoint(&before).unwrap();
    control.step(1e-5).unwrap();
    world.step(1e-5).unwrap();
    assert_eq!(world.checkpoint().unwrap(), control.checkpoint().unwrap());
}

#[test]
fn checkpoint_replays_a_throttled_circuit_and_its_command() {
    let mut actuator = Actuator {
        throttle: Some(Throttle {
            diameter: 0.004,
            ..Throttle::default()
        }),
        ..Actuator::default()
    };
    actuator.valve.frequency = 28.;
    actuator.hoses[2] = 6e-5;
    actuator.cylinder.rod_diameter = 0.03;
    let initial = State {
        spool: 0.1,
        pressure: [3.3e6, 4.4e6, 3.5e6],
    };
    let mut world = moving_pair(actuator, initial);
    assert!(world.set_hydraulic_command(0, 0.7));
    let dt = 1e-5;
    for _ in 0..20 {
        world.step(dt).unwrap();
    }
    let (advanced, stroke, _, _) = world.hydraulic_state(0).unwrap();
    assert_ne!(advanced.pressure[2], initial.pressure[2]);
    assert!(advanced.spool > initial.spool);
    assert!(stroke.abs() > 1e-9);
    let bytes = world.checkpoint().unwrap();
    let mut replay = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(replay.checkpoint().unwrap(), bytes);
    for k in 0..100 {
        if k == 50 {
            assert!(world.set_hydraulic_command(0, -0.5));
            assert!(replay.set_hydraulic_command(0, -0.5));
        }
        world.step(dt).unwrap();
        replay.step(dt).unwrap();
        assert_eq!(
            world.hydraulic_state(0).unwrap().0,
            replay.hydraulic_state(0).unwrap().0
        );
    }
    assert_eq!(world.checkpoint().unwrap(), replay.checkpoint().unwrap());
}

#[test]
fn acceleration_can_exceed_travel_after_the_fluid_step_succeeds() {
    let actuator = Actuator::default();
    let mut world = moving_pair(actuator, State::default());
    let dt = 1e-4;
    let (state, stroke, speed, _) = world.hydraulic_state(0).unwrap();
    actuator.step(state, stroke, speed, 0., dt).unwrap();
    // The prescribed-speed prediction is safe, but this load would move
    // the 3 kg body about 0.2 m during a semi-implicit step.
    world.body_mut(1).unwrap().apply_force(6e7 * Vec3::X);
    let before = world.checkpoint().unwrap();
    assert_eq!(
        world.step(dt),
        Err(chrono_rs::physics::Error::InvalidHydraulic)
    );
    assert_eq!(world.checkpoint().unwrap(), before);
}
