//! Linear spring telemetry from the current rigid body state.
use chrono_rs::{
    math::{Quat, Vec3},
    physics::{Body, Spring, SpringState, System},
};

#[test]
fn insertion_order_and_live_compression_extension_signs_survive_checkpoint() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world.add_body(Body::new(2., 2. * Vec3::X).unwrap());
    assert_eq!(world.spring_count(), 0);
    assert!(world.add_spring(0, 2, 1., 1., 0.).is_err());
    world.add_spring(0, 1, 3., 10., 2.).unwrap();
    world.add_spring(1, 0, 1., 20., 1.).unwrap();
    assert_eq!(world.spring_count(), 2);
    assert!(world.spring_state(2).is_none());
    assert!(world.spring_state(usize::MAX).is_none());
    close(world.spring_state(0).unwrap().force, 10.);
    world.body_mut(0).unwrap().velocity = Vec3::X;
    world.body_mut(1).unwrap().velocity = 3. * Vec3::X;
    let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
    for system in [&world, &restored] {
        assert_eq!(
            system.spring_state(0),
            Some(SpringState {
                length: 2.,
                velocity: 2.,
                force: 6.
            })
        );
        assert_eq!(
            system.spring_state(1),
            Some(SpringState {
                length: 2.,
                velocity: 2.,
                force: -22.
            })
        );
    }
    world.body_mut(1).unwrap().velocity = -Vec3::X;
    close(world.spring_state(0).unwrap().force, 14.);
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-10, "{a} vs {b}");
}

#[test]
fn off_center_rate_and_tension_match_integrated_force_and_torque() {
    let mut world = System::new(Vec3::ZERO);
    let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
    fixed.fixed = true;
    fixed.velocity = 50. * Vec3::X;
    fixed.angular_velocity = 20. * Vec3::Z;
    world.add_body(fixed);
    let mut moving = Body::new(2., 2. * Vec3::X).unwrap();
    // A scaled quaternion is normalized before both the query and the step.
    moving.orientation = Quat::new(2., 0., 0., 2.);
    moving.velocity = Vec3::X;
    moving.angular_velocity = 3. * Vec3::Z;
    world.add_body(moving);
    world
        .add_link(Spring {
            a: 0,
            b: 1,
            local_a: Vec3::Y,
            local_b: Vec3::X,
            rest_length: 1.,
            stiffness: 10.,
            damping: 2.,
        })
        .unwrap();
    let before = world.checkpoint().unwrap();
    let s = world.spring_state(0).unwrap();
    close(s.length, 2.);
    // As ChLinkTSDA, the fixed anchor moves at its stored 50 X + 20 Z x Y = 30 X m/s
    // (core-inactive-body.csv, scene 0); the free anchor moves at X + 3 Z x Y = -2 X m/s.
    close(s.velocity, -32.);
    close(s.force, 54.);
    assert_eq!(before, world.checkpoint().unwrap());
    world.step(0.1).unwrap();
    let body = world.body(1).unwrap();
    close(body.velocity.x, 1. + 0.1 * s.force / 2.);
    close(body.angular_velocity.z, 3. - 0.1 * s.force);
    assert_ne!(world.spring_state(0).unwrap(), s);
}

#[test]
fn coincident_anchors_skip_loading_and_nonfinite_results_are_rejected() {
    let mut world = System::new(Vec3::ZERO);
    for _ in 0..2 {
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    world.add_spring(0, 1, 2., 10., 5.).unwrap();
    world.body_mut(1).unwrap().velocity = Vec3::X;
    assert_eq!(world.spring_state(0), Some(SpringState::default()));
    world.step(0.1).unwrap();
    assert_eq!(world.body(1).unwrap().velocity, Vec3::X);
    world.body_mut(1).unwrap().position = f64::MAX * Vec3::X;
    assert!(world.spring_state(0).is_none());
    world.body_mut(1).unwrap().position = f64::NAN * Vec3::X;
    assert!(world.spring_state(0).is_none());
}
