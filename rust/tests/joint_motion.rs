//! Mechanism-level checks on joint motion under gravity and transmitted load.

use chrono_rs::{
    drive::Drive,
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::{FRAC_PI_4, TAU};

fn grounded(gravity: Vec3) -> System {
    let mut world = System::new(gravity);
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    world
}

#[test]
fn loaded_cardan_shaft_has_the_expected_speed_ripple() {
    let mut world = grounded(Vec3::ZERO);
    let input = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let output = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let tilt = 0.5_f64;
    let bend = Quat::from_axis_angle(Vec3::X, tilt);
    let shaft = bend.rotate(Vec3::Z);
    let cross_pin = bend.rotate(Vec3::Y);
    let bodies = world.bodies();
    world.joints = vec![
        Joint::revolute(0, input, Vec3::ZERO, Vec3::Z, bodies).unwrap(),
        Joint::revolute(0, output, Vec3::ZERO, shaft, bodies).unwrap(),
        Joint::universal(input, output, Vec3::ZERO, Vec3::X, cross_pin, bodies).unwrap(),
        Joint::Drive(Drive::rotation(0, input, Vec3::Z, TAU, None, bodies).unwrap()),
    ];
    for step in 1..=1000 {
        world.body_mut(output).unwrap().apply_torque(-0.3 * shaft);
        world.step(0.001).unwrap();
        // Orthogonal pins give tan(output angle) = cos(tilt) tan(input angle).
        let angle = TAU * step as f64 * 0.001;
        let speed = TAU * tilt.cos() / (1. - (tilt.sin() * angle.sin()).powi(2));
        let driven = world.body(output).unwrap();
        let pin = driven.direction_to_world(cross_pin);
        assert!(
            pin.dot(world.body(input).unwrap().direction_to_world(Vec3::X))
                .abs()
                < 1e-5
        );
        assert!((driven.angular_velocity - speed * shaft).norm() < 0.01);
    }
}

#[test]
fn rotating_slot_drives_a_loaded_follower_along_a_fixed_plane() {
    let mut world = grounded(Vec3::new(0., -9.81, -1.));
    let disk = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let follower = world.add_body(Body::new(1., Vec3::X).unwrap());
    let bodies = world.bodies();
    world.joints = vec![
        Joint::planar(0, disk, Vec3::ZERO, Vec3::Z, bodies).unwrap(),
        Joint::point_line(0, disk, Vec3::ZERO, Vec3::Z, bodies).unwrap(),
        Joint::point_line(disk, follower, Vec3::X, Vec3::X, bodies).unwrap(),
        Joint::point_plane(0, follower, Vec3::X, Vec3::X, bodies).unwrap(),
        Joint::Drive(Drive::rotation(0, disk, Vec3::Z, 1., None, bodies).unwrap()),
    ];
    for i in 1..=750 {
        world.body_mut(disk).unwrap().apply_torque(Vec3::X);
        world.step(0.001).unwrap();
        // Intersection of the radial slot y = x tan(t) and the plane x = 1.
        let y = (i as f64 * 0.001).tan();
        let point = world.body(follower).unwrap();
        assert!((point.position - Vec3::new(1., y, 0.)).norm() < 3e-6);
        assert!((point.velocity - (1. + y * y) * Vec3::Y).norm() < 0.003);
        assert!((world.body(disk).unwrap().direction_to_world(Vec3::Z) - Vec3::Z).norm() < 1e-9);
    }
}

#[test]
fn inclined_cylindrical_pendulum_slides_and_swings() {
    // Geometry and first two seconds of the reference trajectory from
    // utest_JOINT_cylindrical.cpp and data/testing/joints/cylindrical_joint/
    // Cylindrical_Case03_ADAMS_Pos.txt, sampled every half second.
    let mut world = grounded(-9.80665 * Vec3::Z);
    let pivot = Vec3::new(1., 2., 3.);
    let mut arm = Body::new(1., pivot + 2. * Vec3::X).unwrap();
    arm.orientation = Quat::from_axis_angle(Vec3::X, -FRAC_PI_4);
    arm.inertia = Vec3::new(0.04, 0.1, 0.1);
    let axis = arm.direction_to_world(Vec3::Z);
    let id = world.add_body(arm);
    let bearing = Joint::cylindrical(0, id, pivot, axis, world.bodies()).unwrap();
    world.joints.push(bearing);
    for expected in [
        Vec3::new(2.82591, 1.96417, 1.81),
        Vec3::new(1.0421, 0.962238, -0.865563),
        Vec3::new(-0.802951, -2.90413, -3.12836),
        Vec3::new(-1., -7.80602, -6.80728),
    ] {
        for _ in 0..1000 {
            world.step(0.0005).unwrap();
        }
        let arm = world.body(id).unwrap();
        let guide = arm.point_to_world(-2. * Vec3::X) - pivot;
        assert!(guide.cross(axis).norm() < 1e-5);
        assert!(
            (arm.position - expected).norm() < 0.01,
            "{:?} vs {expected:?}",
            arm.position
        );
    }
}

#[test]
fn ball_ended_pendulum_quarter_period_and_free_spin() {
    let gravity = 9.81_f64;
    let mut world = grounded(-gravity * Vec3::Y + Vec3::Z);
    let mut bob = Body::new(1., Vec3::X).unwrap();
    bob.angular_velocity = 2. * Vec3::Y;
    let id = world.add_body(bob);
    let joint =
        Joint::revolute_spherical(0, id, Vec3::ZERO, Vec3::Z, Vec3::X, world.bodies()).unwrap();
    world.joints.push(joint);
    // Exact quarter-period at 90° amplitude is K(1/√2) sqrt(L/g),
    // where K is the complete elliptic integral of the first kind.
    let expected = 1.854074677301372 / gravity.sqrt();
    for _ in 0..1500 {
        world.step(0.0005).unwrap();
        let bob = world.body(id).unwrap();
        assert!(bob.position.z.abs() < 1e-10);
        assert!((bob.position.norm() - 1.).abs() < 3e-6);
        assert!((bob.angular_velocity - 2. * Vec3::Y).norm() < 1e-10);
        if bob.position.x <= 0. {
            assert!((world.time() - expected).abs() < 0.001);
            return;
        }
    }
    panic!("the pendulum did not reach the bottom");
}
