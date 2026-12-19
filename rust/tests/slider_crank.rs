//! Analytical check of the slider crank in src/demos/mbs/demo_MBS_crank.cpp.
//! Use a separate piston and prismatic joint in place of the point-line joint.
//! The rod's two spherical pins leave axial spin free without introducing
//! redundant out-of-plane rotational constraints.

use chrono_rs::{
    drive::Drive,
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
};
use std::f64::consts::PI;

const RADIUS: f64 = 2.;
const LENGTH: f64 = 4.;
const SPEED: f64 = PI;

fn piston_state(time: f64) -> (f64, f64) {
    // From (x - R cos θ)² + (R sin θ)² = L², choose the right-hand
    // branch and differentiate with θ = ωt.
    let (sin, cos) = (SPEED * time).sin_cos();
    let horizontal = (LENGTH * LENGTH - (RADIUS * sin).powi(2)).sqrt();
    let position = RADIUS * cos + horizontal;
    let velocity = -SPEED * RADIUS * sin * (1. + RADIUS * cos / horizontal);
    (position, velocity)
}

fn mechanism(unit_inertia: bool) -> (System, usize) {
    let mut system = System::new(-9.81 * Vec3::Y);
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let ground = system.add_body(base);
    let crank = system.add_body(Body::new(2., Vec3::X).unwrap());
    let rod = system.add_body(Body::new(3., 4. * Vec3::X).unwrap());
    let piston = system.add_body(Body::new(1., 6. * Vec3::X).unwrap());
    if !unit_inertia {
        // Keep the translational and rotational constraint rows well conditioned.
        system.body_mut(crank).unwrap().inertia = Vec3::new(1., 4., 4.);
        system.body_mut(rod).unwrap().inertia = Vec3::new(1., 8., 8.);
    }
    let bodies = system.bodies();
    system.joints = vec![
        Joint::revolute(ground, crank, Vec3::ZERO, Vec3::Z, bodies).unwrap(),
        Joint::spherical(crank, rod, 2. * Vec3::X, bodies).unwrap(),
        Joint::spherical(rod, piston, 6. * Vec3::X, bodies).unwrap(),
        Joint::prismatic(ground, piston, 6. * Vec3::X, Vec3::X, bodies).unwrap(),
        Joint::Drive(Drive::rotation(ground, crank, Vec3::Z, SPEED, None, bodies).unwrap()),
    ];
    (system, piston)
}

#[test]
fn piston_matches_closed_form_over_one_revolution() {
    check_revolution(false);
}

#[test]
fn default_moments_converge_through_dead_centers() {
    check_revolution(true);
}

fn check_revolution(unit_inertia: bool) {
    let (mut system, piston) = mechanism(unit_inertia);
    let dt = 0.001;
    let mut max_position_error = 0_f64;
    let mut max_velocity_error = 0_f64;
    for step in 1..=2000 {
        system
            .step(dt)
            .unwrap_or_else(|e| panic!("step {step}: {e}"));
        let body = system.body(piston).unwrap();
        let (position, velocity) = piston_state(step as f64 * dt);
        max_position_error = max_position_error.max((body.position - position * Vec3::X).norm());
        max_velocity_error = max_velocity_error.max((body.velocity - velocity * Vec3::X).norm());
        assert!((body.orientation.rotate(Vec3::X) - Vec3::X).norm() < 1e-9);
    }
    // Velocity projection uses the geometry at the start of the step.
    // Expect second-order position error and first-order velocity error.
    assert!(
        max_position_error < 2e-5,
        "position error {max_position_error} m"
    );
    assert!(
        max_velocity_error < 3e-2,
        "velocity error {max_velocity_error} m/s"
    );
}
