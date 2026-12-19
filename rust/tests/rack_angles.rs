//! Contact direction and load-dependent flank choice for ChLinkMateRackPinion.
use chrono_rs::{
    drive::Drive,
    joints::Joint,
    math::Vec3,
    physics::{Body, System},
};
use std::f64::consts::FRAC_PI_2;

const DT: f64 = 0.125;
const MASS: f64 = 2.;
const RADIUS: f64 = 0.5;

fn setup(pressure: f64, helix: f64) -> System {
    let mut s = System::new(Vec3::ZERO);
    let mut pinion = Body::new(1., Vec3::ZERO).unwrap();
    pinion.fixed = true;
    s.add_body(pinion);
    s.add_body(Body::new(MASS, -RADIUS * Vec3::Y).unwrap());
    let drive = Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, RADIUS, s.bodies())
        .unwrap()
        .with_rack_angles(pressure, helix)
        .unwrap();
    s.joints.push(Joint::Drive(drive));
    s
}

fn direction(pressure: f64, helix: f64, flank: f64) -> Vec3 {
    Vec3::new(1., flank * pressure.tan() / helix.cos(), helix.tan())
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-10,
        "{actual:?} vs {expected:?}"
    );
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn free_rack_projects_velocity_along_the_pressure_and_helix_direction() {
    for (pressure, helix) in [
        (0., 0.),
        (0.34, 0.),
        (0., 0.42),
        (0.34, 0.42),
        (0.34, -0.42),
    ] {
        let mut s = setup(pressure, helix);
        // The rack center coincides with the pitch point. No torque acts
        // on the free rack, so the projection has a scalar inverse mass.
        let v = Vec3::new(-3., 1., 0.5);
        s.body_mut(1).unwrap().velocity = v;
        let n = direction(pressure, helix, 1.);
        let impulse = -MASS * n.dot(v) / n.norm_squared();
        let expected = v + n * (impulse / MASS);
        s.step(DT).unwrap();
        let rack = s.body(1).unwrap();
        near(rack.velocity, expected);
        near(rack.position, -RADIUS * Vec3::Y + DT * expected);
        near(rack.angular_velocity, Vec3::ZERO);
        close(n.dot(rack.velocity), 0.);
        close(s.drive_reaction(0).unwrap(), impulse / DT);
    }
}

#[test]
fn negative_reaction_selects_the_opposite_flank_after_checkpoint_restore() {
    let (pressure, helix) = (0.4, -0.3);
    let mut s = setup(pressure, helix);
    let positive = direction(pressure, helix, 1.);
    let negative = direction(pressure, helix, -1.);
    // Loads along the selected direction should cancel exactly. This
    // keeps the centers at the original pitch point throughout reversal.
    s.body_mut(1).unwrap().apply_force(12. * positive);
    s.step(DT).unwrap();
    close(s.drive_reaction(0).unwrap(), -12.);
    near(s.body(1).unwrap().velocity, Vec3::ZERO);
    s.body_mut(1).unwrap().apply_force(-7. * negative);
    let bytes = s.checkpoint().unwrap();
    let mut restored = System::from_checkpoint(&bytes).unwrap();
    close(restored.drive_reaction(0).unwrap(), -12.);
    for model in [&mut s, &mut restored] {
        // The previous reaction controls the pressure term. The helical
        // term has the same sign on both flanks.
        model.step(DT).unwrap();
        close(model.drive_reaction(0).unwrap(), 7.);
        near(model.body(1).unwrap().velocity, Vec3::ZERO);
        model.body_mut(1).unwrap().apply_force(3. * positive);
        model.step(DT).unwrap();
        close(model.drive_reaction(0).unwrap(), -3.);
        near(model.body(1).unwrap().position, -RADIUS * Vec3::Y);
    }
    assert_eq!(s.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

#[test]
fn invalid_angles_and_non_rack_drives_are_rejected() {
    let s = setup(0., 0.);
    let Joint::Drive(rack) = s.joints[0] else {
        panic!()
    };
    for (pressure, helix) in [
        (FRAC_PI_2, 0.),
        (-0.1, 0.),
        (0., FRAC_PI_2),
        (0., -FRAC_PI_2),
        (f64::NAN, 0.),
        (0., f64::INFINITY),
    ] {
        assert!(rack.with_rack_angles(pressure, helix).is_none());
    }
    let motor = Drive::rotation(0, 1, Vec3::Z, 1., None, s.bodies()).unwrap();
    assert!(motor.with_rack_angles(0.1, 0.2).is_none());
}

#[test]
fn shaft_cross_rack_normal_is_independent_of_the_pitch_point_side() {
    let pressure = 0.31;
    let helix = 0.28;
    for side in [-1., 1.] {
        let mut s = setup(pressure, helix);
        let rack = s.body_mut(1).unwrap();
        rack.position = side * RADIUS * Vec3::Y;
        // The pitch point changes sides, but the tooth direction uses
        // shaft cross rack direction (+Y) in either configuration.
        rack.apply_force(6. * direction(pressure, helix, 1.));
        s.step(DT).unwrap();
        near(s.body(1).unwrap().velocity, Vec3::ZERO);
        close(s.drive_reaction(0).unwrap(), -6.);
    }
}
