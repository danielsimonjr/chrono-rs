//! Ideal rack-and-pinion pitch contact following ChLinkMateRackPinion.
use chrono_rs::{
    drive::Drive,
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::FRAC_PI_2;

const R: f64 = 0.5;
const DT: f64 = 0.125;

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} vs {b}");
}

fn supported(side: f64) -> System {
    let mut s = System::new(Vec3::ZERO);
    s.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    s.add_body(ground);
    let mut gear = Body::new(2., Vec3::ZERO).unwrap();
    // The world shaft lies along local -X, with axial inertia 2.
    gear.orientation = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
    gear.inertia = Vec3::new(2., 3., 4.);
    s.add_body(gear);
    let center = side * R * Vec3::Y;
    let mut rack = Body::new(4., center).unwrap();
    rack.orientation = Quat::from_axis_angle(Vec3::Z, 0.45);
    s.add_body(rack);
    let bodies = s.bodies();
    let hinge = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, bodies).unwrap();
    let guide = Joint::prismatic(0, 2, center, Vec3::X, bodies).unwrap();
    let contact = Drive::rack_pinion(1, 2, 3. * Vec3::Z, 2. * Vec3::X, R, bodies).unwrap();
    s.joints = vec![hinge, guide, Joint::Drive(contact)];
    s
}

#[test]
fn moving_the_rack_above_the_gear_reverses_travel_but_not_reflected_inertia() {
    for side in [-1., 1.] {
        let mut s = supported(side);
        // I_eff = I_gear + m_rack * R^2 = 3 kg m^2, so 12 Nm
        // produces 4 rad/s^2 and 2 m/s^2 tangential acceleration.
        let mut angle = 0.;
        for step in 1..=24 {
            s.body_mut(1).unwrap().apply_torque(12. * Vec3::Z);
            s.step(DT).unwrap();
            let omega = 4. * DT * step as f64;
            angle += omega * DT;
            let gear = s.body(1).unwrap();
            let rack = s.body(2).unwrap();
            close(gear.angular_velocity.z, omega);
            close(gear.velocity.norm(), 0.);
            close(rack.velocity.x, -side * R * omega);
            close(rack.position.x, -side * R * angle);
            close(rack.position.y, side * R);
            close(rack.angular_velocity.norm(), 0.);
            close(s.drive_reaction(2).unwrap(), -side * 8.);
        }
    }
}

#[test]
fn speed_motor_reaction_includes_rack_inertia_and_steady_external_load() {
    let mut s = supported(-1.);
    let motor = Drive::rotation(0, 1, Vec3::Z, 2., None, s.bodies()).unwrap();
    s.joints.push(Joint::Drive(motor));
    s.step(DT).unwrap();
    close(s.body(2).unwrap().velocity.x, 1.);
    close(s.drive_reaction(2).unwrap(), 32.);
    close(s.drive_reaction(3).unwrap(), 48.);
    // At constant speed only the external load needs to be balanced.
    s.body_mut(2).unwrap().apply_force(-10. * Vec3::X);
    s.step(DT).unwrap();
    close(s.drive_reaction(2).unwrap(), 10.);
    close(s.drive_reaction(3).unwrap(), 5.);
    close(s.body(1).unwrap().angular_velocity.z, 2.);
    close(s.body(2).unwrap().velocity.x, 1.);
}

#[test]
fn unconstrained_bodies_exchange_linear_and_angular_impulse_at_a_common_point() {
    let mut s = System::new(Vec3::ZERO);
    s.joint_solver = chrono_rs::joints::Solver::Psor;
    let mut gear = Body::new(2., Vec3::ZERO).unwrap();
    gear.inertia = Vec3::new(1., 1., 2.);
    gear.velocity = 2. * Vec3::X;
    let mut rack = Body::new(4., -1.25 * Vec3::Y).unwrap();
    rack.angular_velocity = 4. * Vec3::Z;
    s.add_body(gear);
    s.add_body(rack);
    let mut contact = Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, R, s.bodies()).unwrap();
    assert!(!contact.set_speed(1.));
    s.joints.push(Joint::Drive(contact));
    s.step(DT).unwrap();
    // At y = -0.5, the gear and rack contact velocities start at
    // +2 and -3 m/s. Include both rotational terms in inverse mass.
    let impulse = 5. / (0.5 + 0.25 + R * R / 2. + 0.75 * 0.75);
    let (a, b) = (s.body(0).unwrap(), s.body(1).unwrap());
    close(s.drive_reaction(0).unwrap() * DT, impulse);
    close(a.velocity.x, 2. - impulse / 2.);
    close(b.velocity.x, impulse / 4.);
    close(a.angular_velocity.z, -R * impulse / 2.);
    close(b.angular_velocity.z, 4. - 0.75 * impulse);
    close(
        a.velocity.x + R * a.angular_velocity.z,
        b.velocity.x - 0.75 * b.angular_velocity.z,
    );
}

#[test]
fn ambiguous_side_degenerate_axes_and_invalid_radii_are_rejected() {
    let a = Body::new(1., Vec3::ZERO).unwrap();
    let mut b = Body::new(1., -Vec3::Y).unwrap();
    let mut bodies = [a, b.clone()];
    for radius in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, radius, &bodies).is_none());
    }
    let bad = Vec3::new(f64::NAN, 0., 0.);
    for (shaft, axis) in [
        (Vec3::ZERO, Vec3::X),
        (Vec3::Z, Vec3::ZERO),
        (Vec3::Z, -Vec3::Z),
        (bad, Vec3::X),
        (Vec3::Z, bad),
    ] {
        assert!(Drive::rack_pinion(0, 1, shaft, axis, R, &bodies).is_none());
    }
    assert!(Drive::rack_pinion(0, 0, Vec3::Z, Vec3::X, R, &bodies).is_none());
    assert!(Drive::rack_pinion(0, 2, Vec3::Z, Vec3::X, R, &bodies).is_none());
    b.position = Vec3::ZERO;
    bodies[1] = b;
    assert!(Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, R, &bodies).is_none());
}
