//! Helical joint mechanics following ChLinkLockScrew's z = tau * angle.
use chrono_rs::{
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, System},
};
use std::f64::consts::TAU;

fn near(a: Vec3, b: Vec3, tolerance: f64) {
    assert!((a - b).norm() < tolerance, "{a:?} vs {b:?}");
}

fn grounded() -> System {
    let mut s = System::new(Vec3::ZERO);
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    s.add_body(base);
    s.add_body(Body::new(2., Vec3::ZERO).unwrap());
    s
}

#[test]
fn signed_lead_accumulates_travel_across_multiple_turns() {
    let axis = Vec3::new(0., 0.6, 0.8);
    let initial = Quat::from_axis_angle(Vec3::Y, 0.37);
    let start = Vec3::new(-2., 1., 0.5);
    for lead in [0.4, -0.4] {
        let mut s = grounded();
        s.body_mut(0).unwrap().orientation = Quat::from_axis_angle(Vec3::Z, 0.74);
        let moving = s.body_mut(1).unwrap();
        moving.position = start;
        moving.orientation = initial;
        moving.angular_velocity = TAU * axis;
        moving.velocity = lead * axis;
        let screw = Joint::screw(0, 1, start, 3. * axis, lead, s.bodies()).unwrap();
        s.joints.push(screw);
        // One revolution per second. Cross both the +/-pi angle seam and
        // the quaternion sign change without resetting axial displacement.
        for i in 1..=144 {
            s.step(1. / 64.).unwrap();
            let turns = i as f64 / 64.;
            let b = s.body(1).unwrap();
            near(b.position, start + turns * lead * axis, 1e-8);
            near(b.angular_velocity, TAU * axis, 1e-8);
            let expected = Quat::from_axis_angle(axis, turns * TAU) * initial;
            near(
                b.orientation.rotate(Vec3::X),
                expected.rotate(Vec3::X),
                1e-8,
            );
        }
    }
}

#[test]
fn axial_force_back_drives_the_thread_and_transverse_loads_are_reacted() {
    for lead in [TAU * 0.25, -TAU * 0.25] {
        let mut s = grounded();
        let screw = Joint::screw(0, 1, Vec3::ZERO, Vec3::Z, lead, s.bodies()).unwrap();
        s.joints.push(screw);
        let b = s.body_mut(1).unwrap();
        b.inertia = Vec3::new(1., 2., 3.);
        b.apply_force(Vec3::new(7., -5., 16.));
        b.apply_torque(Vec3::new(-2., 3., 0.));
        let dt = 0.125;
        s.step(dt).unwrap();
        // Generalized axial force is F * pitch. Rotational inertia about
        // the guide includes the translating mass reflected by pitch^2.
        let pitch = lead / TAU;
        let omega = dt * 16. * pitch / (3. + 2. * pitch * pitch);
        let b = s.body(1).unwrap();
        near(b.angular_velocity, omega * Vec3::Z, 1e-10);
        near(b.velocity, pitch * omega * Vec3::Z, 1e-10);
        near(b.position, dt * pitch * omega * Vec3::Z, 1e-10);
    }
}

#[test]
fn offset_anchors_follow_a_translating_and_rotating_guide_after_travel() {
    let mut s = System::new(Vec3::ZERO);
    let mut base = Body::new(1., Vec3::new(-0.2, 0.1, 0.3)).unwrap();
    let mut nut = Body::new(2., Vec3::new(0.1, -0.2, 0.4)).unwrap();
    let point = Vec3::new(0.1, 0.15, 0.2);
    let arm_a = point - base.position;
    let arm_b = point - nut.position;
    let lead = 0.2;
    let drift = Vec3::new(-1., 0.3, 0.5);
    let spin = Vec3::Z;
    let relative_speed = 1.2;
    base.angular_velocity = spin;
    base.velocity = drift + spin.cross(base.position);
    nut.angular_velocity = spin + relative_speed * Vec3::X;
    s.add_body(base);
    s.add_body(nut);
    let screw = Joint::screw(0, 1, point, Vec3::X, lead, s.bodies()).unwrap();
    s.joints.push(screw);
    // Two prior turns leave both frames aligned. B's anchor velocity
    // includes the orbital motion at its displaced location.
    let nut = s.body_mut(1).unwrap();
    nut.position += 2. * lead * Vec3::X;
    let anchor = nut.position + arm_b;
    nut.velocity = drift + spin.cross(anchor) + relative_speed * lead / TAU * Vec3::X
        - nut.angular_velocity.cross(arm_b);
    let initial_velocity = nut.velocity;
    let dt = 0.0005;
    s.step(dt).unwrap();
    near(s.body(1).unwrap().velocity, initial_velocity, 1e-9);
    for _ in 0..99 {
        s.step(dt).unwrap();
    }
    let (a, b) = (s.body(0).unwrap(), s.body(1).unwrap());
    let axis = a.orientation.rotate(Vec3::X);
    assert!(axis.y > 0.03);
    near(b.orientation.rotate(Vec3::X), axis, 1e-6);
    let gap =
        (b.position + b.orientation.rotate(arm_b)) - (a.position + a.orientation.rotate(arm_a));
    let relative = a
        .orientation
        .conjugate()
        .rotate(b.orientation.rotate(Vec3::Y));
    let angle = relative.z.atan2(relative.y);
    assert!(angle > 0.03);
    near(gap, lead * (2. + angle / TAU) * axis, 1e-6);
}

#[test]
fn invalid_geometry_body_pairs_and_leads_are_rejected() {
    let mut s = grounded();
    let point = Vec3::ZERO;
    let axis = Vec3::Z;
    let invalid = Vec3::new(1., 0., f64::NAN);
    for (a, b, p, n, lead) in [
        (0, 0, point, axis, 1.),
        (0, 2, point, axis, 1.),
        (0, 1, invalid, axis, 1.),
        (0, 1, point, invalid, 1.),
        (0, 1, point, Vec3::ZERO, 1.),
        (0, 1, point, axis, 0.),
        (0, 1, point, axis, f64::NAN),
        (0, 1, point, axis, f64::INFINITY),
    ] {
        assert!(Joint::screw(a, b, p, n, lead, s.bodies()).is_none());
    }
    s.body_mut(1).unwrap().fixed = true;
    assert!(Joint::screw(0, 1, point, axis, 1., s.bodies()).is_none());
}
