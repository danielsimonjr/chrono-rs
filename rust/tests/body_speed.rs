//! ChBody speed limits are applied at updates, including after pose integration.
use chrono_rs::{
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
};

fn near(a: Vec3, b: Vec3) {
    assert!((a - b).norm() < 1e-10, "{a:?} != {b:?}");
}

#[test]
fn clamp_preserves_direction_and_validates_both_limits_first() {
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    b.velocity = Vec3::new(3., -4., 0.);
    b.angular_velocity = Vec3::new(f64::MAX, 0., f64::MAX);
    assert!(b.clamp_speed());
    assert_eq!(b.velocity.x, 3.);
    b.limit_speed = true;
    b.max_angular_speed = f32::NAN;
    assert!(!b.clamp_speed());
    assert_eq!(b.velocity.x, 3.);
    b.max_angular_speed = 3.;
    assert!(b.clamp_speed());
    near(b.velocity, Vec3::new(0.3, -0.4, 0.));
    near(b.angular_velocity, (Vec3::X + Vec3::Z).normalized() * 3.);
    b.max_linear_speed = 0.;
    b.max_angular_speed = 0.;
    assert!(b.clamp_speed());
    assert_eq!((b.velocity, b.angular_velocity), (Vec3::ZERO, Vec3::ZERO));
}

#[test]
fn applied_loads_move_the_pose_before_stored_rates_are_capped() {
    let mut sys = System::new(Vec3::ZERO);
    let mut b = Body::new(2., Vec3::ZERO).unwrap();
    b.limit_speed = true;
    b.max_linear_speed = 2.;
    b.max_angular_speed = 3.;
    b.velocity = Vec3::X * 1.95;
    b.angular_velocity = Vec3::Z * 2.95;
    b.apply_force_at(Vec3::X * 40., Vec3::ZERO);
    b.apply_torque(Vec3::Z * 20.);
    sys.add_body(b);
    sys.step(0.01).unwrap();
    let b = sys.body(0).unwrap();
    near(b.velocity, 2. * Vec3::X);
    near(b.angular_velocity, 3. * Vec3::Z);
    near(b.position, 0.0215 * Vec3::X);
    near(
        b.orientation.rotate(Vec3::X),
        Quat::from_axis_angle(Vec3::Z, 0.0315).rotate(Vec3::X),
    );
}

#[test]
fn disabling_gyro_keeps_external_torque_in_rotated_principal_axes() {
    let mut sys = System::new(Vec3::ZERO);
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    let q = Quat::from_axis_angle(Vec3::X, 0.8);
    b.orientation = q;
    b.inertia = Vec3::new(2., 3., 4.);
    b.angular_velocity = q.rotate(Vec3::X + Vec3::Y);
    b.use_gyro_torque = false;
    b.apply_torque(q.rotate(Vec3::Z * 4.));
    sys.add_body(b);
    sys.step(0.1).unwrap();
    near(
        sys.body(0).unwrap().angular_velocity,
        q.rotate(Vec3::X + Vec3::Y + 0.1 * Vec3::Z),
    );
}

#[test]
fn rebound_uses_the_limited_incoming_speed() {
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        let mut sys = System::new(Vec3::ZERO);
        sys.joint_solver = solver;
        assert!(sys.set_nsc(Some(Nsc {
            restitution: 0.5,
            recovery: 0.,
            ..Nsc::default()
        })));
        let mut fixed = Body::new(1., Vec3::ZERO).unwrap();
        fixed.fixed = true;
        fixed.radius = 0.5;
        sys.add_body(fixed);
        let mut b = Body::new(1., 0.999 * Vec3::Z).unwrap();
        b.radius = 0.5;
        b.velocity = -10. * Vec3::Z;
        b.limit_speed = true;
        b.max_linear_speed = 2.;
        sys.add_body(b);
        sys.step(0.001).unwrap();
        near(sys.body(1).unwrap().velocity, Vec3::Z);
        near(sys.contact_load(1).unwrap().force * 0.001, 3. * Vec3::Z);
    }
}
