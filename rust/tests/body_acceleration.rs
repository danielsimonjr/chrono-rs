//! Rigid motion and relative acceleration in rotating frames.
use chrono_rs::{
    joints::Solver,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
};

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-9,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn rotating_frame_includes_coriolis_and_centripetal_terms() {
    let mut b = Body::new(1., Vec3::X * 12.).unwrap();
    b.orientation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
    b.velocity = Vec3::Y * 4.;
    b.acceleration = -Vec3::Z;
    b.angular_velocity = Vec3::Z * 2.;
    b.angular_acceleration = Vec3::Z * 3.;
    let p = Vec3::X;
    let v = Vec3::Y * 2.;
    let a = Vec3::X * 5.;
    let world = b.point_to_world(p);
    let speed = b.velocity_to_world(p, v);
    let acc = b.acceleration_to_world(p, v, a);
    close(b.point_acceleration(p), Vec3::new(-3., -4., -1.));
    close(b.acceleration_at(world), b.point_acceleration(p));
    close(speed, Vec3::new(-4., 4., 0.));
    close(acc, Vec3::new(-3., -7., -1.));
    close(b.acceleration_to_local(world, speed, acc), a);
}

#[test]
fn acceleration_precedes_outgoing_speed_clamp_and_survives_failed_step() {
    let mut s = System::new(Vec3::ZERO);
    let mut b = Body::new(2., Vec3::ZERO).unwrap();
    b.limit_speed = true;
    b.max_linear_speed = 1.;
    b.max_angular_speed = 1.;
    b.velocity = Vec3::X * 5.;
    b.angular_velocity = Vec3::Z * 4.;
    b.apply_force(Vec3::X * 6.);
    b.apply_torque(Vec3::Z * 7.);
    s.add_body(b);
    s.step(0.1).unwrap();
    let b = s.body(0).unwrap();
    close(b.acceleration, Vec3::X * 3.);
    close(b.angular_acceleration, Vec3::Z * 7.);
    close(b.velocity, Vec3::X);
    close(b.angular_velocity, Vec3::Z);
    let saved = s.checkpoint().unwrap();
    let mut replay = System::from_checkpoint(&saved).unwrap();
    assert!(replay.step(-0.1).is_err());
    assert_eq!(saved, replay.checkpoint().unwrap());
    replay.step(0.1).unwrap();
    close(replay.body(0).unwrap().acceleration, Vec3::ZERO);
    close(replay.body(0).unwrap().angular_acceleration, Vec3::ZERO);
}

#[test]
fn acceleration_includes_solved_contact_impulse() {
    for solver in [Solver::Psor, Solver::BarzilaiBorweinContact] {
        let mut s = System::new(Vec3::ZERO);
        s.joint_solver = solver;
        assert!(s.set_nsc(Some(Nsc {
            friction: 0.,
            restitution: 0.5,
            recovery: 0.,
            ..Nsc::default()
        })));
        let mut floor = Body::new(1., Vec3::ZERO).unwrap();
        floor.fixed = true;
        floor.radius = 0.5;
        s.add_body(floor);
        let mut ball = Body::new(2., Vec3::Z * 0.999).unwrap();
        ball.radius = 0.5;
        ball.velocity = -Vec3::Z * 2.;
        s.add_body(ball);
        s.step(0.01).unwrap();
        close(s.body(0).unwrap().acceleration, Vec3::ZERO);
        let a = s.body(1).unwrap().acceleration;
        close(a, 300. * Vec3::Z);
        close(a, s.contact_load(1).unwrap().force / 2.);
    }
}
