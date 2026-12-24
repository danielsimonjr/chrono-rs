//! Free pinion and rack: a single tangential impulse at a shared pitch point.
use chrono_rs::{
    drive::Drive,
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, System},
};

fn close(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-11,
        "{actual:?} vs {expected:?}"
    );
}

fn assembly(side: f64, rotation: Quat, spin: f64) -> System {
    let mut world = System::new(Vec3::ZERO);
    let mut a = Body::new(2., Vec3::ZERO).unwrap();
    let mut b = Body::new(4., Vec3::new(0.7, side * 1.3, -0.4)).unwrap();
    // Unit spherical inertias isolate impulse transfer from gyroscopic motion.
    a.orientation = Quat::from_axis_angle(Vec3::Y, 0.35);
    b.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), -0.8);
    world.add_body(a);
    world.add_body(b);
    // Projection perpendicular to the shaft leaves +X as the rack tangent.
    let drive =
        Drive::rack_pinion(0, 1, Vec3::Z, Vec3::new(2., 0., 1.), 0.5, world.bodies()).unwrap();
    world.joints.push(Joint::Drive(drive));

    // Reorient the whole assembly *after* specifying the two world axes.
    let origin = Vec3::new(-2., 5., 0.3);
    let drift = Vec3::new(0.25, -1.5, 0.7);
    let omega = Vec3::new(-0.3, 1.4, 0.8);
    for index in 0..2 {
        let body = world.body_mut(index).unwrap();
        let offset = rotation.rotate(body.position);
        body.position = origin + offset;
        body.orientation = rotation * body.orientation;
        body.velocity = drift + omega.cross(offset);
        body.angular_velocity = omega;
    }
    world.body_mut(0).unwrap().angular_velocity += rotation.rotate(Vec3::Z * spin);
    world
}

#[test]
fn common_rigid_motion_generates_no_impulse() {
    let rotation = Quat::from_axis_angle(Vec3::new(-2., 1., 0.3), 1.8);
    let mut world = assembly(-1., rotation, 0.);
    let before = world.bodies().to_vec();
    world.step(0.001).unwrap();
    for (body, initial) in world.bodies().iter().zip(before) {
        close(body.velocity, initial.velocity);
        close(body.angular_velocity, initial.angular_velocity);
    }
}

fn momentum(world: &System) -> (Vec3, Vec3) {
    let [a, b] = world.bodies() else {
        unreachable!()
    };
    (
        a.linear_momentum() + b.linear_momentum(),
        a.angular_momentum_about(Vec3::ZERO) + b.angular_momentum_about(Vec3::ZERO),
    )
}

#[test]
fn pitch_impulse_on_either_side_is_frame_invariant_and_conserves_momentum() {
    for rotation in [
        Quat::IDENTITY,
        Quat::from_axis_angle(Vec3::new(2., 3., -1.), 2.1),
    ] {
        for side in [-1., 1.] {
            let mut world = assembly(side, rotation, 3.);
            let (linear, angular) = momentum(&world);
            let before = world.bodies().to_vec();
            world.step(0.001).unwrap();
            let a = world.body(0).unwrap();
            let b = world.body(1).unwrap();

            // The pitch point lies at (0, side*0.5, 0) relative to A.
            // The two perpendicular moment arms squared are 0.25 and 0.80.
            // Relative speed is side*1.5 and inverse effective mass is 1.8.
            let j = -side * 1.5 / 1.8;
            let impulse = rotation.rotate(Vec3::X * j);
            close(a.velocity - before[0].velocity, -impulse / 2.);
            close(b.velocity - before[1].velocity, impulse / 4.);
            close(
                a.angular_velocity - before[0].angular_velocity,
                rotation.rotate(Vec3::Z * (side * 0.5 * j)),
            );
            close(
                b.angular_velocity - before[1].angular_velocity,
                rotation.rotate(Vec3::new(0., 0.4, side * 0.8) * j),
            );
            let (new_linear, new_angular) = momentum(&world);
            close(new_linear, linear);
            close(new_angular, angular);
        }
    }
}
