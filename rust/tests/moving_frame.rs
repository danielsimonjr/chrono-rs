//! Check nested motion against an independently sampled trajectory.
use chrono_rs::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
};

fn close(a: Vec3, b: Vec3, tol: f64) {
    assert!((a - b).norm() < tol, "{a:?} vs {b:?}");
}

fn same(a: MovingFrame, b: MovingFrame) {
    for (x, y) in [
        (a.frame.position, b.frame.position),
        (a.velocity, b.velocity),
        (a.angular_velocity, b.angular_velocity),
        (a.acceleration, b.acceleration),
        (a.angular_acceleration, b.angular_acceleration),
    ] {
        close(x, y, 1e-11);
    }
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        close(
            a.frame.rotation.rotate(axis),
            b.frame.rotation.rotate(axis),
            1e-11,
        );
    }
}

fn trajectory(t: f64) -> (MovingFrame, MovingFrame) {
    let parent = MovingFrame {
        frame: Frame::new(
            Vec3::new(t * t, t, 1.),
            Quat::from_axis_angle(Vec3::Z, 0.3 + t + t * t),
        ),
        velocity: Vec3::new(2. * t, 1., 0.),
        acceleration: 2. * Vec3::X,
        angular_velocity: (1. + 2. * t) * Vec3::Z,
        angular_acceleration: 2. * Vec3::Z,
    };
    let child = MovingFrame {
        frame: Frame::new(
            Vec3::new(t, 1. - t * t, 0.5),
            Quat::from_axis_angle(Vec3::Y, t - 1.5 * t * t),
        ),
        velocity: Vec3::new(1., -2. * t, 0.),
        acceleration: -2. * Vec3::Y,
        angular_velocity: (1. - 3. * t) * Vec3::Y,
        angular_acceleration: -3. * Vec3::Y,
    };
    (parent, child)
}

#[test]
fn moving_child_with_nonparallel_spin_matches_position_derivatives() {
    let t = 0.2;
    let h = 1e-4;
    let (a, b) = trajectory(t);
    let composed = a.to_world(b);
    for point in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
        let at = |time| {
            let (a, b) = trajectory(time);
            a.frame.transform_point(b.frame.transform_point(point))
        };
        let sample = composed.to_world(Frame::new(point, Quat::IDENTITY).into());
        close(sample.frame.position, at(t), 1e-13);
        close(sample.velocity, (at(t + h) - at(t - h)) / (2. * h), 2e-7);
        close(
            sample.acceleration,
            (at(t + h) - 2. * at(t) + at(t - h)) / (h * h),
            5e-7,
        );
    }
}

#[test]
fn composition_inverse_and_relative_motion_agree() {
    let (a, b) = trajectory(0.4);
    let (c, _) = trajectory(-0.8);
    same(a.to_local(a.to_world(b)), b);
    same(a.to_world(a.to_local(c)), c);
    same(a.to_world(a.inverse()), MovingFrame::default());
    same(a.inverse().to_world(a), MovingFrame::default());
    same(a.to_world(b).to_world(c), a.to_world(b.to_world(c)));
    same(a.to_world(b).inverse(), b.inverse().to_world(a.inverse()));
}

#[test]
fn relative_translation_retains_small_offset_at_large_origin() {
    let (mut a, mut b) = trajectory(0.3);
    a.frame.position = Vec3::new(1e15, -1e15, 1e15);
    b.frame.position = a.frame.position + Vec3::X * 0.25;
    close(
        a.to_local(b).frame.position,
        a.frame.rotation.conjugate().rotate(Vec3::X * 0.25),
        1e-15,
    );
}

// ChBodyAuxRef::velocity_setters, with the REF origin instantaneously at rest.
#[test]
fn stationary_reference_on_spinning_body() {
    let mut body = chrono_rs::physics::Body::new(1., Vec3::ZERO).unwrap();
    body.set_com_to_reference(Frame::new(27.3 * Vec3::X, Quat::IDENTITY))
        .unwrap();
    body.set_reference_to_world(Frame::IDENTITY).unwrap();
    body.velocity = 28.665 * Vec3::Y;
    body.angular_velocity = 1.05 * Vec3::Z;
    let motion = body.reference_moving_frame();
    close(motion.frame.position, Vec3::ZERO, 1e-12);
    close(motion.velocity, Vec3::ZERO, 1e-12);
    close(motion.acceleration, 30.09825 * Vec3::X, 1e-12);
}

#[test]
fn relocating_mass_center_preserves_reference_motion() {
    let mut body = chrono_rs::physics::Body::new(1., Vec3::new(1., -2., 0.5)).unwrap();
    body.orientation = Quat::new(0.8, 0., 0.6, 0.);
    body.velocity = Vec3::new(0.5, -0.25, 1.);
    body.angular_velocity = Vec3::new(1.4, -2.2, 3.6);
    body.acceleration = Vec3::new(4., -3., 4.);
    body.angular_acceleration = Vec3::new(-2., 1., 3.);
    let reference = body.moving_frame();
    // Absolute COM values from ChBodyAuxRef::SetFrameCOMToRef.
    for (offset, position, velocity, acceleration) in [
        (
            Frame::new(Vec3::new(0.25, -0.5, 1.), Quat::new(0.5, -0.5, 0.5, 0.5)),
            Vec3::new(2.03, -2.5, 0.54),
            Vec3::new(2.212, 3.402, 2.566),
            Vec3::new(-11.0524, 4.1408, 12.8492),
        ),
        (
            Frame::new(Vec3::new(-0.5, 1., 0.75), Quat::new(0.6, 0.8, 0., 0.)),
            Vec3::new(1.58, -1., 1.19),
            Vec3::new(-4.618, 0.872, 3.676),
            Vec3::new(-8.2364, -22.0512, -8.2688),
        ),
    ] {
        body.set_com_to_reference(offset).unwrap();
        same(body.reference_moving_frame(), reference);
        close(body.position, position, 1e-12);
        close(body.velocity, velocity, 1e-12);
        close(body.acceleration, acceleration, 1e-12);
    }
    let com = body.moving_frame();
    body.set_reference_to_com(Frame::IDENTITY).unwrap();
    same(body.reference_moving_frame(), com);
}

#[test]
fn invalid_reference_edits_are_atomic() {
    let mut body = chrono_rs::physics::Body::new(1., Vec3::X).unwrap();
    body.angular_velocity = 10. * Vec3::Z;
    let before = body.moving_frame();
    for pose in [
        Frame {
            position: Vec3::X,
            rotation: Quat::new(0., 0., 0., 0.),
        },
        Frame::new(Vec3::new(f64::NAN, 0., 0.), Quat::IDENTITY),
    ] {
        assert!(body.set_com_to_reference(pose).is_err());
        assert!(body.set_reference_to_world(pose).is_err());
        assert!(body.set_reference_to_com(pose).is_err());
    }
    let huge = Frame::new(f64::MAX * Vec3::X, Quat::IDENTITY);
    assert!(body.set_com_to_reference(huge).is_err());
    assert!(body.set_reference_to_com(huge).is_err());
    assert_eq!(body.moving_frame(), before);
    assert_eq!(body.reference_to_com, Frame::IDENTITY);
}
