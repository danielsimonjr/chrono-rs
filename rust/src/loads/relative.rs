//! Relative application-frame kinematics from ChLoadBodyBody::ComputeQ
//! and ChLoadBodyBodyBushingGeneric::ComputeBodyBodyForceTorque.

use super::Bushing;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::Body;

fn valid_rotation(q: Quat) -> bool {
    q.is_finite() && q.norm() >= f64::MIN_POSITIVE
}

fn attachment(body: &Body, local: Frame) -> Option<(Frame, Vec3)> {
    if !valid_rotation(body.orientation) || !valid_rotation(local.rotation) {
        return None;
    }
    let pose = body.frame();
    let arm = pose.rotation.rotate(local.position);
    let position = pose.position + arm;
    let velocity = body.velocity + body.angular_velocity.cross(arm);
    let frame = Frame::new(position, pose.rotation * local.rotation.normalized());
    (position.is_finite() && velocity.is_finite()).then_some((frame, velocity))
}

fn principal_vector(q: Quat) -> Vec3 {
    // Choose the shortest arc before atan2 to retain tiny angles near -1.
    let v = if q.w < 0.0 { -q.vector() } else { q.vector() };
    let sin_half = v.norm();
    if sin_half == 0.0 {
        return Vec3::ZERO;
    }
    v * (2.0 * sin_half.atan2(q.w.abs()) / sin_half)
}

fn components(linear: Vec3, angular: Vec3) -> [f64; 6] {
    [
        linear.x, linear.y, linear.z, angular.x, angular.y, angular.z,
    ]
}

/// `ChLoadBodyBody::GetAbsoluteFrameA` and `GetAbsoluteFrameB`: the attachment frames of A and B in world axes.
pub(super) fn absolute_frames(mount: &Bushing, bodies: &[Body]) -> Option<[Frame; 2]> {
    let (fa, _) = attachment(bodies.get(mount.a)?, mount.local_a)?;
    let (fb, _) = attachment(bodies.get(mount.b)?, mount.local_b)?;
    Some([fa, fb])
}

/// A relative to B, expressed in B's attachment axes. The last three rate
/// components give the relative angular velocity.
pub(super) fn relative(
    mount: &Bushing,
    bodies: &[Body],
) -> Option<([f64; 6], [f64; 6], Frame, Frame)> {
    if mount.a == mount.b || !valid_rotation(mount.neutral.rotation) {
        return None;
    }
    let a = bodies.get(mount.a)?;
    let b = bodies.get(mount.b)?;
    let (fa, va) = attachment(a, mount.local_a)?;
    let (fb, vb) = attachment(b, mount.local_b)?;
    let to_b = fb.rotation.conjugate();
    let offset = fa.position - fb.position;

    // Chrono adds the neutral translation in B and postmultiplies the
    // relative rotation. A full composition would rotate that translation.
    let position = to_b.rotate(offset) + mount.neutral.position;
    let rotation = to_b * fa.rotation * mount.neutral.rotation.normalized();
    let displacement = components(position, principal_vector(rotation));

    // Differentiate R_B^T (p_A - p_B), including the moving basis.
    let velocity = to_b.rotate(va - vb - b.angular_velocity.cross(offset));
    let spin = to_b.rotate(a.angular_velocity - b.angular_velocity);
    let rate = components(velocity, spin);
    displacement
        .iter()
        .chain(&rate)
        .all(|v| v.is_finite())
        .then_some((displacement, rate, fa, fb))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn fixture() -> (Bushing, [Body; 2]) {
        let mount = Bushing {
            a: 0,
            b: 1,
            local_a: Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::X, 0.3)),
            local_b: Frame::new(-Vec3::Z, Quat::from_axis_angle(Vec3::Y, -0.7)),
            stiffness: [[0.; 6]; 6],
            damping: [[0.; 6]; 6],
            neutral: Frame::IDENTITY,
            preload: [0.; 6],
            yield_force: None,
            plastic: Vec3::ZERO,
            consistent_damping: false,
            compiled_quirks: false,
        };
        let mut a = Body::new(1., Vec3::new(2., 3., -1.)).unwrap();
        let mut b = Body::new(2., Vec3::new(-2., 0., 4.)).unwrap();
        a.orientation = Quat::from_axis_angle(Vec3::Z, 0.9);
        b.orientation = Quat::from_axis_angle(Vec3::X, 0.4);
        (mount, [a, b])
    }

    #[test]
    fn co_rotating_offset_frames_have_no_damping_rate() {
        let (mount, mut bodies) = fixture();
        let spin = Vec3::new(0.2, -1., 3.);
        for body in &mut bodies {
            body.angular_velocity = spin;
            body.velocity = Vec3::new(1., 2., -3.) + spin.cross(body.position);
        }
        let (_, rate, fa, fb) = relative(&mount, &bodies).unwrap();
        assert_eq!(fa, bodies[0].frame() * mount.local_a);
        assert_eq!(fb, bodies[1].frame() * mount.local_b);
        assert!(rate.iter().all(|x| x.abs() < 1e-12));
    }

    #[test]
    fn relative_rates_match_central_differences_of_pose() {
        let (mount, mut bodies) = fixture();
        bodies[0].angular_velocity = Vec3::new(0.6, 0.1, -0.7);
        bodies[1].angular_velocity = Vec3::new(-0.3, 0.8, 0.4);
        bodies[0].velocity = Vec3::Y;
        bodies[1].velocity = Vec3::X * 2.;
        let (_, rate, _, _) = relative(&mount, &bodies).unwrap();
        let pose = |t: f64| {
            let moved = |body: &Body, local: Frame| {
                let w = body.angular_velocity;
                Frame::new(
                    body.position + body.velocity * t,
                    Quat::from_axis_angle(w, w.norm() * t) * body.orientation,
                ) * local
            };
            moved(&bodies[1], mount.local_b).inverse() * moved(&bodies[0], mount.local_a)
        };
        let h = 1e-5;
        let (plus, minus, center) = (pose(h), pose(-h), pose(0.));
        let velocity = (plus.position - minus.position) / (2. * h);
        let mut spin = Vec3::ZERO;
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            let derivative = (plus.rotation.rotate(axis) - minus.rotation.rotate(axis)) / (2. * h);
            spin += center.rotation.rotate(axis).cross(derivative) * 0.5;
        }
        for (v, expected) in rate.into_iter().zip(components(velocity, spin)) {
            assert!((v - expected).abs() < 1e-8);
        }
    }

    #[test]
    fn neutral_components_and_principal_rotation_precede_plastic_offset() {
        let (mut mount, mut bodies) = fixture();
        mount.local_a = Frame::IDENTITY;
        mount.local_b = Frame::IDENTITY;
        bodies[0].orientation = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        bodies[1].orientation = Quat::IDENTITY;
        mount.plastic = Vec3::Y;
        mount.neutral = Frame::new(Vec3::Y, Quat::from_axis_angle(Vec3::Y, FRAC_PI_2));
        // q_x(90°) q_y(90°) is a 120° turn about (1,1,1).
        let (d, _, _, _) = relative(&mount, &bodies).unwrap();
        assert_eq!(&d[..3], &[4., 4., -5.]);
        assert!(d[3..]
            .iter()
            .all(|v| (v - 2. * PI / (3. * 3_f64.sqrt())).abs() < 1e-12));
        mount.neutral.rotation = Quat::from_axis_angle(Vec3::X, PI);
        let (d, _, _, _) = relative(&mount, &bodies).unwrap();
        assert!((d[3] + FRAC_PI_2).abs() < 1e-12);
    }

    #[test]
    fn rejects_invalid_indices_and_nonfinite_motion() {
        let (mut mount, mut bodies) = fixture();
        mount.b = 2;
        assert!(relative(&mount, &bodies).is_none());
        mount.b = 1;
        bodies[0].velocity.x = f64::NAN;
        assert!(relative(&mount, &bodies).is_none());
    }
}
