//! Velocity constraint at the pitch point of ChLinkMateRackPinion::Update
//! (ChLinkMate.cpp), with zero pressure and helix angles.

use super::{frames, local_axis, Body, Drive, Frame, Kind, Vec3};

impl Drive {
    /// Couple pinion A to rack B at a common pitch point. The shaft and
    /// rack directions are initially world-space vectors and subsequently
    /// follow A and B respectively. Body origins locate the pinion center
    /// and the rack line. Add separate bearings and guides as needed.
    pub fn rack_pinion(
        a: usize,
        b: usize,
        shaft: Vec3,
        direction: Vec3,
        radius: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = frames(a, b, bodies)?;
        let axis_a = local_axis(first, shaft)?;
        let axis_b = local_axis(second, direction)?;
        contact(first, second, axis_a, axis_b, radius)?;
        Some(Self {
            a,
            b,
            axis_a,
            speed: 0.,
            limit: None,
            kind: Kind::RackPinion { axis_b, radius },
        })
    }
}

/// World tangent and local angular coefficients for (vB - vA) at contact.
pub(super) fn contact(
    first: Frame,
    second: Frame,
    axis_a: Vec3,
    axis_b: Vec3,
    radius: f64,
) -> Option<(Vec3, Vec3, Vec3)> {
    if !radius.is_finite()
        || radius <= 0.
        || !axis_a.is_finite()
        || axis_a.norm() < f64::MIN_POSITIVE
        || !axis_b.is_finite()
        || axis_b.norm() < f64::MIN_POSITIVE
    {
        return None;
    }
    let shaft = first.rotation.rotate(axis_a.normalized());
    let direction = second.rotation.rotate(axis_b.normalized());
    // Handle roundoff from transforming parallel axes through two frames.
    const TOL: f64 = 32. * f64::EPSILON;
    let normal = shaft.cross(direction);
    if !normal.is_finite() || normal.norm() <= TOL {
        return None;
    }
    let normal = normal.normalized();
    let tangent = normal.cross(shaft).normalized();
    let separation = second.position - first.position;
    let side = separation.dot(normal);
    let scale = separation
        .x
        .abs()
        .max(separation.y.abs())
        .max(separation.z.abs());
    if !side.is_finite() || side.abs() <= TOL * scale {
        return None;
    }

    // The contact is one pitch radius toward the rack. Both lever arms
    // reach that same point even if B is offset along the shaft.
    let arm_a = normal * radius.copysign(side);
    let arm_b = arm_a - separation;
    let angular_a = first.rotation.conjugate().rotate(tangent.cross(arm_a));
    let angular_b = second.rotation.conjugate().rotate(arm_b.cross(tangent));
    (angular_a.is_finite() && angular_b.is_finite()).then_some((tangent, angular_a, angular_b))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Joint, math::Quat, physics::System};

    #[test]
    fn projected_direction_and_local_moments_reproduce_pitch_velocity() {
        let first = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Y, 0.4));
        let second = Frame::new(Vec3::new(5., -3., 2.), Quat::from_axis_angle(Vec3::X, -0.8));
        let shaft = local_axis(first, Vec3::Z).unwrap();
        let direction = local_axis(second, Vec3::X + Vec3::Z).unwrap();
        let (t, a, b) = contact(first, second, shaft, direction, 2.).unwrap();
        assert!((t - Vec3::X).norm() < 1e-12);
        let point = Vec3::new(1., -2., 0.);
        let wa = Vec3::new(0.3, -1., 0.5);
        let wb = Vec3::new(-2., 0.7, 1.5);
        let va = first.rotation.rotate(wa).cross(point - first.position);
        let vb = second.rotation.rotate(wb).cross(point - second.position);
        assert!((wa.dot(a) + wb.dot(b) - (vb - va).dot(t)).abs() < 1e-12);
    }

    #[test]
    fn rack_side_reverses_translation_and_reflects_mass() {
        for side in [-1., 1.] {
            let mut system = System::default();
            let mut ground = Body::new(1., Vec3::ZERO).unwrap();
            ground.fixed = true;
            let mut pinion = Body::new(1., Vec3::ZERO).unwrap();
            pinion.angular_velocity = Vec3::Z * 3.;
            let center = Vec3::Y * (0.5 * side);
            system.add_body(ground);
            system.add_body(pinion);
            system.add_body(Body::new(2., center).unwrap());
            let bodies = system.bodies();
            let bearing = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Z, bodies).unwrap();
            let guide = Joint::prismatic(0, 2, center, Vec3::X, bodies).unwrap();
            let drive = Drive::rack_pinion(1, 2, Vec3::Z, Vec3::X, 0.5, bodies).unwrap();
            system.joints.extend([bearing, guide, Joint::Drive(drive)]);
            system.step(0.01).unwrap();
            // I + m R² = 1.5, so the final speed is 3/1.5 rad/s.
            assert!((system.bodies()[1].angular_velocity.z - 2.).abs() < 1e-8);
            assert!((system.bodies()[2].velocity.x + side).abs() < 1e-8);
        }
    }

    #[test]
    fn rejects_invalid_geometry_and_ambiguous_side() {
        let mut a = Body::new(1., Vec3::ZERO).unwrap();
        let mut b = Body::new(1., Vec3::Y).unwrap();
        a.orientation = Quat::from_axis_angle(Vec3::X, 0.6);
        b.orientation = Quat::from_axis_angle(Vec3::Y, -0.4);
        let mut bodies = [a, b];
        for radius in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, radius, &bodies).is_none());
        }
        assert!(Drive::rack_pinion(0, 1, Vec3::Z, -Vec3::Z, 1., &bodies).is_none());
        bodies[1].position = Vec3::X + Vec3::Z;
        assert!(Drive::rack_pinion(0, 1, Vec3::Z, Vec3::X, 1., &bodies).is_none());
    }
}
