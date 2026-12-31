//! Screw joint following ChLinkLockScrew. A cylindrical guide supplies
//! four rows. A fifth couples axial travel to the relative twist.

mod twist;

use super::{components, pair, row, slide, Body, Constraint, Joint, Vec3};
use std::f64::consts::TAU;

impl Joint {
    /// A helical guide attached to A through the world-space point and axis.
    /// Lead is B's signed travel along the axis per positive full revolution.
    pub fn screw(
        a: usize,
        b: usize,
        point: Vec3,
        axis: Vec3,
        lead: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        if !(lead / TAU).is_normal() {
            return None;
        }
        let Self::Prismatic {
            local_a,
            local_b,
            axis_a,
            relative,
            ..
        } = Self::prismatic(a, b, point, axis, bodies)?
        else {
            return None;
        };
        Some(Self::Screw {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            relative,
            lead,
        })
    }
}

pub(super) fn append(
    joint: Joint,
    previous: &[Body],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let Joint::Screw {
        a,
        b,
        local_a,
        local_b,
        axis_a,
        relative,
        lead,
    } = joint
    else {
        return Err(());
    };
    let (first, second) = pair(a, b, previous).ok_or(())?;
    if !(lead / TAU).is_normal()
        || !dt.is_finite()
        || dt <= 0.
        || !axis_a.is_finite()
        || axis_a.norm() < f64::MIN_POSITIVE
        || !relative.is_finite()
        || relative.norm() < f64::MIN_POSITIVE
    {
        return Err(());
    }
    let axis_a = axis_a.normalized();
    let relative = relative.normalized();
    let qa = first.frame().rotation;
    let qb = second.frame().rotation;
    let axis = qa.rotate(axis_a);
    let rb = qb.rotate(local_b);
    let arm = second.position - first.position + rb;
    let travel = axis.dot(arm - qa.rotate(local_a));
    let delta = qa.conjugate() * qb * relative.conjugate();
    let (error, gradient) = twist::coupling(delta, axis_a, travel, lead).ok_or(())?;

    // The axial direction follows A, so its moment arm extends to the
    // current anchor on B. Subtract the twist rate, expressed in A's
    // frame, from the travel rate. Solver angular velocities are local.
    let angular_a = qa.conjugate().rotate(axis.cross(arm)) + gradient;
    let angular_b = qb.conjugate().rotate(rb.cross(axis) - qa.rotate(gradient));
    let bias = error / dt;
    if !angular_a.is_finite() || !angular_b.is_finite() || !bias.is_finite() {
        return Err(());
    }
    slide::append(
        Joint::Slide {
            a,
            b,
            local_a,
            local_b,
            axis_a,
            axis_b: Some(relative.conjugate().rotate(axis_a)),
            plane: false,
            marker_b: None,
        },
        previous,
        dt,
        constraints,
    )?;
    let mut jac = row(a, -axis);
    jac.extend(components(6 * a + 3, angular_a));
    jac.extend(row(b, axis));
    jac.extend(components(6 * b + 3, angular_b));
    constraints.push(Constraint::bilateral(jac, bias));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, physics::System};

    #[test]
    fn axial_impulse_drives_both_handednesses() {
        for pitch in [-0.5, 0.5] {
            let mut system = System::default();
            let mut base = Body::new(1., Vec3::ZERO).unwrap();
            base.fixed = true;
            system.add_body(base);
            let mut nut = Body::new(2., Vec3::ZERO).unwrap();
            nut.velocity = Vec3::Z * 3. + Vec3::X;
            system.add_body(nut);
            let joint =
                Joint::screw(0, 1, Vec3::ZERO, Vec3::Z * 3., pitch * TAU, system.bodies()).unwrap();
            system.joints.push(joint);
            system.step(0.01).unwrap();
            let nut = system.body(1).unwrap();
            // Project onto v = pitch * omega with m = 2 and inertia = 1.
            let omega = 6. * pitch / (1. + 2. * pitch * pitch);
            assert!((nut.velocity - Vec3::Z * (pitch * omega)).norm() < 1e-9);
            assert!((nut.angular_velocity - Vec3::Z * omega).norm() < 1e-9);
        }
    }

    #[test]
    fn moving_guide_with_offset_anchors_after_one_turn() {
        let mut system = System::default();
        let mut a = Body::new(1., Vec3::ZERO).unwrap();
        let mut b = Body::new(1., Vec3::new(2., -1., 0.5)).unwrap();
        a.orientation = Quat::from_axis_angle(Vec3::Y, 0.3);
        b.orientation = Quat::from_axis_angle(Vec3::X, -0.6);
        let point = Vec3::X;
        let lead = 1.25;
        let joint = Joint::screw(0, 1, point, Vec3::Z, lead, &[a.clone(), b.clone()]).unwrap();
        let angle = TAU + 0.4;
        let turn = Quat::from_axis_angle(Vec3::Z, angle);
        let offset = turn.rotate(b.position - point);
        b.orientation = turn * b.orientation;
        b.position = point + offset + Vec3::Z * (lead * angle / TAU);
        a.velocity = Vec3::Y;
        a.angular_velocity = Vec3::new(0.2, 0.3, -0.4);
        b.angular_velocity = a.angular_velocity + Vec3::Z;
        b.velocity = a.velocity
            + a.angular_velocity.cross(b.position)
            + Vec3::Z.cross(offset)
            + Vec3::Z * (lead / TAU);
        system.add_body(a.clone());
        system.add_body(b.clone());
        system.joints.push(joint);
        system.step(0.001).unwrap();
        for (original, current) in [a, b].iter().zip(system.bodies()) {
            assert!((original.velocity - current.velocity).norm() < 1e-9);
            assert!((original.angular_velocity - current.angular_velocity).norm() < 1e-9);
        }
    }

    #[test]
    fn rejects_invalid_pitch_and_guide() {
        let body = Body::new(1., Vec3::ZERO).unwrap();
        let bodies = [body.clone(), body];
        for lead in [0., f64::MIN_POSITIVE, f64::INFINITY, f64::NAN] {
            assert!(Joint::screw(0, 1, Vec3::ZERO, Vec3::X, lead, &bodies).is_none());
        }
        assert!(Joint::screw(0, 1, Vec3::ZERO, Vec3::ZERO, 1., &bodies).is_none());
        assert!(Joint::screw(0, 0, Vec3::ZERO, Vec3::X, 1., &bodies).is_none());
    }
}
