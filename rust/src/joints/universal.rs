//! Angular row of ChLinkUniversal in src/chrono/physics/ChLinkUniversal.cpp.
//! Joint::Anchored supplies the three translational rows.

use super::{components, pair, Joint, Rotation};
use crate::{
    math::{Quat, Vec3},
    physics::Body,
    solver::Constraint,
};

/// World-space load on one body of a universal joint at the end of a step.
/// The anchor and mass center are captured with the load, so later changes
/// to a body's pose cannot change the reported moment arms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UniversalReaction {
    /// World position of this body's joint anchor in metres.
    pub anchor: Vec3,
    /// Reaction force in newtons.
    pub force: Vec3,
    /// Moment about this body's anchor in N·m.
    pub torque: Vec3,
    /// World position of this body's center of mass in metres.
    pub center: Vec3,
    /// Moment about this body's center of mass in N·m.
    pub center_torque: Vec3,
}

impl UniversalReaction {
    fn new(anchor: Vec3, center: Vec3, force: Vec3, torque: Vec3) -> Result<Self, ()> {
        let center_torque = torque + (anchor - center).cross(force);
        if ![anchor, center, force, torque, center_torque]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err(());
        }
        Ok(Self {
            anchor,
            center,
            force,
            torque,
            center_torque,
        })
    }
}

pub(super) fn reactions(
    joint: Joint,
    bodies: &[Body],
    rows: &[Constraint],
    dt: f64,
) -> Result<[UniversalReaction; 2], ()> {
    let Joint::Anchored {
        a,
        b,
        local_a,
        local_b,
        rotation: Rotation::Universal { axis_a, axis_b },
    } = joint
    else {
        return Err(());
    };
    let first = &bodies[a];
    let second = &bodies[b];
    let pa = first.frame().transform_point(local_a);
    let pb = second.frame().transform_point(local_b);
    // Point rows use A - B. ChLinkUniversal evaluates the dot-constraint
    // couple with the updated axes, including the sine of their angle.
    let force = Vec3::new(rows[0].lambda, rows[1].lambda, rows[2].lambda) / dt;
    let x = first.direction_to_world(axis_a.normalized());
    let y = second.direction_to_world(axis_b.normalized());
    let couple = x.cross(y) * (rows[3].lambda / dt);
    // ChLink::GetReaction1 shifts the opposite of GetReaction2 from B's
    // anchor to A's. The two anchors can differ by the integration error.
    Ok([
        UniversalReaction::new(pa, first.position, force, couple + (pb - pa).cross(force))?,
        UniversalReaction::new(pb, second.position, -force, -couple)?,
    ])
}

fn unit(axis: Vec3) -> Option<Vec3> {
    (axis.is_finite() && axis.norm() >= f64::MIN_POSITIVE).then(|| axis.normalized())
}

impl Joint {
    /// Join two bodies at a world-space point while maintaining perpendicular
    /// axes. The first axis follows A and the second follows B. The input
    /// directions must be perpendicular in world space and need not be unit.
    pub fn universal(
        a: usize,
        b: usize,
        point: Vec3,
        axis_a: Vec3,
        axis_b: Vec3,
        bodies: &[Body],
    ) -> Option<Self> {
        let (first, second) = pair(a, b, bodies)?;
        let (x, y) = (unit(axis_a)?, unit(axis_b)?);
        if x.dot(y).abs() > 1e-10 {
            return None;
        }
        let rotation = Rotation::Universal {
            axis_a: first.frame().rotation.conjugate().rotate(x),
            axis_b: second.frame().rotation.conjugate().rotate(y),
        };
        Self::anchored(a, b, point, bodies, rotation)
    }
}

pub(super) fn append(
    axes: [Vec3; 2],
    [a, b]: [usize; 2],
    [qa, qb]: [Quat; 2],
    dt: f64,
    constraints: &mut Vec<Constraint>,
) -> Result<(), ()> {
    let x = qa.rotate(unit(axes[0]).ok_or(())?);
    let y = qb.rotate(unit(axes[1]).ok_or(())?);
    // C = x · y, C' = (omega_a - omega_b) · (x × y). Solver angular
    // velocities are body-local, so each lever is rotated back separately.
    let normal = x.cross(y);
    if normal.norm() < 1e-12 {
        return Err(());
    }
    let mut jac = components(6 * a + 3, qa.conjugate().rotate(normal)).to_vec();
    jac.extend(components(6 * b + 3, qb.conjugate().rotate(-normal)));
    constraints.push(Constraint::bilateral(jac, x.dot(y) / dt));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{joints::Solver, physics::System};

    fn fixture() -> System {
        let mut s = System::default();
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        base.orientation = Quat::from_axis_angle(Vec3::Y, 0.7);
        s.add_body(base);
        let mut shaft = Body::new(1., Vec3::ZERO).unwrap();
        shaft.orientation = Quat::from_axis_angle(Vec3::X, -0.4);
        s.add_body(shaft);
        let joint =
            Joint::universal(0, 1, Vec3::ZERO, Vec3::X * 2., Vec3::Y * 3., s.bodies()).unwrap();
        s.joints.push(joint);
        s
    }

    #[test]
    fn suppresses_only_the_third_rotation_and_preserves_the_common_point() {
        for solver in [Solver::Psor, Solver::BarzilaiBorwein] {
            let mut s = fixture();
            s.joint_solver = solver;
            let shaft = s.body_mut(1).unwrap();
            let local_axis = shaft.orientation.conjugate().rotate(Vec3::Y);
            shaft.velocity = Vec3::X;
            shaft.angular_velocity = Vec3::new(1., -2., 3.);
            s.step(0.001).unwrap();
            let shaft = s.body(1).unwrap();
            assert!((shaft.angular_velocity - Vec3::new(1., -2., 0.)).norm() < 1e-9);
            for _ in 0..500 {
                s.step(0.001).unwrap();
            }
            let shaft = s.body(1).unwrap();
            assert!(shaft.position.norm() < 1e-10);
            assert!(shaft.orientation.rotate(local_axis).dot(Vec3::X).abs() < 2e-6);
        }
    }

    #[test]
    fn offset_anchor_swings_about_allowed_axis() {
        let mut s = System::new(-Vec3::Z * 9.);
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        s.add_body(base);
        s.add_body(Body::new(2., Vec3::Y).unwrap());
        let joint = Joint::universal(0, 1, Vec3::ZERO, Vec3::X, Vec3::Y, s.bodies()).unwrap();
        s.joints.push(joint);
        for _ in 0..250 {
            s.step(0.001).unwrap();
        }
        let body = s.body(1).unwrap();
        assert!(body.position.z < -0.1);
        assert!(body.frame().transform_point(-Vec3::Y).norm() < 2e-6);
        assert!(body.orientation.rotate(Vec3::Y).x.abs() < 1e-10);
    }

    #[test]
    fn angular_impulse_is_shared_between_two_free_bodies() {
        let mut s = fixture();
        s.body_mut(0).unwrap().fixed = false;
        s.body_mut(1).unwrap().angular_velocity = Vec3::Z * 4.;
        s.step(0.01).unwrap();
        for body in s.bodies() {
            assert!((body.angular_velocity - Vec3::Z * 2.).norm() < 1e-10);
        }
    }

    #[test]
    fn invalid_axis_pairs_and_singular_poses_are_rejected() {
        let mut s = fixture();
        for axis in [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y * f64::NAN] {
            assert!(Joint::universal(0, 1, Vec3::ZERO, Vec3::X, axis, s.bodies()).is_none());
        }
        // Force the two attached axes parallel after valid construction.
        let shaft = s.body_mut(1).unwrap();
        shaft.orientation =
            Quat::from_axis_angle(Vec3::Z, -std::f64::consts::FRAC_PI_2) * shaft.orientation;
        assert!(s.step(0.01).is_err());
        assert_eq!(s.time(), 0.);
    }
}
