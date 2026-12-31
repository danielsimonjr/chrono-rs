//! Rotational spring-damper actuators following
//! `src/chrono/physics/ChLinkRSDA.cpp`. A link applies a pair of torques.
//! Use a separate revolute joint when the rotation axis must be constrained.

use crate::{
    math::{Quat, Vec3},
    physics::Body,
};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum AngleConvention {
    Coaxial,
    Suspension,
}

/// Torsion index, free angle in radians and tabulated torque law.
pub(crate) type TorsionCurve = (usize, f64, crate::force_functors::ForceFunctor);

/// Rotational spring with a reference frame on each body.
#[derive(Clone, Copy, Debug)]
pub struct Link {
    a: usize,
    b: usize,
    convention: AngleConvention,
    axis_a: Vec3,
    reference_a: Vec3,
    reference_b: Vec3,
    // A co-simulation installation retains the two local RSDA markers
    // before any basis or quaternion normalization.
    pub(crate) measured: Option<[Quat; 2]>,
    stiffness: f64,
    damping: f64,
    preload: f64,
    last_angle: f64,
    turns: i64,
}

fn orientation(body: &Body) -> Option<Quat> {
    let q = body.orientation;
    (q.is_finite() && q.norm() >= f64::MIN_POSITIVE).then(|| q.normalized())
}

impl Link {
    /// Leave a link without torque, as [crate::physics::System::remove_torsion] needs.
    pub(crate) fn clear(&mut self) {
        (self.stiffness, self.damping, self.preload) = (0., 0., 0.);
    }

    /// Change the stiffness (N m/rad), damping (N m s/rad) and preload (N m) and keep the rest angle and the turns.
    /// False, with the link unchanged, for a value that is not finite or a negative coefficient.
    pub(crate) fn set_law(&mut self, stiffness: f64, damping: f64, preload: f64) -> bool {
        let ok = [stiffness, damping]
            .iter()
            .all(|c| c.is_finite() && *c >= 0.)
            && preload.is_finite();
        if ok {
            (self.stiffness, self.damping, self.preload) = (stiffness, damping, preload);
        }
        ok
    }

    /// The bodies A and B of the torsion link (ChLink::GetBody1 and GetBody2), as given to the constructor.
    pub fn bodies(&self) -> [usize; 2] {
        [self.a, self.b]
    }

    /// Set zero deflection at the supplied pose. The world axis follows body A
    /// thereafter. Stiffness is in N m/rad and damping is in N m s/rad.
    pub fn torsion(
        a: usize,
        b: usize,
        axis_world: Vec3,
        stiffness: f64,
        damping: f64,
        bodies: &[Body],
    ) -> Option<Self> {
        Self::with_convention(
            a,
            b,
            axis_world,
            stiffness,
            damping,
            bodies,
            (AngleConvention::Coaxial, Quat::IDENTITY),
        )
    }

    pub(crate) fn with_convention(
        a: usize,
        b: usize,
        axis: Vec3,
        stiffness: f64,
        damping: f64,
        bodies: &[Body],
        (convention, rotation): (AngleConvention, Quat),
    ) -> Option<Self> {
        if a == b
            || !axis.is_finite()
            || axis.norm() < f64::MIN_POSITIVE
            || ![stiffness, damping]
                .into_iter()
                .all(|x| x.is_finite() && x >= 0.)
        {
            return None;
        }
        if [a, b]
            .iter()
            .any(|&i| bodies.get(i).is_some_and(Body::is_removed))
        {
            return None;
        }
        let qa = orientation(bodies.get(a)?)?.conjugate();
        let qb = orientation(bodies.get(b)?)?.conjugate();
        let axis = axis.normalized();
        let reference = match convention {
            AngleConvention::Coaxial => {
                let basis = if axis.x.abs() < 0.8 { Vec3::X } else { Vec3::Y };
                axis.cross(basis).normalized()
            }
            AngleConvention::Suspension => {
                // ChGenericWheeledSuspension uses SetFromAxisX(axis) * Ry(pi/2).
                // Its local X is the negative of the original frame's Z.
                let x = Vec3::Y.cross(axis);
                if x.norm() < f64::MIN_POSITIVE {
                    (Vec3::Y + Vec3::X).cross(axis).normalized()
                } else {
                    x.normalized()
                }
            }
        };
        // ChParserMbsYAML constructs the transverse basis before applying
        // the instance rotation. Rebuilding it from the world axis would
        // measure a different angle when the two frames tilt.
        let (axis, reference) = if rotation == Quat::IDENTITY {
            (axis, reference)
        } else {
            (rotation.rotate(axis), rotation.rotate(reference))
        };
        Some(Self {
            a,
            b,
            convention,
            axis_a: qa.rotate(axis),
            reference_a: qa.rotate(reference),
            reference_b: qb.rotate(reference),
            measured: None,
            stiffness,
            damping,
            preload: 0.,
            last_angle: 0.,
            turns: 0,
        })
    }

    /// Constant applied torque in N m. Positive is along the axis on body B.
    pub fn with_preload(mut self, torque: f64) -> Option<Self> {
        self.preload = torque;
        torque.is_finite().then_some(self)
    }

    // Equivalent to ChLinkRSDA::CalcAngle on a common rotation axis.
    // Project the second reference into the transverse frame of the first.
    fn sample(&self, bodies: &[Body]) -> Option<(Vec3, f64, i64)> {
        let qa = orientation(bodies.get(self.a)?)?;
        let qb = orientation(bodies.get(self.b)?)?;
        let axis = qa.rotate(self.axis_a);
        let x = qa.rotate(self.reference_a);
        let y = axis.cross(x);
        let reference = qb.rotate(self.reference_b);
        let (axis, x, y, reference) = if let Some([one, two]) = self.measured {
            let m = crate::mbd_matrix::Matrix33::from_raw_quaternion;
            let [x, y, z] = m(crate::joints::lock::cross_q(
                bodies[self.a].orientation,
                one,
            ))?
            .columns();
            (
                z,
                x,
                y,
                m(crate::joints::lock::cross_q(
                    bodies[self.b].orientation,
                    two,
                ))?
                .columns()[0],
            )
        } else {
            (axis, x, y, reference)
        };
        let (s, c) = (reference.dot(y), reference.dot(x));
        let angle = match self.convention {
            AngleConvention::Coaxial => {
                if crate::math::hypot(s, c) < 1e-12 {
                    return None;
                }
                s.atan2(c)
            }
            AngleConvention::Suspension => {
                // ChLinkRSDA::CalcAngle uses the sine directly. When a ball joint
                // permits tilt, normalizing the projection would change the torque.
                rsda::angle(s, c)
            }
        };
        let delta = angle - self.last_angle;
        let turns = if delta > PI {
            self.turns.checked_sub(1)?
        } else if delta < -PI {
            self.turns.checked_add(1)?
        } else {
            self.turns
        };
        Some((axis, angle, turns))
    }

    /// Commit the winding count after a successful step. Each relative
    /// increment must be smaller than π radians to resolve the turn direction.
    /// Invalid or singular poses leave the previous winding count intact.
    pub fn track(&mut self, bodies: &[Body]) {
        if let Some((_, angle, turns)) = self.sample(bodies) {
            self.last_angle = angle;
            self.turns = turns;
        }
    }

    /// Current deflection in radians, including completed turns.
    pub fn angle(&self, bodies: &[Body]) -> Option<f64> {
        let (_, angle, turns) = self.sample(bodies)?;
        Some(angle + TAU * turns as f64)
    }

    /// World-space (body index, force, torque) for A and B. Sampling is
    /// side-effect free so a rejected step cannot advance the turn counter.
    /// Torque on the second body along the axis (N·m), angle (rad) and rate (rad/s): ChLinkRSDA::GetTorque, GetAngle
    /// and GetVelocity.
    pub fn state(&self, bodies: &[Body]) -> Option<[f64; 3]> {
        let (axis, angle, turns) = self.sample(bodies)?;
        let angle = angle + TAU * turns as f64;
        let rate = axis.dot(bodies[self.b].angular_velocity - bodies[self.a].angular_velocity);
        let torque = self.preload - self.stiffness * angle - self.damping * rate;
        torque.is_finite().then_some([torque, angle, rate])
    }

    pub fn loads(&self, bodies: &[Body]) -> Option<[(usize, Vec3, Vec3); 2]> {
        let (axis, angle, turns) = self.sample(bodies)?;
        let deflection = angle + TAU * turns as f64;
        let rate = axis.dot(bodies[self.b].angular_velocity - bodies[self.a].angular_velocity);
        let torque = axis * (self.preload - self.stiffness * deflection - self.damping * rate);
        torque
            .is_finite()
            .then_some([(self.a, Vec3::ZERO, -torque), (self.b, Vec3::ZERO, torque)])
    }
}

mod checkpoint;
mod difference;
mod force;
mod limit;
pub(crate) mod rsda;
pub(crate) mod tsda;
mod winding;
pub use force::LinkForce;
pub use limit::LinkLimit;
pub use rsda::{LinkRsda, RsdaSample, RsdaTorque};
pub use tsda::{LinearOde, LinkTsda, TsdaForce, TsdaOde, TsdaResponse, TsdaSample};

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> [Body; 2] {
        [
            Body::new(1., Vec3::ZERO).unwrap(),
            Body::new(1., Vec3::X).unwrap(),
        ]
    }

    #[test]
    fn current_pose_is_rest_and_world_axis_follows_first_body() {
        let mut bodies = pair();
        bodies[0].orientation = Quat::from_axis_angle(Vec3::X, 0.4);
        bodies[1].orientation = Quat::from_axis_angle(Vec3::Y, -0.5);
        let link = Link::torsion(0, 1, 2. * Vec3::Z, 10., 2., &bodies).unwrap();
        assert!(link.loads(&bodies).unwrap()[1].2.norm() < 1e-12);
        let rotate = Quat::from_axis_angle(Vec3::Y, PI / 2.);
        bodies[0].orientation = rotate * bodies[0].orientation;
        bodies[1].orientation =
            rotate * Quat::from_axis_angle(Vec3::Z, 0.25) * bodies[1].orientation;
        bodies[0].angular_velocity = Vec3::X;
        bodies[1].angular_velocity = 3. * Vec3::X + Vec3::Y;
        let [(a, fa, ta), (b, fb, tb)] = link.with_preload(1.).unwrap().loads(&bodies).unwrap();
        assert_eq!((a, b), (0, 1));
        assert_eq!((fa, fb), (Vec3::ZERO, Vec3::ZERO));
        assert_eq!(ta, -tb);
        assert!((tb + 5.5 * Vec3::X).norm() < 1e-12);
    }

    #[test]
    fn winding_survives_reversal_and_repeated_trial_loads() {
        let mut bodies = pair();
        let mut link = Link::torsion(0, 1, Vec3::Z, 2., 0., &bodies).unwrap();
        for i in (0..=20).chain((-20..20).rev()) {
            let angle = i as f64 * 0.8;
            bodies[1].orientation = Quat::from_axis_angle(Vec3::Z, angle);
            let load = link.loads(&bodies).unwrap()[1].2;
            assert!((load.z + 2. * angle).abs() < 1e-12);
            assert_eq!(load, link.loads(&bodies).unwrap()[1].2);
            link.track(&bodies);
            assert!((link.angle(&bodies).unwrap() - angle).abs() < 1e-12);
        }
    }

    #[test]
    fn invalid_inputs_rejected() {
        let bodies = pair();
        assert!(Link::torsion(0, 0, Vec3::X, 1., 1., &bodies).is_none());
        assert!(Link::torsion(0, 2, Vec3::X, 1., 1., &bodies).is_none());
        assert!(Link::torsion(0, 1, Vec3::ZERO, 1., 1., &bodies).is_none());
        assert!(Link::torsion(0, 1, Vec3::X, 1., -1., &bodies).is_none());
        let link = Link::torsion(0, 1, Vec3::X, 1., 1., &bodies).unwrap();
        assert!(link.with_preload(f64::NAN).is_none());
        assert!(link.loads(&[]).is_none());
    }
}
