//! Shaft/body velocity constraints from ChShaftBodyConstraint.cpp.
//! Single-shaft rows are reversed so positive impulse acts on the shaft.
//! Gearboxes retain the original Chrono multiplier sign.

use super::Coupling;
use crate::{math::Vec3, physics::Body, shaft::Shaft, solver::Constraint};

pub(super) fn components(base: usize, v: Vec3) -> [(usize, f64); 3] {
    [(base, v.x), (base + 1, v.y), (base + 2, v.z)]
}

pub(super) fn unit(axis: Vec3) -> Option<Vec3> {
    (axis.is_finite() && axis.norm() >= f64::MIN_POSITIVE).then(|| axis.normalized())
}

impl Coupling {
    /// Convert a gearbox constraint multiplier to shaft and local housing torques.
    pub fn gearbox_torques(self, multiplier: f64) -> Option<(f64, f64, Vec3)> {
        let Self::Gearbox {
            a,
            b,
            ratio,
            axis,
            output_axis,
            ..
        } = self
        else {
            return None;
        };
        if a == b || !ratio.is_finite() || ratio == 0. || !multiplier.is_finite() {
            return None;
        }
        let input = unit(axis)?;
        // Match the distinct Jacobians in ChShaftsGearbox.cpp and
        // ChShaftsGearboxAngled.cpp, including their housing signs.
        let arm = match output_axis {
            None => input * (1. - ratio),
            Some(output) => input * ratio - unit(output)?,
        };
        let torque = ratio * multiplier;
        let housing = arm * multiplier;
        (torque.is_finite() && housing.is_finite()).then_some((torque, -multiplier, housing))
    }

    pub(super) fn row(
        self,
        bodies: &[Body],
        shafts: &[Shaft],
        offset: usize,
    ) -> Option<(Constraint, f64)> {
        self.row_scaled(bodies, shafts, offset, true)
    }

    pub(super) fn row_scaled(
        self,
        bodies: &[Body],
        shafts: &[Shaft],
        offset: usize,
        normalize: bool,
    ) -> Option<(Constraint, f64)> {
        if offset != bodies.len().checked_mul(6)? {
            return None;
        }
        let (shaft, body, axis, point) = match self {
            Self::Gearbox { a, b, body, .. } => {
                let rigid = bodies.get(body)?;
                let (input, output, housing) = self.gearbox_torques(1.)?;
                let mut terms = Vec::with_capacity(5);
                for (shaft, value) in [(a, input), (b, output)] {
                    if !shafts.get(shaft)?.fixed {
                        terms.push((offset.checked_add(shaft)?, value));
                    }
                }
                if !rigid.fixed {
                    terms.extend(components(6 * body + 3, housing));
                }
                // As for planetary links, scale only the mobile DOFs, then
                // recover the original multiplier after the solve.
                let scale = terms.iter().map(|(_, v)| v.abs()).fold(0., f64::max);
                if scale == 0. {
                    return None;
                }
                // Chrono projected sweeps measure raw constraint violations
                // and changes in multipliers. Scaling changes the stopping test.
                if !normalize {
                    return Some((Constraint::bilateral(terms, 0.), 1.));
                }
                for (_, v) in &mut terms {
                    *v /= scale;
                }
                return Some((Constraint::bilateral(terms, 0.), scale));
            }
            Self::Driveline(inner) => {
                return inner
                    .resolve(bodies)?
                    .row_scaled(bodies, shafts, offset, normalize);
            }
            Self::Rotation { shaft, body, axis } => (shaft, body, axis, None),
            Self::Translation {
                shaft,
                body,
                axis,
                point,
            } => (shaft, body, axis, Some(point)),
        };
        let rigid = bodies.get(body)?;
        let rotor = shafts.get(shaft)?;
        if (rigid.fixed && rotor.fixed)
            || !rigid.orientation.is_finite()
            || rigid.orientation.norm() < f64::MIN_POSITIVE
        {
            return None;
        }
        let n = unit(axis)?;
        let base = 6 * body;
        let mut jacobian = Vec::with_capacity(7);
        jacobian.push((offset.checked_add(shaft)?, 1.));
        // Translation uses world components, angular velocity uses the
        // body's principal frame. Keep both operands of the moment local.
        let angular = if let Some(p) = point {
            let world = rigid.direction_to_world(n);
            if !world.is_finite() || !p.is_finite() {
                return None;
            }
            jacobian.extend(components(base, -world));
            -p.cross(n)
        } else {
            -n
        };
        if !angular.is_finite() {
            return None;
        }
        jacobian.extend(components(base + 3, angular));
        Some((Constraint::bilateral(jacobian, 0.), 1.))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, solver::Psor};
    use std::f64::consts::FRAC_PI_2;

    const SHAFT: Shaft = Shaft {
        inertia: 1.,
        speed: 0.,
        angle: 0.,
        torque: 0.,
        fixed: false,
    };

    fn rotated() -> Body {
        let mut body = Body::new(1., Vec3::new(4., 3., 2.)).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
        body
    }

    #[test]
    fn large_ratio_keeps_the_solver_row_finite_and_preserves_the_multiplier() {
        let link = Coupling::Gearbox {
            a: 0,
            b: 1,
            body: 0,
            ratio: 1e180,
            axis: Vec3::Y,
            output_axis: None,
        };
        let mut case = rotated();
        case.fixed = true;
        let (row, scale) = link.row(&[case], &[SHAFT; 2], 6).unwrap();
        let mut rows = [row];
        let mut velocity = [0.; 8];
        velocity[6] = 1.;
        let result = Psor::default()
            .solve(&[1.; 8], &velocity, &mut rows)
            .unwrap();
        assert!(result.converged);
        let (a, b, housing) = link.gearbox_torques(rows[0].lambda / scale).unwrap();
        assert!((a + 1.).abs() < 1e-12);
        assert!((b * 1e180 - 1.).abs() < 1e-12);
        assert!((housing - Vec3::Y).norm() < 1e-12);
    }

    #[test]
    fn local_rotation_uses_correct_body_and_shaft_offsets() {
        let coupling = Coupling::Rotation {
            shaft: 1,
            body: 1,
            axis: 3. * Vec3::X,
        };
        let mut rows = [coupling
            .row(&[rotated(), rotated()], &[SHAFT; 2], 12)
            .unwrap()
            .0];
        let mut velocity = [0.; 14];
        velocity[9] = 4.;
        let result = Psor::default()
            .solve(&[1.; 14], &velocity, &mut rows)
            .unwrap();
        velocity[9] = 2.;
        velocity[13] = 2.;
        assert_eq!(result.velocity, velocity);
        assert_eq!(rows[0].lambda, 2.);
    }

    #[test]
    fn offset_translation_projects_world_speed_and_applies_local_moment() {
        let coupling = Coupling::Translation {
            shaft: 0,
            body: 0,
            axis: 2. * Vec3::X,
            point: 2. * Vec3::Y,
        };
        let mut rows = [coupling.row(&[rotated()], &[SHAFT], 6).unwrap().0];
        // Local X points along world Y and the local lever reaches 2Y.
        // With unit inverse masses the effective inverse mass is 1+4+1.
        let velocity = [0., 6., 0., 0., 0., 0., 0.];
        let result = Psor::default()
            .solve(&[1.; 7], &velocity, &mut rows)
            .unwrap();
        assert!((rows[0].lambda - 1.).abs() < 1e-14);
        let expected = [0., 5., 0., 0., 0., 2., 1.];
        for (actual, target) in result.velocity.iter().zip(expected) {
            assert!((actual - target).abs() < 1e-14);
        }
    }

    #[test]
    fn one_fixed_endpoint_is_allowed_but_two_are_singular() {
        let mut body = rotated();
        body.fixed = true;
        let shaft = Shaft {
            fixed: true,
            ..SHAFT
        };
        let rotation = |axis| Coupling::Rotation {
            shaft: 0,
            body: 0,
            axis,
        };
        let link = rotation(Vec3::Y);
        assert!(link.row(&[rotated()], &[shaft], 6).is_some());
        assert!(link.row(std::slice::from_ref(&body), &[SHAFT], 6).is_some());
        assert!(link.row(&[body], &[shaft], 6).is_none());
        assert!(link.row(&[rotated()], &[], 6).is_none());
        assert!(rotation(Vec3::ZERO)
            .row(&[rotated()], &[SHAFT], 6)
            .is_none());
        assert!(rotation(Vec3::Y * f64::NAN)
            .row(&[rotated()], &[SHAFT], 6)
            .is_none());
    }
}
