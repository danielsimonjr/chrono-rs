//! Shaft/body velocity constraints from ChShaftBodyConstraint.cpp.
//! Reverse the entire Chrono row so positive impulse acts on the shaft.

use super::Coupling;
use crate::{math::Vec3, physics::Body, shaft::Shaft, solver::Constraint};

fn components(base: usize, v: Vec3) -> [(usize, f64); 3] {
    [(base, v.x), (base + 1, v.y), (base + 2, v.z)]
}

impl Coupling {
    pub(super) fn row(
        self,
        bodies: &[Body],
        shafts: &[Shaft],
        offset: usize,
    ) -> Option<Constraint> {
        let (shaft, body, axis, point) = match self {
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
            || offset != bodies.len().checked_mul(6)?
            || !axis.is_finite()
            || axis.norm() < f64::MIN_POSITIVE
            || !rigid.orientation.is_finite()
            || rigid.orientation.norm() < f64::MIN_POSITIVE
        {
            return None;
        }
        let n = axis.normalized();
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
        Some(Constraint::bilateral(jacobian, 0.))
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
    fn local_rotation_uses_correct_body_and_shaft_offsets() {
        let coupling = Coupling::Rotation {
            shaft: 1,
            body: 1,
            axis: 3. * Vec3::X,
        };
        let mut rows = [coupling
            .row(&[rotated(), rotated()], &[SHAFT; 2], 12)
            .unwrap()];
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
        let mut rows = [coupling.row(&[rotated()], &[SHAFT], 6).unwrap()];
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
