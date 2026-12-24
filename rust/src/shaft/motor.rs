//! Shaft motor commands following ChShaftsMotorSpeed, ChShaftsMotorPosition
//! and ChShaftsMotorLoad.
use super::{Link, Shaft};
use crate::solver::Constraint;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotorMode {
    /// Angular speed of A relative to B in rad/s.
    Speed,
    /// Unwrapped angle of A relative to B in radians.
    Position,
    /// Torque applied to A and opposed on B in N·m.
    Torque,
}

pub(super) fn valid(target: f64, limit: Option<f64>) -> bool {
    target.is_finite() && limit.is_none_or(|t| t.is_finite() && t >= 0.)
}

impl Link {
    /// Connect two shafts with an optional symmetric torque limit in N·m.
    pub fn motor(
        a: usize,
        b: usize,
        mode: MotorMode,
        target: f64,
        limit: Option<f64>,
        shafts: &[Shaft],
    ) -> Option<Self> {
        if a == b || a >= shafts.len() || b >= shafts.len() || !valid(target, limit) {
            return None;
        }
        Some(Self::Motor {
            a,
            b,
            mode,
            target,
            limit,
        })
    }

    /// Change only the target. Other links and nonfinite commands are
    /// rejected without changing the existing command.
    pub fn set_motor_target(&mut self, value: f64) -> bool {
        let Self::Motor { target, limit, .. } = self else {
            return false;
        };
        if !valid(value, *limit) {
            return false;
        }
        *target = value;
        true
    }
}

/// The solver bounds angular impulse. Convert the torque limit using the
/// current time step and keep the requested speed as a signed velocity bias.
pub(super) fn row(
    a: usize,
    b: usize,
    speed: f64,
    limit: Option<f64>,
    dt: f64,
) -> Option<Constraint> {
    if a == b || !valid(speed, limit) || !dt.is_finite() || dt <= 0. {
        return None;
    }
    let jacobian = vec![(a, 1.), (b, -1.)];
    match limit {
        Some(torque) => {
            let bound = torque * dt;
            bound
                .is_finite()
                .then(|| Constraint::bounded(jacobian, -speed, -bound, bound))
        }
        None => Some(Constraint::bilateral(jacobian, -speed)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::solver::Psor;

    const SHAFT: Shaft = Shaft {
        inertia: 1.,
        angle: 0.,
        speed: 0.,
        torque: 0.,
        fixed: false,
    };

    #[test]
    fn motor_commands_are_signed_and_rejection_preserves_target() {
        let shafts = [SHAFT; 2];
        for mode in [MotorMode::Speed, MotorMode::Position, MotorMode::Torque] {
            let mut motor = Link::motor(1, 0, mode, 2., Some(1.), &shafts).unwrap();
            assert!(motor.set_motor_target(-3.));
            assert!(!motor.set_motor_target(f64::NAN));
            let Link::Motor {
                mode: actual,
                target,
                limit,
                ..
            } = motor
            else {
                unreachable!()
            };
            assert_eq!((actual, target, limit), (mode, -3., Some(1.)));
        }
        let mut gear = Link::Gear {
            a: 0,
            b: 1,
            ratio: 2.,
        };
        assert!(!gear.set_motor_target(3.));
    }

    #[test]
    fn relative_speed_uses_equal_opposite_impulses_and_symmetric_bounds() {
        // Inertias 2 and 4 give inverse effective inertia 3/4. The
        // unconstrained impulse required to reach 3 rad/s is 4 N·m·s.
        for sign in [-1., 1.] {
            for (limit, expected) in [(None, 4.), (Some(8.), 2.), (Some(0.), 0.)] {
                let mut rows = [row(0, 1, sign * 3., limit, 0.25).unwrap()];
                let solution = Psor::default()
                    .solve(&[0.5, 0.25], &[1., 1.], &mut rows)
                    .unwrap();
                let impulse = expected * sign;
                assert_eq!(rows[0].lambda, impulse);
                assert_eq!(solution.velocity, [1. + impulse / 2., 1. - impulse / 4.]);
            }
        }
    }

    #[test]
    fn invalid_indices_limits_and_overflow_fail() {
        let make =
            |a, b, target, limit| Link::motor(a, b, MotorMode::Speed, target, limit, &[SHAFT; 2]);
        assert!(make(1, 1, 1., None).is_none());
        assert!(make(0, 2, 1., None).is_none());
        assert!(make(0, 1, f64::INFINITY, None).is_none());
        for limit in [-1., f64::INFINITY, f64::NAN] {
            assert!(make(0, 1, 1., Some(limit)).is_none());
        }
        assert!(row(0, 1, 1., Some(f64::MAX), 2.).is_none());
        assert!(row(0, 1, 1., None, 0.).is_none());
    }
}
