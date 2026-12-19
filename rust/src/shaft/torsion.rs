//! Linear torsion spring and viscous damping following ChShaftsTorsionSpring.
use super::{Link, Shaft};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorsionState {
    /// Unwrapped angle of A relative to B minus the rest angle, in radians.
    pub twist: f64,
    /// Relative angular speed in rad/s.
    pub rate: f64,
    /// Torque applied to A in N·m. Shaft B receives the opposite torque.
    pub torque: f64,
    /// Recoverable spring energy in joules.
    pub energy: f64,
    /// Nonnegative power dissipated by the damper in watts.
    pub loss_power: f64,
}

pub(super) fn valid(stiffness: f64, damping: f64, rest: f64) -> bool {
    stiffness.is_finite()
        && stiffness >= 0.
        && damping.is_finite()
        && damping >= 0.
        && rest.is_finite()
}

impl Link {
    /// Connect shafts with stiffness in N·m/rad, damping in N·m·s/rad
    /// and an unloaded relative angle in radians. Either coefficient may be zero.
    pub fn torsion(
        a: usize,
        b: usize,
        stiffness: f64,
        damping: f64,
        rest: f64,
        shafts: &[Shaft],
    ) -> Option<Self> {
        let link = Self::Torsion {
            a,
            b,
            stiffness,
            damping,
            rest,
        };
        link.torsion_state(shafts)?;
        Some(link)
    }

    /// Evaluate the instantaneous loads at the supplied shaft state.
    pub fn torsion_state(self, shafts: &[Shaft]) -> Option<TorsionState> {
        let Self::Torsion {
            a,
            b,
            stiffness,
            damping,
            rest,
        } = self
        else {
            return None;
        };
        if a == b || !valid(stiffness, damping, rest) {
            return None;
        }
        let (first, second) = (shafts.get(a)?, shafts.get(b)?);
        let speed = |s: &Shaft| if s.fixed { 0. } else { s.speed };
        let twist = first.angle - second.angle - rest;
        let rate = speed(first) - speed(second);
        let spring = stiffness * twist;
        let damper = damping * rate;
        let torque = -(spring + damper);
        let energy = 0.5 * spring * twist;
        let loss_power = damper * rate;
        [twist, rate, torque, energy, loss_power]
            .iter()
            .all(|v| v.is_finite())
            .then_some(TorsionState {
                twist,
                rate,
                torque,
                energy,
                loss_power,
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pair() -> [Shaft; 2] {
        [(12., -1.), (3., 2.)].map(|(angle, speed)| Shaft {
            inertia: 1.,
            angle,
            speed,
            torque: 0.,
            fixed: false,
        })
    }

    #[test]
    fn preload_and_damping_obey_power_balance_across_turns() {
        let shafts = pair();
        let link = Link::torsion(0, 1, 4., 2., 1., &shafts).unwrap();
        let state = link.torsion_state(&shafts).unwrap();
        assert_eq!(
            state,
            TorsionState {
                twist: 8.,
                rate: -3.,
                torque: -26.,
                energy: 128.,
                loss_power: 18.
            }
        );
        let energy_rate = 4. * state.twist * state.rate;
        assert_eq!(
            state.torque * state.rate + energy_rate + state.loss_power,
            0.
        );
    }

    #[test]
    fn fixed_speeds_are_zero_and_coefficients_can_vanish() {
        let mut shafts = pair();
        shafts[1].fixed = true;
        for (k, c, torque) in [(0., 0., 0.), (0., 3., 3.), (2., 0., -18.)] {
            let link = Link::torsion(0, 1, k, c, 0., &shafts).unwrap();
            let state = link.torsion_state(&shafts).unwrap();
            assert_eq!(state.rate, -1.);
            assert_eq!(state.torque, torque);
        }
        shafts[0].fixed = true;
        let link = Link::torsion(0, 1, 1., 7., 8., &shafts).unwrap();
        let state = link.torsion_state(&shafts).unwrap();
        assert_eq!(state.torque, -1.);
        assert_eq!(state.loss_power, 0.);
    }

    #[test]
    fn invalid_links_and_nonfinite_states_are_rejected() {
        let mut shafts = pair();
        assert!(Link::torsion(0, 0, 1., 0., 0., &shafts).is_none());
        assert!(Link::torsion(0, 2, 1., 0., 0., &shafts).is_none());
        for (k, c, rest) in [
            (-1., 0., 0.),
            (0., -1., 0.),
            (1., 1., f64::NAN),
            (f64::INFINITY, 0., 0.),
        ] {
            assert!(Link::torsion(0, 1, k, c, rest, &shafts).is_none());
        }
        let link = Link::torsion(0, 1, 1., 1., 0., &shafts).unwrap();
        shafts[0].angle = 1e200;
        assert!(link.torsion_state(&shafts).is_none());
        shafts[0].angle = 0.;
        shafts[1].speed = f64::NAN;
        assert!(link.torsion_state(&shafts).is_none());
    }
}
