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

/// The settings of a ChShaftsTorsionSpringDamper ([Link::Torsion]) or ChShaftsTorsionSpring ([Link::TorsionLoad], rest 0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorsionSettings {
    /// `GetShaft1` and `GetShaft2`: the indices of shafts A and B in the train.
    pub shafts: [usize; 2],
    /// `GetTorsionalStiffness`, in N·m/rad.
    pub stiffness: f64,
    /// `GetTorsionalDamping`, in N·m·s/rad.
    pub damping: f64,
    /// `GetRestPhase`, in rad.
    pub rest: f64,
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

    /// ChShaftsTorsionSpringDamper as it steps in a compiled ChSystem with ChTimestepperEulerImplicitLinearized. The load
    /// is stiff without an analytic Jacobian, so `ChLoadBase::Update` takes K and R by differences and leaves the load of
    /// its last evaluation, at the speed of B plus 1e-8 rad/s (ChLoad.cpp:45-51, :419-458); the step omits `-dt R v0`; and
    /// the load reads the stored speed of a fixed shaft. These are the quirks of [super::ElasticGear::compiled_quirks],
    /// and the load `-(θa - θb - rest) k - (ωa - ωb) c` on A is the one of an elastic gear of ratio 1 and radius 1 m,
    /// which this returns: [Link::compliant_gear_state] gives `GetTorque` as the torque on A. Stiffness in N m/rad,
    /// damping in N m s/rad, rest phase in rad. [Self::torsion] steps the documented backward Euler law.
    pub fn torsion_damper_compiled(
        a: usize,
        b: usize,
        stiffness: f64,
        damping: f64,
        rest: f64,
        shafts: &[Shaft],
    ) -> Option<Self> {
        let gear = super::ElasticGear {
            stiffness,
            damping,
            radius_a: 1.,
            ratio: 1.,
            rest,
            compiled_quirks: true,
        };
        if !valid(stiffness, damping, rest) {
            return None;
        }
        Self::elastic_gear(a, b, gear, shafts)
    }

    /// The shafts and coefficients of a torsion link, the compiled spring damper included; None for another link.
    pub fn torsion_settings(self) -> Option<TorsionSettings> {
        let (shafts, stiffness, damping, rest) = match self {
            Self::Torsion {
                a,
                b,
                stiffness,
                damping,
                rest,
            } => ([a, b], stiffness, damping, rest),
            Self::TorsionLoad {
                a,
                b,
                stiffness,
                damping,
            } => ([a, b], stiffness, damping, 0.),
            // The compiled spring damper of [Link::torsion_damper_compiled]: an elastic gear of ratio 1 and radius 1 m.
            Self::CompliantGear {
                a,
                b,
                ratio,
                stiffness,
                damping,
                phase_a,
                phase_b,
                compiled_quirks: true,
            } if ratio == 1. && phase_b == 0. => ([a, b], stiffness, damping, phase_a),
            _ => return None,
        };
        Some(TorsionSettings {
            shafts,
            stiffness,
            damping,
            rest,
        })
    }

    /// Evaluate the instantaneous loads at the supplied shaft state.
    pub fn torsion_state(self, shafts: &[Shaft]) -> Option<TorsionState> {
        let (a, b, stiffness, damping, rest) = match self {
            Self::Torsion {
                a,
                b,
                stiffness,
                damping,
                rest,
            } => (a, b, stiffness, damping, rest),
            Self::TorsionLoad {
                a,
                b,
                stiffness,
                damping,
            } => (a, b, stiffness, damping, 0.),
            _ => return None,
        };
        if a == b || !valid(stiffness, damping, rest) {
            return None;
        }
        let (first, second) = (shafts.get(a)?, shafts.get(b)?);
        // GetRelativePosDt reads stored values, including a tracked shaft
        // that retained velocity when fixed. Only active shafts take loads.
        let speed = |s: &Shaft| {
            if s.fixed && matches!(self, Self::Torsion { .. }) {
                0.
            } else {
                s.speed
            }
        };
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

/// Two-port ChShaftsTorque state for an explicit torsion load or a torque motor.
/// Angles, speeds and accelerations use A minus B, in radians and seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorqueState {
    pub shafts: [usize; 2],
    pub angle: f64,
    pub speed: f64,
    /// Present when both shafts have acceleration tracking enabled.
    pub acceleration: Option<f64>,
    /// Signed instantaneous torques on A and B. Train::reactions holds the
    /// beginning-of-step torque on A used to update angular momentum.
    pub reactions: [f64; 2],
    /// Torsional stiffness and damping, or None for an applied torque.
    pub spring: Option<[f64; 2]>,
}

impl TorqueState {
    pub const BILATERAL_CONSTRAINTS: usize = 0;
}

impl Link {
    /// ChShaftsTorsionSpring samples torque from the incoming shaft state.
    /// The unloaded angle is zero. Use torsion for an implicit spring.
    pub fn torsion_load(
        a: usize,
        b: usize,
        stiffness: f64,
        damping: f64,
        shafts: &[Shaft],
    ) -> Option<Self> {
        let link = Self::TorsionLoad {
            a,
            b,
            stiffness,
            damping,
        };
        link.torsion_state(shafts)?;
        Some(link)
    }

    /// Set N·m/rad and N·m·s/rad together without changing integration mode.
    pub fn set_torsion_coefficients(&mut self, k: f64, c: f64) -> bool {
        if !valid(k, c, 0.) {
            return false;
        }
        match self {
            Self::TorsionLoad {
                stiffness, damping, ..
            }
            | Self::Torsion {
                stiffness, damping, ..
            } => {
                *stiffness = k;
                *damping = c;
                true
            }
            _ => false,
        }
    }
}

impl super::checkpoint::Train {
    /// Evaluate the current torque law, including any user-set motor limit.
    pub fn torque_state(&self, id: usize) -> Option<TorqueState> {
        let link = *self.links.get(id)?;
        let (a, b, torque, spring) = match link {
            Link::TorsionLoad {
                a,
                b,
                stiffness,
                damping,
            } => (
                a,
                b,
                link.torsion_state(&self.shafts)?.torque,
                Some([stiffness, damping]),
            ),
            Link::Motor {
                a,
                b,
                mode: super::MotorMode::Torque,
                target,
                limit,
            } if a != b && super::motor::valid(target, limit) => {
                (a, b, limit.map_or(target, |v| target.clamp(-v, v)), None)
            }
            _ => return None,
        };
        let first = self.shafts.get(a)?;
        let second = self.shafts.get(b)?;
        let angle = first.angle - second.angle;
        let speed = first.speed - second.speed;
        let acceleration = self
            .motion
            .get(&a)
            .zip(self.motion.get(&b))
            .map(|(x, y)| x.acceleration - y.acceleration);
        if !angle.is_finite() || !speed.is_finite() || acceleration.is_some_and(|v| !v.is_finite())
        {
            return None;
        }
        Some(TorqueState {
            shafts: [a, b],
            angle,
            speed,
            acceleration,
            reactions: [torque, -torque],
            spring,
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
