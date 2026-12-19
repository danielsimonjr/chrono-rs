//! Position and velocity updates in ChDemSMC.cuh. Use physical units
//! throughout, so increments do not require the CUDA grid's integer rounding.
use super::{Dem, Error, Particle};
use crate::math::Vec3;

/// Explicit integration scheme for [Dem]. Discriminants are the portable
/// archive and Wasm codes, independent of the C++ enum ordering.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Integrator {
    /// Advance positions with the updated velocities (semi-implicit Euler).
    #[default]
    CenteredDifference = 0,
    /// Advance positions with the velocities at the start of the step.
    ForwardEuler = 1,
    /// Include half of the current acceleration times the squared step.
    ExtendedTaylor = 2,
    /// Two-step formula using current and previous accelerations. Use a
    /// constant time step. The previous accelerations start at zero.
    Chung = 3,
}

impl TryFrom<u8> for Integrator {
    type Error = ();

    fn try_from(code: u8) -> Result<Self, ()> {
        match code {
            0 => Ok(Self::CenteredDifference),
            1 => Ok(Self::ForwardEuler),
            2 => Ok(Self::ExtendedTaylor),
            3 => Ok(Self::Chung),
            _ => Err(()),
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Acceleration {
    pub(super) linear: Vec3,
    pub(super) angular: Vec3,
}

impl Integrator {
    pub(super) fn advance(
        self,
        p: Particle,
        spin: Vec3,
        a: Acceleration,
        previous: Acceleration,
        dt: f64,
    ) -> Result<(Particle, Vec3), Error> {
        let delta = |current: Vec3, old: Vec3| {
            if self == Self::Chung {
                dt * (current * 1.5 - old * 0.5)
            } else {
                dt * current
            }
        };
        let velocity = p.velocity + delta(a.linear, previous.linear);
        let angular = spin + delta(a.angular, previous.angular);
        let transport = match self {
            Self::CenteredDifference => velocity,
            Self::ForwardEuler => p.velocity,
            Self::ExtendedTaylor => p.velocity + (0.5 * dt) * a.linear,
            Self::Chung => {
                const BETA: f64 = 28. / 27.;
                p.velocity + dt * (BETA * a.linear + (0.5 - BETA) * previous.linear)
            }
        };
        let position = p.position + dt * transport;
        if !position.is_finite() || !velocity.is_finite() || !angular.is_finite() {
            return Err(Error::NonFinite);
        }
        Ok((Particle { position, velocity }, angular))
    }
}

impl Dem {
    /// Select the scheme used on subsequent steps. Switching to Chung
    /// initializes its linear and angular acceleration history to zero.
    /// Selecting the current scheme again preserves that history.
    pub fn set_integrator(&mut self, integrator: Integrator) {
        if self.integrator == integrator {
            return;
        }
        self.integrator = integrator;
        if integrator == Integrator::Chung {
            self.previous
                .resize(self.particles.len(), Acceleration::default());
        } else {
            self.previous = Vec::new();
            self.trial_accelerations = Vec::new();
        }
    }

    pub fn integrator(&self) -> Integrator {
        self.integrator
    }
}
