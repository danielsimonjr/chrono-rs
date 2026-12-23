//! `SetFixedStepSize`, `GetFixedStepSize` and `AdvanceSimulation(duration)`
//! of `ChSystemDem`.
use super::{Dem, Error};

/// The most steps one [Dem::advance_simulation] takes, as one batch of the Wasm run.
pub const MAX_ADVANCE_STEPS: usize = 4096;

impl Dem {
    /// `SetFixedStepSize` (s): kept as f32, as `stepSize_UU` is. Returns
    /// false, with the size unchanged, unless it is positive and finite in
    /// f32.
    pub fn set_fixed_step_size(&mut self, size: f64) -> bool {
        let single = size as f32;
        if !(single.is_finite() && single > 0.) {
            return false;
        }
        self.fixed_step = single;
        true
    }

    /// `GetFixedStepSize` (s): 1e-4 rounded to f32 by default.
    pub fn fixed_step_size(&self) -> f64 {
        f64::from(self.fixed_step)
    }

    /// The step count of `AdvanceSimulation`: the duration over the fixed
    /// step, both in f32 as `ChDemSMC.cu` divides them, rounded half away
    /// from zero. None for a negative or non-finite duration or more than
    /// [MAX_ADVANCE_STEPS] steps.
    pub fn advance_steps(&self, duration: f64) -> Option<usize> {
        if !(duration.is_finite() && duration >= 0.) {
            return None;
        }
        let steps = f64::from((duration as f32 / self.fixed_step).round());
        (steps <= MAX_ADVANCE_STEPS as f64).then_some(steps as usize)
    }

    /// `AdvanceSimulation(duration)`: [Dem::advance_steps] steps of the fixed
    /// size. Returns the time advanced (s). The steps are committed only if
    /// all succeed; an invalid duration gives [Error::InvalidStep]. Either
    /// way a failure leaves the state unchanged.
    pub fn advance_simulation(&mut self, duration: f64) -> Result<f64, Error> {
        let steps = self.advance_steps(duration).ok_or(Error::InvalidStep)?;
        let dt = self.fixed_step_size();
        let mut next = self.clone();
        for _ in 0..steps {
            next.step(dt)?;
        }
        *self = next;
        Ok(steps as f64 * dt)
    }
}
