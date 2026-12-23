//! `SetFixedStepSize`, `GetFixedStepSize` and `AdvanceSimulation(duration)`
//! of `ChSystemDem`.
use super::{Dem, Error};

/// The most steps one [Dem::advance_simulation] takes, as one batch of the Wasm run.
pub const MAX_ADVANCE_STEPS: usize = 4096;

impl Dem {
    /// `SetMaxSafeVelocity_SU`, here in m/s: a step fails with
    /// [Error::UnsafeVelocity], its state unchanged, when a velocity
    /// component of a free grain reaches this magnitude at its start, where
    /// the CUDA solver aborts. Infinity, the default, sets no limit. The C++
    /// compares without the sign (`ChDemSMC.cuh:1304`), so a grain that moves
    /// along a negative axis is never caught; [Dem::set_compiled_quirks]
    /// selects that test. `max_velocity / units.velocity` is the C++ value.
    /// Returns false, with the limit unchanged, unless it is positive.
    pub fn set_max_safe_velocity(&mut self, max_velocity: f64) -> bool {
        if max_velocity.is_nan() || max_velocity <= 0. {
            return false;
        }
        self.max_safe_velocity = max_velocity;
        true
    }

    /// The largest safe velocity (m/s), infinite by default.
    pub fn max_safe_velocity(&self) -> f64 {
        self.max_safe_velocity
    }

    pub(super) fn check_safe_velocity(&self) -> Result<(), Error> {
        if self.max_safe_velocity == f64::INFINITY {
            return Ok(());
        }
        let unsafe_speed = |v: f64| {
            let speed = if self.compiled_quirks { v } else { v.abs() };
            speed >= self.max_safe_velocity
        };
        let free = self.particles.iter().zip(&self.fixed).filter(|(_, &f)| !f);
        for (p, _) in free {
            if [p.velocity.x, p.velocity.y, p.velocity.z]
                .into_iter()
                .any(unsafe_speed)
            {
                return Err(Error::UnsafeVelocity);
            }
        }
        Ok(())
    }

    /// `GetRTF`: the wall-clock time of the last recorded advance over its
    /// simulated time, in f32; 0 before the first.
    pub fn rtf(&self) -> f32 {
        self.rtf
    }

    /// The timer of `AdvanceSimulation`: `elapsed` seconds of wall-clock time
    /// for `advanced` seconds of simulation. The caller holds the clock,
    /// since WebAssembly has none. As in the C++ an advance of no time keeps
    /// the factor. Returns false, with the factor unchanged, for a time that
    /// is negative or not finite. A checkpoint does not hold the factor.
    pub fn record_advance_time(&mut self, elapsed: f64, advanced: f64) -> bool {
        if ![elapsed, advanced]
            .iter()
            .all(|t| t.is_finite() && *t >= 0.)
        {
            return false;
        }
        if advanced > 0. {
            self.rtf = (elapsed / advanced) as f32;
        }
        true
    }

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
