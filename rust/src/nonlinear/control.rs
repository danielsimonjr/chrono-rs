//! Step control for nonlinear and constrained HHT solvers, following
//! ChTimestepperImplicit::OnAdvance.
use super::{newton, Network};
use crate::linear::LinearError;

/// Carry this value between calls. Reset it after reinitializing the model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepControl {
    /// Last internal step in seconds. Zero requests a fresh start at dt.
    pub step_size: f64,
    /// Consecutive accepted substeps within the easy-iteration limit.
    pub successful_steps: u32,
    /// Smallest permitted step when reducing a rejected trial.
    pub min_step: f64,
    /// Update tolerance relative to each previous acceleration or multiplier.
    pub relative_tolerance: f64,
    /// Budget for accepted and rejected substeps together, at most 256.
    pub max_attempts: usize,
}

impl Default for StepControl {
    fn default() -> Self {
        Self {
            step_size: 0.,
            successful_steps: 0,
            min_step: 1e-10,
            relative_tolerance: 1e-4,
            max_attempts: 256,
        }
    }
}

/// ChTimestepperImplicit step adjustment and termination policy.
/// Explicit policies use Chrono's proposal and endpoint handling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepPolicy {
    /// False requests a single step with a zero endpoint acceleration guess.
    pub enabled: bool,
    /// Commit a finite nonconverged iterate only when stepping is fixed.
    pub accept_terminated: bool,
    pub max_success_iterations: usize,
    pub required_successful_steps: u32,
    pub increase_factor: f64,
    pub decrease_factor: f64,
}

impl Default for StepPolicy {
    fn default() -> Self {
        Self {
            enabled: true,
            accept_terminated: true,
            max_success_iterations: 3,
            required_successful_steps: 5,
            increase_factor: 2.,
            decrease_factor: 0.5,
        }
    }
}

impl StepPolicy {
    fn valid(self) -> bool {
        self.max_success_iterations <= i32::MAX as usize
            && (1..=i32::MAX as u32).contains(&self.required_successful_steps)
            && self.increase_factor.is_finite()
            && self.increase_factor > 1.
            && self.decrease_factor > 0.
            && self.decrease_factor < 1.
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepReport {
    pub accepted: usize,
    pub rejected: usize,
    /// Accepted nonconverged fixed steps (zero or one per interval).
    pub terminated: usize,
    /// All Newton corrections, including those from rejected attempts.
    pub iterations: usize,
}

impl Network {
    /// Advance exactly dt with linear interpolation between the last and
    /// requested external loads. Reduce the step on Newton failure. After
    /// five easy substeps try twice the last step at the next call.
    ///
    /// As in Chrono, this controls convergence rather than truncation error.
    /// The final substep is shortened if necessary to avoid overshooting.
    /// Failure leaves both material history and controller unchanged.
    pub fn step_controlled(
        &mut self,
        dt: f64,
        load: &[f64],
        control: &mut StepControl,
    ) -> Result<StepReport, LinearError> {
        self.controlled(dt, load, control, None)
    }

    /// Apply Chrono step control, shortening the final trial to reach the
    /// requested load at the end of the interval.
    pub fn step_with_policy(
        &mut self,
        dt: f64,
        load: &[f64],
        control: &mut StepControl,
        policy: StepPolicy,
    ) -> Result<StepReport, LinearError> {
        self.controlled(dt, load, control, Some(policy))
    }

    fn controlled(
        &mut self,
        dt: f64,
        load: &[f64],
        control: &mut StepControl,
        policy: Option<StepPolicy>,
    ) -> Result<StepReport, LinearError> {
        self.check(load)?;
        let end = self.state.time + dt;
        if !end.is_finite() || end <= self.state.time {
            return Err(LinearError::InvalidInput);
        }
        let relative_tolerance = control.relative_tolerance;
        let mut current = self.state.clone();
        let mut next_control = *control;
        // The autonomous equations and interpolated loads use elapsed time.
        // Subtracting a large absolute time would round the integration
        // interval to a multiple of the local clock resolution.
        current.time = 0.;
        let mut forces = vec![0.; load.len()];
        let report = next_control.advance(
            dt,
            self.options.max_iterations,
            policy,
            |h, elapsed, last| {
                if last {
                    forces.copy_from_slice(load);
                } else {
                    let t = (elapsed / dt).clamp(0., 1.);
                    for ((f, start), target) in forces.iter_mut().zip(&self.state.load).zip(load) {
                        *f = (1. - t) * start + t * target;
                    }
                }
                let (endpoint, terminated) = newton::trial(
                    self,
                    &current,
                    &forces,
                    h,
                    Some(relative_tolerance),
                    policy.unwrap_or_default(),
                )?;
                current = endpoint;
                Ok(Some((current.iterations, terminated)))
            },
        )?;
        current.time = end;
        *control = next_control;
        self.state = current;
        Ok(report)
    }
}

impl StepControl {
    /// Lost low bits of a positive duration sum (Neumaier summation).
    /// Account for accepted steps only. For 32 steps of 1 ms / 32, using
    /// the rounded sum alone would shorten the last solve by 92 ulps.
    pub(crate) fn duration_error(elapsed: f64, h: f64, next: f64) -> f64 {
        (elapsed.max(h) - next) + elapsed.min(h)
    }

    /// Limit the solve itself, retaining the proposal for the next call.
    /// Absorb roundoff at an exact division without skipping a short step.
    pub(crate) fn trial_step(step: f64, remaining: f64, min_step: f64) -> (f64, bool) {
        let margin = min_step.min(1e-6).min(step * 1e-6);
        if step >= remaining || remaining - step < margin {
            (remaining, true)
        } else if remaining - step < 0.5 * step {
            // Share a short remainder between two solves. Constraint corrections scale as 1/h^2.
            (0.5 * remaining, false)
        } else {
            (step, false)
        }
    }

    /// The complete ChTimestepperImplicit::SaveInternalState block.
    /// Chrono uses an initial internal step of 1e6 before the first Advance.
    /// Solver tolerances, policy and cumulative counts are stored separately.
    pub fn save_internal_state(&self) -> Result<[f64; 2], LinearError> {
        let h = match self.step_size {
            0. if self.successful_steps == 0 => 1e6,
            step if step.is_finite() && step > 0. => step,
            _ => return Err(LinearError::InvalidInput),
        };
        Ok([h, f64::from(self.successful_steps)])
    }

    /// Restore exactly the positive step and unsigned success streak.
    /// Preserve all other settings. A malformed block has no effect.
    pub fn load_internal_state(&mut self, entries: &[f64]) -> Result<(), LinearError> {
        let &[step, streak] = entries else {
            return Err(LinearError::InvalidInput);
        };
        if !step.is_finite()
            || step <= 0.
            || !(0.0..=f64::from(u32::MAX)).contains(&streak)
            || streak.fract() != 0.
        {
            return Err(LinearError::InvalidInput);
        }
        self.step_size = step;
        self.successful_steps = streak as u32;
        Ok(())
    }

    pub(crate) fn valid(self, policy: StepPolicy) -> bool {
        policy.valid()
            && self.step_size.is_finite()
            && self.step_size >= 0.
            && self.min_step.is_finite()
            && self.min_step > 0.
            && self.relative_tolerance.is_finite()
            && self.relative_tolerance >= 0.
            && (1..=256).contains(&self.max_attempts)
    }

    // Pass the proposed duration, elapsed endpoint and final-step flag.
    // The callback updates private trial state only for accepted steps.
    // The caller commits that state only if the whole interval succeeds.
    // None means a stale Jacobian exhausted the Newton budget. Re-attempt
    // at unchanged h with a fresh factor before considering a reduction.
    pub(crate) fn advance(
        &mut self,
        dt: f64,
        max_iterations: usize,
        policy: Option<StepPolicy>,
        mut trial: impl FnMut(f64, f64, bool) -> Result<Option<(usize, bool)>, LinearError>,
    ) -> Result<StepReport, LinearError> {
        let policy = policy.unwrap_or_default();
        let StepControl {
            step_size,
            mut successful_steps,
            min_step,
            max_attempts,
            ..
        } = *self;
        if !self.valid(policy)
            || !dt.is_finite()
            || dt <= 0.
            || max_iterations.checked_mul(max_attempts).is_none()
        {
            return Err(LinearError::InvalidInput);
        }

        let mut step = if step_size == 0. || !policy.enabled {
            dt
        } else {
            step_size.min(dt)
        };
        if !policy.enabled {
            successful_steps = 0;
        } else if successful_steps >= policy.required_successful_steps {
            let larger = (step * policy.increase_factor).min(dt);
            if larger > step + min_step {
                step = larger;
                successful_steps = 0;
            }
        }
        let mut report = StepReport::default();
        let mut elapsed = 0.;
        let mut correction = 0.;
        for _ in 0..max_attempts {
            let remaining = (dt - elapsed) - correction;
            let (h, last) = Self::trial_step(step, remaining, min_step);
            let target = elapsed + h;
            if !target.is_finite() || target <= elapsed {
                return Err(LinearError::NumericalBreakdown);
            }
            match trial(h, if last { dt } else { target }, last) {
                Ok(None) => {
                    report.rejected += 1;
                    report.iterations += max_iterations;
                    successful_steps = 0;
                }
                Ok(Some((iterations, terminated))) => {
                    report.terminated += usize::from(terminated);
                    report.accepted += 1;
                    report.iterations += iterations;
                    successful_steps = if !terminated && iterations <= policy.max_success_iterations
                    {
                        successful_steps.saturating_add(1)
                    } else {
                        0
                    };
                    correction += Self::duration_error(elapsed, h, target);
                    elapsed = target;
                    if last || elapsed >= dt {
                        self.step_size = step;
                        self.successful_steps = successful_steps;
                        return Ok(report);
                    }
                }
                Err(LinearError::NoConvergence) if policy.enabled => {
                    report.rejected += 1;
                    report.iterations += max_iterations;
                    successful_steps = 0;
                    step = h * policy.decrease_factor;
                    if step < min_step {
                        break;
                    }
                }
                Err(e) => return Err(e),
            }
        }
        Err(LinearError::NoConvergence)
    }
}

#[cfg(test)]
mod tests {
    use super::StepControl;

    #[test]
    fn final_duration_retains_exact_subdivisions_and_real_tails() {
        let interval = 0.001;
        let h = interval / 32.;
        for dt in [interval, interval - 1e-13, interval + 1e-13] {
            let mut control = StepControl {
                step_size: h,
                ..StepControl::default()
            };
            let mut calls = 0;
            let report = control
                .advance(dt, 1, None, |step, target, last| {
                    calls += 1;
                    if calls == 7 {
                        // Refresh the Jacobian and retry without consuming time.
                        return Ok(None);
                    }
                    if last {
                        assert_eq!(calls, 33);
                        assert_eq!(target, dt);
                        assert_eq!(step, h + (dt - interval));
                    } else {
                        assert_eq!(step, h);
                    }
                    Ok(Some((1, false)))
                })
                .unwrap();
            assert_eq!((report.accepted, report.rejected), (32, 1));
        }
    }
}
