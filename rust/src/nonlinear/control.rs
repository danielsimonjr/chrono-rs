//! Step control for the nonlinear HHT solver, following
//! ChTimestepperImplicit::OnAdvance with a Jacobian at every iteration.
use super::{newton, Network};
use crate::linear::LinearError;

/// Carry this value between calls. Reset it after reinitializing the network.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StepControl {
    /// Last internal step in seconds. Zero requests a fresh start at dt.
    pub step_size: f64,
    /// Consecutive accepted substeps using at most three Newton corrections.
    pub successful_steps: u32,
    /// Smallest permitted step when halving a rejected trial.
    pub min_step: f64,
    /// Acceleration update tolerance relative to each previous acceleration.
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

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepReport {
    pub accepted: usize,
    pub rejected: usize,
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
        self.check(load)?;
        let end = self.state.time + dt;
        let StepControl {
            step_size,
            mut successful_steps,
            min_step,
            relative_tolerance,
            max_attempts,
        } = *control;
        if !end.is_finite()
            || end <= self.state.time
            || !step_size.is_finite()
            || step_size < 0.
            || !min_step.is_finite()
            || min_step <= 0.
            || !relative_tolerance.is_finite()
            || relative_tolerance < 0.
            || !(1..=256).contains(&max_attempts)
        {
            return Err(LinearError::InvalidInput);
        }

        let mut step = if step_size == 0. {
            dt
        } else {
            step_size.min(dt)
        };
        if successful_steps >= 5 {
            let larger = (step * 2.).min(dt);
            if larger > step + min_step {
                step = larger;
                successful_steps = 0;
            }
        }
        let mut current = self.state.clone();
        // The autonomous equations and interpolated loads use elapsed time.
        // Subtracting a large absolute time would round the integration
        // interval to a multiple of the local clock resolution.
        current.time = 0.;
        let mut report = StepReport::default();
        let mut forces = vec![0.; load.len()];
        for _ in 0..max_attempts {
            let remaining = dt - current.time;
            let last = step >= remaining || remaining - step < min_step.min(1e-6).min(step * 1e-6);
            let h = if last { remaining } else { step };
            if last {
                forces.copy_from_slice(load);
            } else {
                let t = ((current.time + h) / dt).clamp(0., 1.);
                for ((f, start), target) in forces.iter_mut().zip(&self.state.load).zip(load) {
                    *f = (1. - t) * start + t * target;
                }
            }
            match newton::trial(self, &current, &forces, h, Some(relative_tolerance)) {
                Ok(next) => {
                    report.accepted += 1;
                    report.iterations += next.iterations;
                    successful_steps = if next.iterations <= 3 {
                        successful_steps.saturating_add(1)
                    } else {
                        0
                    };
                    current = next;
                    if last || current.time >= dt {
                        current.time = end;
                        self.state = current;
                        control.step_size = step;
                        control.successful_steps = successful_steps;
                        return Ok(report);
                    }
                }
                Err(LinearError::NoConvergence) => {
                    report.rejected += 1;
                    report.iterations += self.options.max_iterations;
                    successful_steps = 0;
                    step = h / 2.;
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
