//! Fixed-step dynamics requests on the planar slider assembly.
use super::{
    ExplicitStepper, HhtCounts, ImplicitMethod, ImplicitSettings, LinearError, NewmarkSettings,
    Projection, SliderAssembly,
};
use crate::constrained_hht::frame_interval;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DynamicsMethod {
    Explicit(ExplicitStepper),
    Projected(ExplicitStepper, Projection),
    Implicit(ImplicitMethod, ImplicitSettings),
    Newmark(NewmarkSettings),
}

impl Default for DynamicsMethod {
    fn default() -> Self {
        Self::Implicit(ImplicitMethod::EulerLinearized, ImplicitSettings::default())
    }
}

impl DynamicsMethod {
    fn valid(self) -> bool {
        match self {
            Self::Explicit(stepper) => stepper.penalty.is_none_or(|p| p.valid()),
            Self::Projected(stepper, projection) => {
                Self::Explicit(stepper).valid()
                    && projection.valid()
                    && projection.solver.max_iterations <= 100_000
            }
            Self::Implicit(_, settings) => settings.valid() && settings.max_iterations <= 256,
            Self::Newmark(settings) => {
                settings.valid() && settings.beta > 0. && settings.max_iterations <= 256
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicsReport {
    pub steps: usize,
    /// Last interval, or the requested nominal step on a no-op frame.
    pub last_step: f64,
    /// Aggregate work for this request. SliderAssembly::step_counts
    /// continues to report just the last dynamics step.
    pub counts: HhtCounts,
    pub terminated: u64,
}

impl SliderAssembly {
    /// Most recently requested step, adjusted for the final interval of
    /// a kinematic or dynamic frame.
    pub fn step_size(&self) -> f64 {
        self.step_size
    }

    /// Dynamic steps only. Assemblies and kinematics do not increment it.
    pub fn num_steps(&self) -> u64 {
        self.num_steps
    }

    pub fn reset_num_steps(&mut self) {
        self.num_steps = 0;
    }

    /// ChSystem::DoStepDynamics for a fixed-step integrator.
    pub fn do_step_dynamics(
        &mut self,
        step_size: f64,
        stiffness: f64,
        method: DynamicsMethod,
    ) -> Result<DynamicsReport, LinearError> {
        self.dynamics(None, step_size, stiffness, method)
    }

    /// ChSystem::DoFrameDynamics. The spring setting applies to the full
    /// request. A failed inner step leaves the previous frame intact.
    pub fn do_frame_dynamics(
        &mut self,
        frame_time: f64,
        step_size: f64,
        stiffness: f64,
        method: DynamicsMethod,
    ) -> Result<DynamicsReport, LinearError> {
        self.dynamics(Some(frame_time), step_size, stiffness, method)
    }

    fn dynamics(
        &mut self,
        target: Option<f64>,
        step_size: f64,
        stiffness: f64,
        method: DynamicsMethod,
    ) -> Result<DynamicsReport, LinearError> {
        if !step_size.is_finite()
            || step_size <= 0.
            || !stiffness.is_finite()
            || stiffness < 0.
            || !method.valid()
            || target.is_some_and(|time| !time.is_finite())
        {
            return Err(LinearError::InvalidInput);
        }
        if let (Some(frame), DynamicsMethod::Projected(_, projection)) = (target, method) {
            let requested = ((frame - self.state.time) / step_size).ceil();
            if requested * projection.solver.max_iterations as f64 > 1_000_000. {
                return Err(LinearError::InvalidInput);
            }
        }
        let mut next = self.clone();
        next.step_size = step_size;
        let mut steps = 0;
        loop {
            let h = if let Some(frame) = target {
                let Some(interval) = frame_interval(next.state.time, frame, step_size, steps)?
                else {
                    break;
                };
                interval
            } else {
                step_size
            };
            let time = next.state.time;
            match method {
                DynamicsMethod::Explicit(stepper) => {
                    next.step_explicit(h, stiffness, stepper)?;
                }
                DynamicsMethod::Projected(stepper, projection) => {
                    next.step_projected(h, stiffness, stepper, projection)?;
                }
                DynamicsMethod::Implicit(kind, settings) => {
                    next.step_implicit(h, stiffness, kind, settings)?;
                }
                DynamicsMethod::Newmark(settings) => {
                    next.step_newmark(h, stiffness, settings)?;
                }
            }
            if !next.state.time.is_finite() || next.state.time <= time {
                return Err(LinearError::NumericalBreakdown);
            }
            steps += 1;
            if target.is_none() {
                break;
            }
        }
        let report = DynamicsReport {
            steps,
            last_step: next.step_size,
            counts: HhtCounts {
                iterations: next.total.iterations - self.total.iterations,
                setup_calls: next.total.setup_calls - self.total.setup_calls,
                solve_calls: next.total.solve_calls - self.total.solve_calls,
            },
            terminated: next.terminated - self.terminated,
        };
        *self = next;
        Ok(report)
    }
}
