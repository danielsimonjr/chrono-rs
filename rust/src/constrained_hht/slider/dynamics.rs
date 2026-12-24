//! Step and frame dynamics requests on the planar slider assembly.
use super::{
    AdaptiveHht, ExplicitStepper, HhtCounts, ImplicitMethod, ImplicitSettings, LinearError,
    NewmarkSettings, Projection, SliderAssembly, StepControl, StepPolicy,
};
use crate::constrained_hht::frame_interval;
use crate::timestepper::ExplicitMethod;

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

/// HHT work for one outer step or frame. Accepted and rejected counts
/// include internal substeps and retries with a fresh Jacobian.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HhtFrameReport {
    pub dynamics: DynamicsReport,
    pub accepted: usize,
    pub rejected: usize,
}

#[derive(Clone, Copy)]
enum Request {
    Step,
    Frame(f64),
    Relax(usize),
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
        self.dynamics(Request::Step, step_size, stiffness, method)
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
        self.dynamics(Request::Frame(frame_time), step_size, stiffness, method)
    }

    /// ChSystem::DoStaticRelaxing. Advance successively shorter frames
    /// from rest, retaining positions and reactions and resetting time
    /// after each frame. A zero iteration count only brings bodies to rest.
    pub fn do_static_relaxing(
        &mut self,
        step_size: f64,
        num_iterations: usize,
        stiffness: f64,
        method: DynamicsMethod,
    ) -> Result<DynamicsReport, LinearError> {
        self.dynamics(Request::Relax(num_iterations), step_size, stiffness, method)
    }

    /// Static relaxation with HHT. The controller carries its internal
    /// step and streak between relaxation iterations and dynamics restarts.
    pub fn do_static_relaxing_hht(
        &mut self,
        step_size: f64,
        num_iterations: usize,
        stiffness: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        policy: StepPolicy,
    ) -> Result<HhtFrameReport, LinearError> {
        self.hht_dynamics(
            Request::Relax(num_iterations),
            step_size,
            stiffness,
            settings,
            control,
            policy,
        )
    }

    /// With no target perform one ChSystem dynamics step. Otherwise
    /// advance a frame using the actual time after each adaptive step.
    /// A non-dividing internal step may overshoot the requested target.
    /// Carry control to the next call to retain the internal step and
    /// success count. A failed frame leaves it and the system unchanged.
    pub fn do_hht_dynamics(
        &mut self,
        target: Option<f64>,
        step_size: f64,
        stiffness: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        policy: StepPolicy,
    ) -> Result<HhtFrameReport, LinearError> {
        self.hht_dynamics(
            target.map_or(Request::Step, Request::Frame),
            step_size,
            stiffness,
            settings,
            control,
            policy,
        )
    }

    fn hht_dynamics(
        &mut self,
        request: Request,
        step_size: f64,
        stiffness: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        policy: StepPolicy,
    ) -> Result<HhtFrameReport, LinearError> {
        if !control.valid(policy)
            || !(-1. / 3.0..=0.).contains(&settings.alpha)
            || !(1..=256).contains(&settings.max_iterations)
            || ![settings.state_tolerance, settings.multiplier_tolerance]
                .iter()
                .all(|&v| v.is_finite() && v > 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let mut next_control = *control;
        let (mut accepted, mut rejected) = (0, 0);
        let dynamics = self.advance_dynamics(request, step_size, stiffness, |next, h| {
            let trace = next.step_with_policy(h, stiffness, settings, &mut next_control, policy)?;
            accepted += trace.report.accepted;
            rejected += trace.report.rejected;
            if accepted + rejected > 65_536 {
                return Err(LinearError::InvalidInput);
            }
            Ok(())
        })?;
        *control = next_control;
        Ok(HhtFrameReport {
            dynamics,
            accepted,
            rejected,
        })
    }

    fn dynamics(
        &mut self,
        request: Request,
        step_size: f64,
        stiffness: f64,
        method: DynamicsMethod,
    ) -> Result<DynamicsReport, LinearError> {
        if !method.valid() {
            return Err(LinearError::InvalidInput);
        }
        if let DynamicsMethod::Projected(_, projection) = method {
            let requested = match request {
                Request::Step => 1.,
                Request::Frame(frame) => ((frame - self.state.time) / step_size).ceil(),
                Request::Relax(iterations) => 2. * iterations as f64,
            };
            if requested * projection.solver.max_iterations as f64 > 1_000_000. {
                return Err(LinearError::InvalidInput);
            }
        }
        self.advance_dynamics(request, step_size, stiffness, |next, h| {
            // Leapfrog scatters the predicted position even though it
            // samples acceleration at the old time, refreshing the spring.
            if let DynamicsMethod::Explicit(stepper) | DynamicsMethod::Projected(stepper, _) =
                method
            {
                if stepper.method == ExplicitMethod::Leapfrog {
                    next.model.rewound_support = None;
                }
            }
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
            Ok(())
        })
    }

    fn advance_dynamics(
        &mut self,
        request: Request,
        step_size: f64,
        stiffness: f64,
        mut step: impl FnMut(&mut Self, f64) -> Result<(), LinearError>,
    ) -> Result<DynamicsReport, LinearError> {
        if !step_size.is_finite()
            || step_size <= 0.
            || !stiffness.is_finite()
            || stiffness < 0.
            || matches!(request, Request::Frame(t) if !t.is_finite())
            || matches!(request, Request::Relax(iterations) if iterations > 1_000)
        {
            return Err(LinearError::InvalidInput);
        }
        let mut next = self.clone();
        let mut steps = 0;
        let mut frame = |model: &mut Self, target: Option<f64>| -> Result<(), LinearError> {
            model.step_size = step_size;
            loop {
                let h = if let Some(frame) = target {
                    let Some(interval) = frame_interval(model.state.time, frame, step_size, steps)?
                    else {
                        break;
                    };
                    interval
                } else {
                    step_size
                };
                let time = model.state.time;
                step(model, h)?;
                if !model.state.time.is_finite() || model.state.time <= time {
                    return Err(LinearError::NumericalBreakdown);
                }
                steps += 1;
                if target.is_none() {
                    break;
                }
            }
            Ok(())
        };
        match request {
            Request::Step => frame(&mut next, None)?,
            Request::Frame(t) => frame(&mut next, Some(t))?,
            Request::Relax(iterations) => {
                let time = next.state.time;
                next.last = HhtCounts::default();
                for remaining in (1..=iterations).rev() {
                    let end = time + (step_size * 1.8) * remaining as f64 / iterations as f64;
                    if !end.is_finite() {
                        return Err(LinearError::InvalidInput);
                    }
                    next.force_to_rest();
                    frame(&mut next, Some(end))?;
                    // Until the next StateScatter the first load sample
                    // retains the previous frame's final support position.
                    next.model.rewound_support = Some((time, next.state.time));
                    next.state.time = time;
                }
                next.model.rewound_support = None;
                next.force_to_rest();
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

    // ForceToRest clears both translational and rotational derivatives.
    // A loaded checkpoint can also cache the original quaternion rates.
    fn force_to_rest(&mut self) {
        self.state.velocity.fill(0.);
        self.state.acceleration.fill(0.);
        self.restored_rotations = None;
    }
}
