//! ChTimestepper for user-made systems: one type with the state, the counters, the text and the archives of the C++ classes,
//! for the 13 integration methods of ChTimestepper::Type and ChTimestepperExplicitProjected (Alessandro Tasora and Radu
//! Serban, Project Chrono, BSD-3-Clause).
use super::integrable::{advance, state_solve_a, Correction, Integrable};
use super::{ConstraintPenalty, ExplicitMethod};
use crate::constrained_hht::{AdaptiveHht, JacobianUpdate};
use crate::linear::LinearError;
use crate::nonlinear::StepControl;
use crate::solver::print_number as general;
use std::fmt::Write;

/// Method of a [Timestepper].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TimestepperKind {
    /// The six explicit methods, from ChTimestepperEulerExplicitIorder to ChTimestepperLeapfrog.
    Explicit(ExplicitMethod),
    /// ChTimestepperExplicitProjected: an explicit step, then a projection on the constraints. `stabilization` is the fraction of
    /// a violation that one step removes (0.8 in C++) and `recovery_speed` its largest speed (0 in C++: no recovery).
    ExplicitProjected {
        method: ExplicitMethod,
        stabilization: f64,
        recovery_speed: f64,
    },
    /// ChTimestepperEulerImplicit.
    EulerImplicit,
    /// ChTimestepperEulerImplicitLinearized.
    EulerImplicitLinearized,
    /// ChTimestepperEulerImplicitProjected.
    EulerImplicitProjected,
    /// ChTimestepperTrapezoidal.
    Trapezoidal,
    /// ChTimestepperTrapezoidalLinearized.
    TrapezoidalLinearized,
    /// ChTimestepperNewmark, with gamma in [0.5, 1] and beta in [0, 1] (0.6 and 0.3 in C++).
    Newmark { gamma: f64, beta: f64 },
    /// ChTimestepperHHT, with alpha in [-1/3, 0] (-0.2 in C++). The step size is controlled.
    Hht { alpha: f64 },
}

impl TimestepperKind {
    /// GetTypeAsString.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Explicit(method) => method.name(),
            Self::ExplicitProjected { .. } => "CUSTOM",
            Self::EulerImplicit => "EULER_IMPLICIT",
            Self::EulerImplicitLinearized => "EULER_IMPLICIT_LINEARIZED",
            Self::EulerImplicitProjected => "EULER_IMPLICIT_PROJECTED",
            Self::Trapezoidal => "TRAPEZOIDAL",
            Self::TrapezoidalLinearized => "TRAPEZOIDAL_LINEARIZED",
            Self::Newmark { .. } => "NEWMARK",
            Self::Hht { .. } => "HHT",
        }
    }

    /// The method with the C++ defaults for a name of [Self::name].
    pub fn parse(name: &str) -> Option<Self> {
        let explicit = ExplicitMethod::ALL.into_iter().find(|m| m.name() == name);
        if let Some(method) = explicit {
            return Some(Self::Explicit(method));
        }
        let projected = Self::ExplicitProjected {
            method: ExplicitMethod::SemiImplicitEuler,
            stabilization: 0.8,
            recovery_speed: 0.,
        };
        [
            projected,
            Self::EulerImplicit,
            Self::EulerImplicitLinearized,
            Self::EulerImplicitProjected,
            Self::Trapezoidal,
            Self::TrapezoidalLinearized,
            Self::Newmark {
                gamma: 0.6,
                beta: 0.3,
            },
            Self::Hht { alpha: -0.2 },
        ]
        .into_iter()
        .find(|k| k.name() == name)
    }

    fn valid(self) -> bool {
        match self {
            Self::ExplicitProjected {
                stabilization,
                recovery_speed,
                ..
            } => {
                (0. ..=1.).contains(&stabilization)
                    && recovery_speed.is_finite()
                    && recovery_speed >= 0.
            }
            Self::Newmark { gamma, beta } => (0.5..=1.).contains(&gamma) && beta > 0. && beta <= 1.,
            Self::Hht { alpha } => (-1. / 3. ..=0.).contains(&alpha),
            _ => true,
        }
    }

    /// The state is one packed vector (ChTimestepperIorder).
    const fn first_order(self) -> bool {
        matches!(
            self,
            Self::Explicit(
                ExplicitMethod::EulerI | ExplicitMethod::RungeKutta | ExplicitMethod::Heun
            )
        )
    }
}

/// Newton and step size settings of ChTimestepperImplicit, with its defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImplicitControls {
    pub max_iterations: usize,
    pub relative_tolerance: f64,
    /// Absolute tolerance of the residuals and of the state corrections.
    pub state_tolerance: f64,
    pub multiplier_tolerance: f64,
    pub jacobian_update: JacobianUpdate,
    /// AcceptTerminatedStep: keep the last iterate of a solve that did not converge.
    pub accept_terminated: bool,
    /// Halve the step of the HHT method when the iteration fails, and grow it after successes.
    pub step_control: bool,
    pub min_step: f64,
    /// Iterations up to which a step counts as successful.
    pub max_iterations_success: usize,
    /// Successful steps before the step grows.
    pub successful_steps: usize,
    pub increase_factor: f64,
    pub decrease_factor: f64,
    /// Trial steps of one [Timestepper::advance] before it fails as at the smallest step size. C++ has no limit.
    pub max_trials: usize,
}

impl Default for ImplicitControls {
    fn default() -> Self {
        Self {
            max_iterations: 6,
            relative_tolerance: 1e-4,
            state_tolerance: 1e-10,
            multiplier_tolerance: 1e-10,
            jacobian_update: JacobianUpdate::EveryStep,
            accept_terminated: true,
            step_control: true,
            min_step: 1e-10,
            max_iterations_success: 3,
            successful_steps: 5,
            increase_factor: 2.,
            decrease_factor: 0.5,
            max_trials: 1_000_000,
        }
    }
}

impl ImplicitControls {
    fn valid(&self) -> bool {
        let positive = [
            self.state_tolerance,
            self.multiplier_tolerance,
            self.min_step,
        ];
        self.max_iterations > 0
            && self.max_trials > 0
            && positive.iter().all(|v| v.is_finite() && *v > 0.)
            && self.relative_tolerance.is_finite()
            && self.relative_tolerance >= 0.
            && self.increase_factor.is_finite()
            && self.increase_factor >= 1.
            && self.decrease_factor > 0.
            && self.decrease_factor < 1.
    }
}

/// Failure of [Timestepper::advance]. The system keeps the state from before the step.
#[derive(Clone, Debug, PartialEq)]
pub enum StepError {
    /// A solve failed, or a value is not finite.
    Solver(LinearError),
    /// Newton did not converge and [ImplicitControls::accept_terminated] is off. The text is the report of C++.
    NotConverged(String),
    /// The step size or the number of trial steps reached its limit.
    MinimumStep(String),
}

impl From<LinearError> for StepError {
    fn from(error: LinearError) -> Self {
        Self::Solver(error)
    }
}

/// Counts of the last step and since the construction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Counts {
    iterations: usize,
    setups: usize,
    solves: usize,
}

#[derive(Clone, Copy, Debug, Default)]
struct Norms {
    r: f64,
    c: f64,
    ds: f64,
    dl: f64,
}

/// ChTimestepper with its system. [Self::advance] moves the system by a time step; the settings are those of the C++ classes.
///
/// ```
/// use chrono_rs::timestepper::{Network, NetworkLink, Timestepper, TimestepperKind};
/// let spring = NetworkLink { first: 0, second: None, stiffness: 4., cubic: 0., damping: 0. };
/// let mut system = Network::new(vec![1.], vec![spring], vec![], vec![]).unwrap();
/// system.set_state(&[1.], &[0.], 0.).unwrap();
/// let mut stepper = Timestepper::new(TimestepperKind::Trapezoidal, system).unwrap();
/// for _ in 0..100 {
///     stepper.advance(0.01).unwrap();
/// }
/// assert!((stepper.integrable().position()[0] - 2_f64.cos()).abs() < 1e-3);
/// ```
#[derive(Clone, Debug)]
pub struct Timestepper<S> {
    integrable: S,
    kind: TimestepperKind,
    controls: ImplicitControls,
    penalty: Option<ConstraintPenalty>,
    recovery_speed: Option<f64>,
    verbose: bool,
    log: String,
    time: f64,
    x: Vec<f64>,
    v: Vec<f64>,
    a: Vec<f64>,
    y: Vec<f64>,
    dydt: Vec<f64>,
    l: Vec<f64>,
    call_setup: bool,
    call_analyze: bool,
    step: Counts,
    total: Counts,
    terminated: usize,
    convergence_rate: f64,
    h: f64,
    successes: usize,
    norms: Norms,
}

/// Size of the text from which a verbose call adds no more lines.
pub(super) const MAX_LOG: usize = 1 << 20;

fn infinity(x: &[f64]) -> f64 {
    x.iter().fold(0., |m, v| m.max(v.abs()))
}

fn euclid(x: &[f64]) -> f64 {
    x.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// wrmsNorm with the weights `1 / (rtol |x| + atol)`.
pub(super) fn weighted(x: &[f64], reference: &[f64], rtol: f64, atol: f64) -> f64 {
    if x.is_empty() {
        return 0.;
    }
    let sum: f64 = x
        .iter()
        .zip(reference)
        .map(|(x, r)| {
            let w = 1. / (rtol * r.abs() + atol);
            (x * w) * (x * w)
        })
        .sum();
    (sum / x.len() as f64).sqrt()
}

fn add(x: &mut [f64], dx: &[f64], s: f64) {
    for (x, d) in x.iter_mut().zip(dx) {
        *x += s * d;
    }
}

impl<S: Integrable> Timestepper<S> {
    /// A stepper with the defaults of the C++ class. Refused for a parameter of `kind` outside its range. A beta of zero is
    /// refused too: C++ accepts it and divides by it.
    pub fn new(kind: TimestepperKind, integrable: S) -> Result<Self, LinearError> {
        if !kind.valid() {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            integrable,
            kind,
            controls: ImplicitControls::default(),
            penalty: None,
            recovery_speed: None,
            verbose: false,
            log: String::new(),
            time: 0.,
            x: vec![],
            v: vec![],
            a: vec![],
            y: vec![],
            dydt: vec![],
            l: vec![],
            call_setup: true,
            call_analyze: true,
            step: Counts::default(),
            total: Counts::default(),
            terminated: 0,
            convergence_rate: 0.,
            h: 1e6,
            successes: 0,
            norms: Norms::default(),
        })
    }

    /// GetType.
    pub fn kind(&self) -> TimestepperKind {
        self.kind
    }
    /// GetIntegrable, GetIntegrableIorder and GetIntegrableIIorder.
    pub fn integrable(&self) -> &S {
        &self.integrable
    }
    pub fn integrable_mut(&mut self) -> &mut S {
        &mut self.integrable
    }
    pub fn into_integrable(self) -> S {
        self.integrable
    }
    /// SetIntegrable: replace the system and return the old one. The states of [Self::state_pos] and the others are cleared; the
    /// settings, the counters and the step size stay.
    pub fn set_integrable(&mut self, integrable: S) -> S {
        for v in [
            &mut self.x,
            &mut self.v,
            &mut self.a,
            &mut self.y,
            &mut self.dydt,
        ] {
            v.clear();
        }
        self.call_setup = true;
        self.call_analyze = true;
        std::mem::replace(&mut self.integrable, integrable)
    }

    /// GetStatePos: the positions at the end of the last step of a second-order method. Empty before a step.
    pub fn state_pos(&self) -> &[f64] {
        &self.x
    }
    /// GetStateVel.
    pub fn state_vel(&self) -> &[f64] {
        &self.v
    }
    /// GetStateAcc: the accelerations that the method keeps: the last evaluated ones of the explicit methods, the ones at the end
    /// of the step of Newmark and HHT, zero for the other implicit methods, which give them to the system only.
    pub fn state_acc(&self) -> &[f64] {
        &self.a
    }
    /// GetState: the packed state `[x; v]` at the end of the last step of a first-order method.
    pub fn state(&self) -> &[f64] {
        &self.y
    }
    /// GetStateDt: the last evaluated packed derivative of a first-order method.
    pub fn state_dt(&self) -> &[f64] {
        &self.dydt
    }
    /// GetLagrangeMultipliers of the last step. ChTimestepperExplicitProjected of C++ hides this vector by another member, so its
    /// getter gives the one of the base class, which stays empty.
    pub fn lagrange_multipliers(&self) -> &[f64] {
        &self.l
    }
    /// GetTime: the time in seconds at the end of the last step.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// SetVerbose: describe each step in [Self::log].
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }
    pub fn is_verbose(&self) -> bool {
        self.verbose
    }
    /// The text that C++ prints during the last step, up to 1 MiB.
    pub fn log(&self) -> &str {
        &self.log
    }

    fn talks(&self) -> bool {
        self.verbose && self.log.len() < MAX_LOG
    }

    pub fn controls(&self) -> &ImplicitControls {
        &self.controls
    }
    /// The setters of ChTimestepperImplicit. As SetJacobianUpdateMethod, a change to [JacobianUpdate::Never] forces a set-up.
    pub fn set_controls(&mut self, controls: ImplicitControls) -> Result<(), LinearError> {
        if !controls.valid() {
            return Err(LinearError::InvalidInput);
        }
        let never = JacobianUpdate::Never;
        if controls.jacobian_update == never && self.controls.jacobian_update != never {
            self.call_setup = true;
            self.call_analyze = true;
        }
        self.controls = controls;
        Ok(())
    }
    /// SetConstraintsAsPenaltyON and SetConstraintsAsPenaltyOFF of the explicit methods.
    pub fn set_constraints_as_penalty(
        &mut self,
        penalty: Option<ConstraintPenalty>,
    ) -> Result<(), LinearError> {
        if penalty.is_some_and(|p| !p.valid()) {
            return Err(LinearError::InvalidInput);
        }
        self.penalty = penalty;
        Ok(())
    }
    pub fn constraints_as_penalty(&self) -> Option<ConstraintPenalty> {
        self.penalty
    }
    /// Qc_do_clamp and Qc_clamping: limit of the speed that closes a constraint violation in the implicit methods.
    pub fn set_recovery_speed(&mut self, limit: Option<f64>) -> Result<(), LinearError> {
        if limit.is_some_and(|v| !v.is_finite() || v < 0.) {
            return Err(LinearError::InvalidInput);
        }
        self.recovery_speed = limit;
        Ok(())
    }

    /// GetNumStepIterations, GetNumStepSetupCalls and GetNumStepSolveCalls.
    pub fn step_counts(&self) -> [usize; 3] {
        [self.step.iterations, self.step.setups, self.step.solves]
    }
    /// GetNumIterations, GetNumSetupCalls and GetNumSolveCalls.
    pub fn total_counts(&self) -> [usize; 3] {
        [self.total.iterations, self.total.setups, self.total.solves]
    }
    /// GetNumTerminated: solves that ended without convergence.
    pub fn num_terminated(&self) -> usize {
        self.terminated
    }
    /// GetEstimatedConvergenceRate of the last HHT iteration.
    pub fn convergence_rate(&self) -> f64 {
        self.convergence_rate
    }
    /// The internal step size of the HHT method and its count of successful steps: the state of SaveInternalState.
    pub fn internal_state(&self) -> (f64, usize) {
        (self.h, self.successes)
    }
    /// LoadInternalState. Refused for a step size that is not positive.
    pub fn set_internal_state(&mut self, h: f64, successes: usize) -> Result<(), LinearError> {
        if !h.is_finite() || h <= 0. {
            return Err(LinearError::InvalidInput);
        }
        (self.h, self.successes) = (h, successes);
        Ok(())
    }

    /// Advance: move the system by `dt` seconds. After an error the system has its state from before the call.
    pub fn advance(&mut self, dt: f64) -> Result<(), StepError> {
        if !dt.is_finite() || dt <= 0. {
            return Err(LinearError::InvalidInput.into());
        }
        let (n, nv, m) = self.sizes();
        let (mut x, mut v, mut a, mut l) = (vec![0.; n], vec![0.; nv], vec![0.; nv], vec![0.; m]);
        let t = self.integrable.state_gather(&mut x, &mut v);
        self.integrable.state_gather_acceleration(&mut a);
        self.integrable.state_gather_reactions(&mut l);
        self.log.clear();
        let result = self.run(dt);
        if result.is_err() {
            self.integrable.state_scatter(&x, &v, t, true);
            self.integrable.state_scatter_acceleration(&a);
            self.integrable.state_scatter_reactions(&l);
            self.time = t;
            self.call_setup = true;
        }
        result
    }

    fn sizes(&self) -> (usize, usize, usize) {
        let s = &self.integrable;
        (s.num_positions(), s.num_velocities(), s.num_constraints())
    }

    fn run(&mut self, dt: f64) -> Result<(), StepError> {
        if let TimestepperKind::Explicit(method) = self.kind {
            return self.explicit(method, dt);
        }
        if let TimestepperKind::ExplicitProjected {
            method,
            stabilization,
            recovery_speed,
        } = self.kind
        {
            return self.explicit_projected(method, stabilization, recovery_speed, dt);
        }
        self.step = Counts::default();
        if self.integrable.state_modified() {
            self.call_setup = true;
            self.call_analyze = true;
            if self.talks() {
                self.log.push_str("  Force full Setup\n");
            }
        }
        self.setup_state();
        match self.kind {
            TimestepperKind::EulerImplicit => self.newton(dt, NewtonRule::Euler)?,
            TimestepperKind::Trapezoidal => self.newton(dt, NewtonRule::Trapezoidal)?,
            TimestepperKind::Newmark { gamma, beta } => {
                self.newton(dt, NewtonRule::Newmark { gamma, beta })?
            }
            TimestepperKind::Hht { alpha } => self.controlled(dt, alpha)?,
            TimestepperKind::TrapezoidalLinearized => self.trapezoidal_linearized(dt)?,
            TimestepperKind::EulerImplicitProjected => self.euler_linearized(dt, true)?,
            _ => self.euler_linearized(dt, false)?,
        }
        self.total.iterations += self.step.iterations;
        self.total.setups += self.step.setups;
        self.total.solves += self.step.solves;
        Ok(())
    }

    /// StateSetup and StateGather.
    fn setup_state(&mut self) {
        let (n, nv, m) = self.sizes();
        self.x.resize(n, 0.);
        self.v.resize(nv, 0.);
        self.a.resize(nv, 0.);
        self.l = vec![0.; m];
        self.time = self.integrable.state_gather(&mut self.x, &mut self.v);
    }

    /// Scatter the end of a step: the state, the accelerations and the multipliers.
    fn finish(&mut self, a: &[f64], end: bool) -> Result<(), StepError> {
        self.finish_in_order(a, end, false)
    }

    /// [Self::finish], with the accelerations before the state when `acceleration_first` is set, as
    /// ChTimestepperEulerImplicit and ChTimestepperTrapezoidal do (ChTimestepperImplicit.cpp:499-506, :830-837): a
    /// system that stores the accelerations with its positions, such as a body with a quaternion, takes them at
    /// the last Newton iterate.
    fn finish_in_order(
        &mut self,
        a: &[f64],
        end: bool,
        acceleration_first: bool,
    ) -> Result<(), StepError> {
        let values = [&self.x[..], &self.v, a, &self.l];
        if values.iter().any(|v| v.iter().any(|x| !x.is_finite())) {
            return Err(LinearError::NumericalBreakdown.into());
        }
        if acceleration_first {
            self.integrable.state_scatter_acceleration(a);
        }
        self.integrable
            .state_scatter(&self.x, &self.v, self.time, true);
        if !acceleration_first {
            self.integrable.state_scatter_acceleration(a);
        }
        self.integrable.state_scatter_reactions(&self.l);
        if end {
            self.integrable.state_on_end_step(self.time);
        }
        Ok(())
    }

    // --- Explicit methods.

    /// StateSolve on a packed state.
    fn derivative(
        &mut self,
        y: &[f64],
        t: f64,
        dt: f64,
        scatter: bool,
    ) -> Result<Vec<f64>, LinearError> {
        let (n, nv, _) = self.sizes();
        let (x, v) = y.split_at(n);
        let mut dydt = [v, &vec![0.; nv]].concat();
        state_solve_a(
            &mut self.integrable,
            &mut dydt[nv..],
            &mut self.l,
            x,
            v,
            t,
            dt,
            scatter,
            self.penalty,
        )?;
        Ok(dydt)
    }

    /// StateIncrement on a packed state: `y ⊕ s dydt`.
    fn increment(&self, y: &[f64], dydt: &[f64], s: f64) -> Vec<f64> {
        let (n, nv, _) = self.sizes();
        let mut next = advance(&self.integrable, &y[..n], &dydt[..nv], s);
        next.extend(y[n..].iter().zip(&dydt[nv..]).map(|(v, a)| v + a * s));
        next
    }

    fn explicit(&mut self, method: ExplicitMethod, dt: f64) -> Result<(), StepError> {
        if TimestepperKind::Explicit(method).first_order() {
            return self.explicit_packed(method, dt);
        }
        self.setup_state();
        let t = self.time;
        let mut a = vec![0.; self.v.len()];
        if method == ExplicitMethod::Leapfrog {
            let mut old = a.clone();
            self.integrable.state_gather_acceleration(&mut old);
            let change: Vec<f64> = self
                .v
                .iter()
                .zip(&old)
                .map(|(v, a)| v * dt + a * (0.5 * dt * dt))
                .collect();
            self.x = advance(&self.integrable, &self.x, &change, 1.);
            state_solve_a(
                &mut self.integrable,
                &mut a,
                &mut self.l,
                &self.x,
                &self.v,
                t,
                dt,
                true,
                self.penalty,
            )?;
            for ((v, old), new) in self.v.iter_mut().zip(&old).zip(&a) {
                *v += (old + new) * (0.5 * dt);
            }
        } else {
            state_solve_a(
                &mut self.integrable,
                &mut a,
                &mut self.l,
                &self.x,
                &self.v,
                t,
                dt,
                false,
                self.penalty,
            )?;
            let old = self.v.clone();
            add(&mut self.v, &a, dt);
            let speed = if method == ExplicitMethod::EulerII {
                &old
            } else {
                &self.v
            };
            self.x = advance(&self.integrable, &self.x, speed, dt);
        }
        self.time = t + dt;
        self.a = a.clone();
        self.finish(&a, true)
    }

    fn explicit_packed(&mut self, method: ExplicitMethod, dt: f64) -> Result<(), StepError> {
        let (n, nv, m) = self.sizes();
        self.l = vec![0.; m];
        let (mut x, mut v) = (vec![0.; n], vec![0.; nv]);
        let t = self.integrable.state_gather(&mut x, &mut v);
        let y = [x, v].concat();
        let k1 = self.derivative(&y, t, dt, false)?;
        let (next, last) = match method {
            ExplicitMethod::RungeKutta => {
                let k2 =
                    self.derivative(&self.increment(&y, &k1, 0.5 * dt), t + dt * 0.5, dt, true)?;
                let k3 =
                    self.derivative(&self.increment(&y, &k2, 0.5 * dt), t + dt * 0.5, dt, true)?;
                let k4 = self.derivative(&self.increment(&y, &k3, dt), t + dt, dt, true)?;
                let mean: Vec<f64> = (0..k1.len())
                    .map(|i| (k1[i] + k2[i] * 2. + k3[i] * 2. + k4[i]) * (1. / 6.))
                    .collect();
                (self.increment(&y, &mean, dt), k4)
            }
            ExplicitMethod::Heun => {
                let k2 = self.derivative(&self.increment(&y, &k1, dt), t + dt, dt, true)?;
                let sum: Vec<f64> = k1.iter().zip(&k2).map(|(a, b)| a + b).collect();
                (self.increment(&y, &sum, dt / 2.), k2)
            }
            _ => (self.increment(&y, &k1, dt), k1),
        };
        self.time = t + dt;
        self.x = next[..n].to_vec();
        self.v = next[n..].to_vec();
        let a = last[nv..].to_vec();
        self.y = next;
        self.dydt = last;
        let result = self.finish(&a, true);
        // GetStatePos and the others belong to the second-order methods.
        self.x.clear();
        self.v.clear();
        result
    }

    fn explicit_projected(
        &mut self,
        method: ExplicitMethod,
        stabilization: f64,
        recovery_speed: f64,
        dt: f64,
    ) -> Result<(), StepError> {
        self.explicit(method, dt)?;
        self.setup_state();
        let (_, nv, m) = self.sizes();
        self.integrable.state_gather_acceleration(&mut self.a);
        let mut explicit = vec![0.; m];
        self.integrable.state_gather_reactions(&mut explicit);
        self.l = explicit.iter().map(|l| l * dt).collect();
        let (mut r, mut qc) = (vec![0.; nv], vec![0.; m]);
        self.integrable.load_residual_mv(&mut r, &self.v, 1.);
        self.integrable.load_constraint_c(
            &mut qc,
            stabilization / dt,
            stabilization,
            Some(recovery_speed),
        );
        self.integrable.load_constraint_ct(&mut qc, 1., dt);
        let mut end = vec![0.; nv];
        let system = Correction {
            residual: &r,
            constraints: &qc,
            factors: [1., 0., 0.],
            setup: true,
            analyze: true,
        };
        self.integrable
            .state_solve_correction(system, &mut end, &mut self.l)?;
        for (l, e) in self.l.iter_mut().zip(&explicit) {
            *l = *l * (1. / dt) + e;
        }
        let change: Vec<f64> = end.iter().zip(&self.v).map(|(e, v)| e - v).collect();
        self.x = advance(&self.integrable, &self.x, &change, dt);
        add(&mut self.a, &change, 1. / dt);
        self.v = end;
        let a = self.a.clone();
        self.finish(&a, false)
    }

    // --- Implicit methods.

    fn correct(
        &mut self,
        r: &[f64],
        qc: &[f64],
        factors: [f64; 3],
        dv: &mut [f64],
        dl: &mut [f64],
        setup: bool,
    ) -> Result<(), LinearError> {
        let system = Correction {
            residual: r,
            constraints: qc,
            factors,
            setup,
            analyze: self.call_analyze,
        };
        self.integrable.state_solve_correction(system, dv, dl)?;
        self.step.solves += 1;
        self.step.setups += usize::from(setup);
        if setup {
            self.call_analyze = false;
        }
        Ok(())
    }

    fn residual_report(&self) -> String {
        let tolerance = self.controls.state_tolerance;
        let test = |x: f64| if x < tolerance { "<" } else { ">=" };
        let (r, c) = (self.norms.r, self.norms.c);
        format!(
            "residual test: |R| = {} {} {tol}, |C| = {} {} {tol}",
            general(r),
            test(r),
            general(c),
            test(c),
            tol = general(tolerance)
        )
    }

    fn convergence_report(&self) -> String {
        let test = |x: f64| if x < 1. { "<" } else { ">=" };
        let (ds, dl) = (self.norms.ds, self.norms.dl);
        format!(
            "{}; update test: |Ds|_WRMS = {} {} 1, |Dl|_WRMS = {} {} 1",
            self.residual_report(),
            general(ds),
            test(ds),
            general(dl),
            test(dl)
        )
    }

    /// OnAdvance of ChTimestepperEulerImplicit, ChTimestepperTrapezoidal and ChTimestepperNewmark.
    fn newton(&mut self, dt: f64, rule: NewtonRule) -> Result<(), StepError> {
        let (_, nv, m) = self.sizes();
        let t = self.time;
        let (mut ds, mut dl) = (vec![0.; nv], vec![0.; m]);
        let (x0, v0) = (self.x.clone(), self.v.clone());
        let mut a0 = vec![0.; nv];
        let mut anew = vec![0.; nv];
        let mut old = vec![0.; nv];
        let mut vnew = v0.clone();
        let mut xnew;
        // Factors of C at position level and of the violation in its residual, of C at velocity level, and of the reactions.
        let (c_position, c_violation, c_velocity, c_reaction, factors);
        match rule {
            NewtonRule::Newmark { gamma, beta } => {
                self.integrable.state_gather_acceleration(&mut a0);
                // X + V dt + A dt² (1/2 - beta): two increments in turn, as ChState applies them.
                let moved = advance(&self.integrable, &x0, &v0, dt);
                xnew = advance(&self.integrable, &moved, &a0, dt * dt * (0.5 - beta));
                add(&mut vnew, &a0, dt * (1. - gamma));
                self.call_setup = true;
                c_position = 1. / (beta * dt * dt);
                c_violation = beta * dt * dt;
                c_velocity = 1. / (gamma * dt);
                c_reaction = 1.;
                factors = [1., -dt * gamma, -dt * dt * beta];
            }
            NewtonRule::Euler => {
                xnew = advance(&self.integrable, &x0, &v0, dt);
                (c_position, c_violation, c_velocity, c_reaction) = (1. / dt, dt, 1., dt);
                factors = [1., -dt, -dt * dt];
            }
            NewtonRule::Trapezoidal => {
                xnew = advance(&self.integrable, &x0, &v0, dt);
                self.integrable.load_residual_f(&mut old, dt * 0.5);
                self.integrable.load_residual_mv(&mut old, &v0, 1.);
                (c_position, c_violation, c_velocity, c_reaction) = (1. / dt, dt, 1., dt * 0.5);
                factors = [1., -dt * 0.5, -dt * dt * 0.25];
            }
        }
        let newmark = matches!(rule, NewtonRule::Newmark { .. });
        let every = self.controls.jacobian_update == JacobianUpdate::EveryIteration;
        let mut converged = false;
        for iteration in 0..self.controls.max_iterations {
            self.integrable.state_scatter(&xnew, &vnew, t + dt, false);
            let mut r = old.clone();
            let mut qc = vec![0.; m];
            match rule {
                NewtonRule::Euler => {
                    let change: Vec<f64> = v0.iter().zip(&vnew).map(|(a, b)| a - b).collect();
                    self.integrable.load_residual_f(&mut r, dt);
                    self.integrable.load_residual_mv(&mut r, &change, 1.);
                    self.integrable
                        .load_residual_cql(&mut r, &self.l, c_reaction);
                }
                NewtonRule::Trapezoidal => {
                    self.integrable.load_residual_f(&mut r, dt * 0.5);
                    self.integrable.load_residual_mv(&mut r, &vnew, -1.);
                    self.integrable
                        .load_residual_cql(&mut r, &self.l, c_reaction);
                }
                NewtonRule::Newmark { .. } => {
                    self.integrable.load_residual_f(&mut r, 1.);
                    self.integrable
                        .load_residual_cql(&mut r, &self.l, c_reaction);
                    self.integrable.load_residual_mv(&mut r, &anew, -1.);
                }
            }
            self.integrable
                .load_constraint_c(&mut qc, c_position, c_velocity, self.recovery_speed);
            self.norms.r = infinity(&r);
            self.norms.c = c_violation * infinity(&qc);
            if self.talks() {
                let (r, c) = (general(self.norms.r), general(self.norms.c));
                let _ = writeln!(
                    self.log,
                    " {} iteration={iteration}  |R|={r}  |C|={c}",
                    rule.name()
                );
            }
            let tolerance = self.controls.state_tolerance;
            if self.norms.r < tolerance && self.norms.c < tolerance {
                if self.talks() && newmark {
                    let (t, h) = (general(t + dt), general(dt));
                    let _ = writeln!(
                        self.log,
                        " Newmark NR converged ({iteration}).  T = {t}  h = {h}"
                    );
                }
                converged = true;
                break;
            }
            let setup = !newmark || self.call_setup;
            if self.talks() && newmark && !every && setup {
                self.log.push_str(" Newmark call Setup.\n");
            }
            self.correct(&r, &qc, factors, &mut ds, &mut dl, setup)?;
            self.step.iterations += 1;
            match rule {
                NewtonRule::Euler => {
                    // ChTimestepperEulerImplicit scales Dl in place. The next Newton solve
                    // reuses the force correction as its initial guess when warm starting.
                    let scale = 1. / dt;
                    dl.iter_mut().for_each(|d| *d *= scale);
                    add(&mut self.l, &dl, 1.);
                    add(&mut vnew, &ds, 1.);
                    xnew = advance(&self.integrable, &x0, &vnew, dt);
                }
                NewtonRule::Trapezoidal => {
                    add(&mut self.l, &dl, 2. / dt);
                    add(&mut vnew, &ds, 1.);
                    let sum: Vec<f64> = vnew.iter().zip(&v0).map(|(a, b)| a + b).collect();
                    xnew = advance(&self.integrable, &x0, &sum, dt * 0.5);
                }
                NewtonRule::Newmark { gamma, beta } => {
                    self.call_setup = every;
                    add(&mut self.l, &dl, 1.);
                    add(&mut anew, &ds, 1.);
                    (xnew, vnew) = self.newmark_state(&x0, &v0, &a0, &anew, dt, gamma, beta);
                }
            }
            if xnew
                .iter()
                .chain(&vnew)
                .chain(&self.l)
                .any(|v| !v.is_finite())
            {
                return Err(LinearError::NumericalBreakdown.into());
            }
        }
        if !converged {
            let report = self.residual_report();
            if !self.controls.accept_terminated {
                let _ = writeln!(
                    self.log,
                    "  [ERROR] Newton did not converge. Exiting.\n  Last Newton iteration: {report}"
                );
                return Err(StepError::NotConverged(report));
            }
            self.terminated += 1;
            if self.talks() {
                let _ = writeln!(
                    self.log,
                    "  Newton terminated; last Newton iteration: {report}"
                );
            }
        }
        let a: Vec<f64> = if newmark {
            self.a = anew.clone();
            anew
        } else {
            vnew.iter()
                .zip(&v0)
                .map(|(new, old)| (new - old) * (1. / dt))
                .collect()
        };
        self.x = xnew;
        self.v = vnew;
        self.time = t + dt;
        if matches!(rule, NewtonRule::Trapezoidal) {
            self.l.iter_mut().for_each(|l| *l *= 0.5);
        }
        self.finish_in_order(&a, true, !newmark)
    }

    /// The update formulas of Newmark and HHT.
    #[allow(clippy::too_many_arguments)]
    fn newmark_state(
        &self,
        x: &[f64],
        v: &[f64],
        a: &[f64],
        anew: &[f64],
        h: f64,
        gamma: f64,
        beta: f64,
    ) -> (Vec<f64>, Vec<f64>) {
        // X + V h + A h² (1/2 - beta) + Anew h² beta: three increments in turn, as ChState applies them
        // (ChTimestepperImplicit.cpp:1075, ChTimestepperHHT.cpp:99, :157). They differ from one summed increment for
        // positions that are not additive, such as quaternions.
        let moved = advance(&self.integrable, x, v, h);
        let moved = advance(&self.integrable, &moved, a, h * h * (0.5 - beta));
        let speed = (0..v.len())
            .map(|i| v[i] + a[i] * (h * (1. - gamma)) + anew[i] * (h * gamma))
            .collect();
        (advance(&self.integrable, &moved, anew, h * h * beta), speed)
    }

    /// OnAdvance of ChTimestepperEulerImplicitLinearized and, with `project`, ChTimestepperEulerImplicitProjected.
    fn euler_linearized(&mut self, dt: f64, project: bool) -> Result<(), StepError> {
        let (_, nv, m) = self.sizes();
        let old = self.v.clone();
        let (mut r, mut qc) = (vec![0.; nv], vec![0.; m]);
        let mut l = vec![0.; m];
        if !project {
            self.integrable.state_gather_reactions(&mut l);
            l.iter_mut().for_each(|l| *l *= dt);
        }
        self.integrable.load_residual_f(&mut r, dt);
        self.integrable.load_residual_mv(&mut r, &old, 1.);
        let limit = if project {
            self.recovery_speed.map(|_| 0.)
        } else {
            self.recovery_speed
        };
        self.integrable
            .load_constraint_c(&mut qc, 1. / dt, 1., limit);
        self.integrable.load_constraint_ct(&mut qc, 1., dt);
        let mut v = old.clone();
        self.correct(&r, &qc, [1., -dt, -dt * dt], &mut v, &mut l, true)?;
        self.step.iterations += 1;
        self.l = l.iter().map(|l| l * (1. / dt)).collect();
        self.v = v;
        self.x = advance(&self.integrable, &self.x, &self.v, dt);
        self.time += dt;
        let a: Vec<f64> = self
            .v
            .iter()
            .zip(&old)
            .map(|(new, old)| (new - old) * (1. / dt))
            .collect();
        if !project {
            return self.finish(&a, true);
        }
        self.finish(&a, false)?;
        // Position stabilization with the mass matrix as metric.
        let mut qc = vec![0.; m];
        self.integrable.load_constraint_c(&mut qc, 1., 0., None);
        let (mut change, mut l) = (vec![0.; nv], vec![0.; m]);
        self.correct(&vec![0.; nv], &qc, [1., 0., 0.], &mut change, &mut l, true)?;
        // The multipliers of the correction replace those of the step here; the system keeps the reactions.
        self.l = l;
        self.x = advance(&self.integrable, &self.x, &change, 1.);
        if self.x.iter().any(|x| !x.is_finite()) {
            return Err(LinearError::NumericalBreakdown.into());
        }
        self.integrable
            .state_scatter(&self.x, &self.v, self.time, true);
        self.integrable.state_on_end_step(self.time);
        Ok(())
    }

    /// OnAdvance of ChTimestepperTrapezoidalLinearized.
    fn trapezoidal_linearized(&mut self, dt: f64) -> Result<(), StepError> {
        let (_, nv, m) = self.sizes();
        let (x0, v0, t) = (self.x.clone(), self.v.clone(), self.time);
        let xnew = advance(&self.integrable, &x0, &v0, dt);
        let (mut r, mut qc) = (vec![0.; nv], vec![0.; m]);
        self.integrable.load_residual_f(&mut r, dt * 0.5);
        self.integrable.load_residual_mv(&mut r, &v0, 1.);
        self.integrable.state_scatter(&xnew, &v0, t + dt, false);
        self.integrable.load_residual_f(&mut r, dt * 0.5);
        self.integrable.load_residual_mv(&mut r, &v0, -1.);
        self.integrable
            .load_constraint_c(&mut qc, 1. / dt, 1., self.recovery_speed);
        let (mut ds, mut dl) = (vec![0.; nv], vec![0.; m]);
        self.correct(
            &r,
            &qc,
            [1., -dt * 0.5, -dt * dt * 0.25],
            &mut ds,
            &mut dl,
            true,
        )?;
        self.step.iterations = 1;
        add(&mut self.v, &ds, 1.);
        self.l = dl.iter().map(|l| l * (2. / dt) * 0.5).collect();
        let sum: Vec<f64> = self.v.iter().zip(&v0).map(|(a, b)| a + b).collect();
        self.x = advance(&self.integrable, &x0, &sum, dt * 0.5);
        self.time = t + dt;
        let a: Vec<f64> = ds.iter().map(|d| d * (1. / dt)).collect();
        self.finish(&a, true)
    }

    /// ChTimestepperImplicit::OnAdvance with the functions of ChTimestepperHHT.
    fn controlled(&mut self, dt: f64, alpha: f64) -> Result<(), StepError> {
        let settings = AdaptiveHht {
            alpha,
            ..Default::default()
        };
        let (beta, gamma) = settings.coefficients();
        let (_, nv, m) = self.sizes();
        self.integrable.state_gather_acceleration(&mut self.a);
        self.integrable.state_gather_reactions(&mut self.l);
        let c = self.controls;
        let end = self.time + dt;
        if !c.step_control {
            self.h = dt;
            self.successes = 0;
        } else if self.successes >= c.successful_steps {
            let larger = (self.h * c.increase_factor).min(dt);
            if larger > self.h + c.min_step {
                self.h = larger;
                self.successes = 0;
                if self.talks() {
                    let _ = writeln!(self.log, "  Increase stepsize to {}", general(self.h));
                }
            }
        }
        self.h = self.h.min(dt);
        let mut elapsed = 0.;
        let mut correction = 0.;
        let mut trials = 0;
        loop {
            if trials == c.max_trials {
                return Err(StepError::MinimumStep(self.convergence_report()));
            }
            trials += 1;
            // PrepareStep.
            let remaining = (dt - elapsed) - correction;
            let (h, last) = StepControl::trial_step(self.h, remaining, c.min_step);
            let mut anew = if c.step_control {
                self.a.clone()
            } else {
                vec![0.; nv]
            };
            let (mut xnew, mut vnew) =
                self.newmark_state(&self.x, &self.v, &self.a, &anew, h, gamma, beta);
            let mut old = vec![0.; nv];
            self.integrable
                .load_residual_f(&mut old, -alpha / (1. + alpha));
            self.integrable.load_constraint_jacobians();
            self.integrable
                .load_residual_cql(&mut old, &self.l, -alpha / (1. + alpha));
            let mut lnew = self.l.clone();
            let (mut ds, mut dl) = (vec![0.; nv], vec![0.; m]);
            let mut history = [0.; 3];
            let mut converged = None;
            let mut current = false;
            for iteration in 0..c.max_iterations {
                match c.jacobian_update {
                    JacobianUpdate::EveryStep if iteration == 0 => self.call_setup = true,
                    JacobianUpdate::EveryIteration => self.call_setup = true,
                    _ => {}
                }
                if self.talks() && self.call_setup {
                    self.log.push_str("  Call Setup\n");
                }
                // Increment.
                self.integrable
                    .state_scatter(&xnew, &vnew, self.time + h, false);
                let (mut r, mut qc) = (old.clone(), vec![0.; m]);
                self.integrable.load_residual_f(&mut r, 1.);
                self.integrable.load_residual_cql(&mut r, &lnew, 1.);
                self.integrable
                    .load_residual_mv(&mut r, &anew, -1. / (1. + alpha));
                self.integrable.load_constraint_c(
                    &mut qc,
                    1. / (beta * h * h),
                    1. / (gamma * h),
                    self.recovery_speed,
                );
                let factors = [1. / (1. + alpha), -h * gamma, -h * h * beta];
                let setup = self.call_setup;
                self.correct(&r, &qc, factors, &mut ds, &mut dl, setup)?;
                current |= setup;
                self.step.iterations += 1;
                self.call_setup = false;
                add(&mut lnew, &dl, 1.);
                add(&mut anew, &ds, 1.);
                (xnew, vnew) = self.newmark_state(&self.x, &self.v, &self.a, &anew, h, gamma, beta);
                // CheckConvergence.
                self.norms = Norms {
                    r: euclid(&r),
                    c: beta * h * h * euclid(&qc),
                    ds: weighted(&ds, &self.a, c.relative_tolerance, c.state_tolerance),
                    dl: weighted(&dl, &self.l, c.relative_tolerance, c.multiplier_tolerance),
                };
                history[iteration % 3] = euclid(&ds);
                self.convergence_rate = if iteration < 2 {
                    1.
                } else {
                    let at = |back: usize| history[(iteration - back) % 3];
                    (at(0) / at(1)).ln() / (at(1) / at(2)).ln()
                };
                if self.talks() {
                    let n = self.norms;
                    let _ = write!(
                        self.log,
                        "  Newton iteration: {iteration}  |R| = {}  |C| = {}  |Ds| = {}  |Dl| = {}",
                        general(n.r),
                        general(n.c),
                        general(n.ds),
                        general(n.dl)
                    );
                    if iteration >= 2 {
                        let _ = write!(
                            self.log,
                            "  Conv. rate = {}",
                            general(self.convergence_rate)
                        );
                    }
                    self.log.push('\n');
                }
                let n = self.norms;
                if (n.r < c.state_tolerance && n.c < c.state_tolerance) || (n.ds < 1. && n.dl < 1.)
                {
                    converged = Some(iteration);
                    break;
                }
            }
            let accept = if let Some(iteration) = converged {
                self.successes = if iteration < c.max_iterations_success {
                    self.successes + 1
                } else {
                    0
                };
                if self.talks() {
                    let _ = writeln!(
                        self.log,
                        "  Newton converged in {} iterations.   Number successful steps: {}   T = {}  h = {}",
                        iteration + 1,
                        self.successes,
                        general(self.time + h),
                        general(h)
                    );
                }
                true
            } else if !current && c.jacobian_update != JacobianUpdate::Never {
                self.successes = 0;
                if self.talks() {
                    self.log
                        .push_str("  Re-attempt step with updated matrix.\n");
                }
                self.call_setup = true;
                false
            } else if c.step_control {
                self.successes = 0;
                self.h = h * c.decrease_factor;
                let report = self.convergence_report();
                if self.talks() {
                    let h = general(self.h);
                    let _ = writeln!(
                        self.log,
                        "  Last Newton iteration: {report}\n  Reduce stepsize to {h}"
                    );
                }
                if self.h < c.min_step {
                    let _ = writeln!(
                        self.log,
                        "  [ERROR] Integrator at minimum stepsize. Exiting.\n  Last Newton iteration: {report}"
                    );
                    return Err(StepError::MinimumStep(report));
                }
                self.call_setup = true;
                false
            } else {
                let report = self.convergence_report();
                if !c.accept_terminated {
                    let _ = writeln!(
                        self.log,
                        "  [ERROR] Newton did not converge with up-to-date or non-modifiable Jacobian. Exiting.\n  Last Newton iteration: {report}"
                    );
                    return Err(StepError::NotConverged(report));
                }
                self.successes = 0;
                if self.talks() {
                    let t = general(self.time + h);
                    let _ = writeln!(
                        self.log,
                        "  Newton terminated; advance T = {t}\n  Last Newton iteration: {report}"
                    );
                }
                self.terminated += 1;
                true
            };
            if accept {
                let next = elapsed + h;
                correction += StepControl::duration_error(elapsed, h, next);
                elapsed = next;
                self.time = if last { end } else { self.time + h };
                self.x = xnew;
                self.v = vnew;
                self.a = anew;
                self.l = lnew;
                if last || elapsed >= dt {
                    break;
                }
            }
            // ResetStep.
            if self.x.iter().chain(&self.v).any(|v| !v.is_finite()) {
                return Err(LinearError::NumericalBreakdown.into());
            }
            self.integrable
                .state_scatter(&self.x, &self.v, self.time, false);
        }
        let a = self.a.clone();
        self.finish(&a, true)?;
        self.call_setup = false;
        Ok(())
    }
}

#[derive(Clone, Copy)]
enum NewtonRule {
    Euler,
    Trapezoidal,
    Newmark { gamma: f64, beta: f64 },
}

impl NewtonRule {
    const fn name(self) -> &'static str {
        match self {
            Self::Euler => "Euler",
            Self::Trapezoidal => "Trapezoidal",
            Self::Newmark { .. } => "Newmark",
        }
    }
}
