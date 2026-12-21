//! Fixed-step and adaptive Hilber–Hughes–Taylor integration of small, constrained systems.
//!
//! Like Chrono's ChTimestepperHHT, the correction solves for accelerations
//! and constraint multipliers at the end of the step. Coordinates here are
//! additive, with constant diagonal inertia. Re-evaluate forces and the
//! constraint Jacobian each iteration without forming their derivatives.
//! Stiff or strongly nonlinear loads can require smaller steps.

mod slider;
use crate::nonlinear::convergence::{ConvergenceHistory, Update};
pub use crate::nonlinear::{Convergence, StepControl, StepPolicy, StepReport};
use crate::{
    dense::{Cholesky, MAX_DOF},
    linear::LinearError,
};
pub use slider::{HhtCounts, SliderAssembly, SliderJoint};

/// Newton matrix setup policy. Reusing a factorization never carries it
/// across a rejection, retry or accepted substep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum JacobianUpdate {
    /// Factor the predictor's correction matrix for each trial (Chrono default).
    #[default]
    EveryStep,
    /// Refresh the matrix for every Newton correction.
    EveryIteration,
}

impl JacobianUpdate {
    /// Spelling from ChTimestepperImplicit::GetJacobianUpdateMethodAsString.
    pub const fn name(self) -> &'static str {
        match self {
            Self::EveryStep => "EVERY_STEP",
            Self::EveryIteration => "EVERY_ITERATION",
        }
    }
}

/// Position constraint C(q,t) = 0 and its row of partial derivatives dC/dq.
/// The reaction applied to the coordinates is the row times its multiplier.
#[derive(Clone, Copy, Debug)]
pub struct Constraint<const N: usize> {
    pub value: f64,
    pub jacobian: [f64; N],
}

/// A system of N second-order scalar coordinates with M independent
/// bilateral constraints. Functions may be evaluated repeatedly during a
/// trial step, including for states that are ultimately rejected.
pub trait Model<const N: usize, const M: usize> {
    /// ChLinkLock copies its Jacobian into the constraint rows during
    /// StateSolveCorrection, after loading the reaction residual. Use
    /// the most recent setup rows only for that residual. ChLinkMate writes
    /// its Jacobian during the state update and uses the current rows.
    fn lagged_reactions(&self) -> bool {
        false
    }
    fn inertia(&self) -> [f64; N];
    fn forces(&self, time: f64, position: &[f64; N], velocity: &[f64; N]) -> [f64; N];
    fn constraints(&self, time: f64, position: &[f64; N]) -> [Constraint<N>; M];
}

/// State at a time boundary. Provide the actual initial accelerations and
/// multipliers for a consistent start, or zero to reproduce cold startup.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State<const N: usize, const M: usize> {
    pub time: f64,
    pub position: [f64; N],
    pub velocity: [f64; N],
    pub acceleration: [f64; N],
    pub multipliers: [f64; M],
}

#[derive(Clone, Copy, Debug)]
pub struct Hht {
    /// Numerical damping in `[-1/3, 0]`. Zero gives average acceleration.
    pub alpha: f64,
    /// Absolute tolerance for each force residual.
    pub force_tolerance: f64,
    /// Absolute tolerance for each position constraint.
    pub constraint_tolerance: f64,
    pub max_iterations: usize,
}

impl Default for Hht {
    fn default() -> Self {
        Self {
            alpha: -0.2,
            force_tolerance: 1e-10,
            constraint_tolerance: 1e-13,
            max_iterations: 25,
        }
    }
}

/// Adaptive Newton convergence tests as in Chrono's ChTimestepperHHT.
/// Relative tolerances and step limits belong to [StepControl].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdaptiveHht {
    /// Numerical damping in `[-1/3, 0]`.
    pub alpha: f64,
    /// Absolute tolerance on the dynamics residual, geometric violation
    /// and acceleration corrections.
    pub state_tolerance: f64,
    /// Absolute tolerance on multiplier corrections.
    pub multiplier_tolerance: f64,
    /// Number of corrections per trial before halving the step.
    pub max_iterations: usize,
}

impl Default for AdaptiveHht {
    fn default() -> Self {
        Self {
            alpha: -0.2,
            state_tolerance: 1e-10,
            multiplier_tolerance: 1e-10,
            max_iterations: 6,
        }
    }
}

fn hht_coefficients(alpha: f64) -> (f64, f64) {
    (0.25 * (1. - alpha).powi(2), 0.5 - alpha)
}

impl AdaptiveHht {
    /// Chrono's timestepper type spelling.
    pub const fn timestepper_type(&self) -> &'static str {
        "HHT"
    }

    /// Match ChTimestepperHHT::SetAlpha. Direct assignment to the alpha field
    /// remains strict at solve time, while the setter clamps finite values.
    pub fn set_alpha(&mut self, alpha: f64) -> Result<(), LinearError> {
        if !alpha.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        self.alpha = alpha.clamp(-1. / 3., 0.);
        Ok(())
    }

    /// Position and velocity update coefficients (beta, gamma).
    pub fn coefficients(&self) -> (f64, f64) {
        hht_coefficients(self.alpha)
    }
}

/// Every accepted endpoint, including the final state, and work over all trials.
#[derive(Debug, PartialEq)]
pub struct ControlledStep<const N: usize, const M: usize> {
    pub substeps: Vec<State<N, M>>,
    pub report: StepReport,
    /// Final correction of the last accepted substep.
    pub convergence: Convergence,
}

#[derive(Clone, Copy)]
struct TrialControl {
    relative: f64,
    multiplier_tolerance: f64,
    policy: StepPolicy,
}

fn dot<const N: usize>(a: &[f64; N], b: &[f64; N]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl<const N: usize, const M: usize> State<N, M> {
    fn net_force(&self, model: &impl Model<N, M>, rows: &[Constraint<N>; M]) -> [f64; N] {
        let mut f = model.forces(self.time, &self.position, &self.velocity);
        for (lambda, row) in self.multipliers.iter().zip(rows) {
            for (force, j) in f.iter_mut().zip(row.jacobian) {
                *force += lambda * j;
            }
        }
        f
    }

    fn finite(&self) -> bool {
        self.time.is_finite()
            && self
                .position
                .iter()
                .chain(&self.velocity)
                .chain(&self.acceleration)
                .chain(&self.multipliers)
                .all(|x| x.is_finite())
    }

    /// Return a new state only on convergence. Position constraints are
    /// enforced at the new time. No separate velocity projection is applied.
    pub fn step(
        &self,
        model: &impl Model<N, M>,
        dt: f64,
        settings: Hht,
    ) -> Result<Self, LinearError> {
        self.trial(
            model,
            dt,
            self.time + dt,
            settings,
            None,
            JacobianUpdate::EveryIteration,
        )
        .map(|(state, _, _, _)| state)
    }

    /// Advance one requested interval, retrying nonconverged steps at half
    /// their size. Commit state and controller only when the interval succeeds.
    /// Control follows Chrono's Newton convergence test. Each trial uses
    /// the incoming acceleration and multipliers as its initial estimate.
    /// Keep the controller between intervals to allow step growth after
    /// five consecutive substeps with at most three corrections each.
    /// The final step is clipped to the requested end time when necessary.
    pub fn step_controlled(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
    ) -> Result<ControlledStep<N, M>, LinearError> {
        self.step_controlled_with_jacobian(
            model,
            dt,
            settings,
            control,
            JacobianUpdate::EveryIteration,
        )
    }

    /// As [Self::step_controlled] with explicit control of factor reuse.
    /// EveryStep keeps the first Jacobian for each trial, including retries.
    /// The geometric violation and applied loads are always re-evaluated.
    /// With EveryStep, independence is required at the predictor, where
    /// the solver matrix is assembled.
    pub fn step_controlled_with_jacobian(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        update: JacobianUpdate,
    ) -> Result<ControlledStep<N, M>, LinearError> {
        self.controlled(model, dt, settings, control, update, None)
    }

    /// Follow Chrono's exact internal step size and termination settings.
    /// Non-dividing substeps can advance past the requested endpoint.
    pub fn step_with_policy(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        update: JacobianUpdate,
        policy: StepPolicy,
    ) -> Result<ControlledStep<N, M>, LinearError> {
        self.controlled(model, dt, settings, control, update, Some(policy))
    }

    fn controlled(
        &mut self,
        model: &impl Model<N, M>,
        dt: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        update: JacobianUpdate,
        policy: Option<StepPolicy>,
    ) -> Result<ControlledStep<N, M>, LinearError> {
        let end = self.time + dt;
        if !end.is_finite()
            || end <= self.time
            || !settings.multiplier_tolerance.is_finite()
            || settings.multiplier_tolerance <= 0.
        {
            return Err(LinearError::InvalidInput);
        }
        let hht = Hht {
            alpha: settings.alpha,
            max_iterations: settings.max_iterations,
            force_tolerance: settings.state_tolerance,
            constraint_tolerance: settings.state_tolerance,
        };
        let tolerances = Some(TrialControl {
            relative: control.relative_tolerance,
            multiplier_tolerance: settings.multiplier_tolerance,
            policy: policy.unwrap_or_default(),
        });
        let margin = control.min_step.min(1e-6);
        let mut current = *self;
        let mut substeps = Vec::new();
        let mut convergence = None;
        let report = control.advance(dt, hht.max_iterations, policy, |h, elapsed, last| {
            let time = if policy.is_some() {
                current.time + h
            } else if last {
                end
            } else {
                self.time + elapsed
            };
            if policy.is_none() && time > end {
                return Err(LinearError::NumericalBreakdown);
            }
            let (mut next, iterations, terminated, check) =
                current.trial(model, h, time, hht, tolerances, update)?;
            if last && (next.time - end).abs() < margin {
                next.time = end;
            }
            convergence = check;
            substeps.push(next);
            current = next;
            Ok((iterations, terminated))
        })?;
        // Each controlled trial performs at least one Newton correction.
        let convergence = convergence.ok_or(LinearError::NumericalBreakdown)?;
        *self = current;
        Ok(ControlledStep {
            report,
            substeps,
            convergence,
        })
    }

    fn trial(
        &self,
        model: &impl Model<N, M>,
        dt: f64,
        time: f64,
        settings: Hht,
        adaptive: Option<TrialControl>,
        update: JacobianUpdate,
    ) -> Result<(Self, usize, bool, Option<Convergence>), LinearError> {
        let Hht {
            alpha,
            force_tolerance,
            constraint_tolerance,
            max_iterations,
        } = settings;
        let mass = model.inertia();
        if M == 0
            || M > N
            || N > MAX_DOF
            || !self.finite()
            || !time.is_finite()
            || time <= self.time
            || !(-1. / 3.0..=0.).contains(&alpha)
            || max_iterations == 0
            || ![force_tolerance, constraint_tolerance]
                .iter()
                .chain(&mass)
                .all(|&x| x.is_finite() && x > 0.)
        {
            return Err(LinearError::InvalidInput);
        }
        let (beta, gamma) = hht_coefficients(alpha);
        let scale = dt * dt * beta;
        if scale <= 0. || !scale.is_finite() {
            return Err(LinearError::InvalidInput);
        }
        let mut loaded = model.constraints(self.time, &self.position);
        if loaded.iter().any(|r| !r.value.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        let previous = self.net_force(model, &loaded);
        let inv = mass.map(|m| (1. + alpha) / m);
        let mut next = Self { time, ..*self };
        if adaptive.is_some_and(|a| !a.policy.enabled) {
            next.acceleration = [0.; N];
        }
        let mut gram = vec![0.; M * M];
        let mut factor = None;
        let mut converged = false;
        let mut checks = ConvergenceHistory::default();
        for iteration in 0..=max_iterations {
            for i in 0..N {
                let a = self.acceleration[i];
                next.position[i] = self.position[i]
                    + dt * self.velocity[i]
                    + dt * dt * (0.5 - beta) * a
                    + scale * next.acceleration[i];
                next.velocity[i] =
                    self.velocity[i] + dt * (1. - gamma) * a + dt * gamma * next.acceleration[i];
            }
            if !next.finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            let rows = model.constraints(time, &next.position);
            let mut residual = if model.lagged_reactions() {
                next.net_force(model, &loaded)
            } else {
                next.net_force(model, &rows)
            };
            for i in 0..N {
                residual[i] -=
                    (mass[i] * next.acceleration[i] + alpha * previous[i]) / (1. + alpha);
            }
            if residual.iter().any(|x| !x.is_finite())
                || rows
                    .iter()
                    .any(|r| !r.value.is_finite() || !r.jacobian.iter().all(|x| x.is_finite()))
            {
                return Err(LinearError::NumericalBreakdown);
            }
            // Eliminate acceleration from the saddle point system. Solve
            // J W Jᵀ Δλ = −C/(β h²) − J W R, W = (1+α) M⁻¹.
            // A direct solve without Setup does not reload LinkLock
            // Jacobians. The same rows are needed for both elimination
            // and back-substitution even when the residual uses fresh rows.
            let setup = factor.is_none() || update == JacobianUpdate::EveryIteration;
            if setup {
                loaded = rows;
            }
            let mut rhs = [0.; M];
            for (i, row) in loaded.iter().enumerate() {
                let jw = std::array::from_fn(|k| row.jacobian[k] * inv[k]);
                rhs[i] = -rows[i].value / scale - dot(&jw, &residual);
                if setup {
                    for (j, column) in loaded[..=i].iter().enumerate() {
                        let value = dot(&jw, &column.jacobian);
                        gram[i * M + j] = value;
                        gram[j * M + i] = value;
                    }
                }
            }
            if setup {
                factor = Some(Cholesky::new(&gram)?);
            }
            let factor = factor.as_ref().ok_or(LinearError::NumericalBreakdown)?;
            // Validate even the final corrected state before committing.
            let terminated = !converged
                && iteration == max_iterations
                && adaptive.is_some_and(|a| !a.policy.enabled && a.policy.accept_terminated);
            if converged
                || terminated
                || (adaptive.is_none()
                    && residual.iter().all(|r| r.abs() <= force_tolerance)
                    && rows.iter().all(|r| r.value.abs() <= constraint_tolerance))
            {
                return Ok((next, iteration, terminated, checks.last));
            }
            if iteration == max_iterations {
                break;
            }
            let dl = factor.solve(&rhs)?;
            // Chrono checks pre-correction residuals but always applies
            // this iteration's update, including on the last allowed try.
            let residual_norms = adaptive.map(|settings| {
                let dynamics = residual.iter().fold(0_f64, |r, &x| r.hypot(x));
                let violation = rows.iter().fold(0_f64, |r, row| r.hypot(row.value));
                (settings, dynamics, violation)
            });
            for (i, row) in loaded.iter().enumerate() {
                next.multipliers[i] += dl[i];
                for (r, j) in residual.iter_mut().zip(row.jacobian) {
                    *r += j * dl[i];
                }
            }
            for i in 0..N {
                residual[i] *= inv[i];
                next.acceleration[i] += residual[i];
            }
            if let Some((settings, dynamics, violation)) = residual_norms {
                converged = checks.check(
                    dynamics,
                    violation,
                    settings.relative,
                    Update {
                        delta: &residual,
                        previous: &self.acceleration,
                        absolute: force_tolerance,
                    },
                    Update {
                        delta: &dl,
                        previous: &self.multipliers,
                        absolute: settings.multiplier_tolerance,
                    },
                )?;
            }
        }
        Err(LinearError::NoConvergence)
    }
}

/// Sliding cart attached to a spring at x = 0. A pendulum pivots on the
/// cart. Its angle runs counterclockwise from +X and gravity points down.
#[derive(Clone, Copy, Debug)]
pub struct SliderPendulum {
    pub cart_mass: f64,
    pub pendulum_mass: f64,
    /// Pendulum moment of inertia at its mass center.
    pub inertia: f64,
    /// Pivot to mass center distance.
    pub arm: f64,
    pub stiffness: f64,
    pub gravity: f64,
}

impl Default for SliderPendulum {
    fn default() -> Self {
        Self {
            cart_mass: 1.,
            pendulum_mass: 1.,
            inertia: 1.,
            arm: 0.5,
            stiffness: 10.,
            gravity: 10.,
        }
    }
}

impl Model<4, 2> for SliderPendulum {
    fn inertia(&self) -> [f64; 4] {
        [
            self.cart_mass,
            self.pendulum_mass,
            self.pendulum_mass,
            self.inertia,
        ]
    }
    fn forces(&self, _: f64, q: &[f64; 4], _: &[f64; 4]) -> [f64; 4] {
        [
            -self.stiffness * q[0],
            0.,
            -self.pendulum_mass * self.gravity,
            0.,
        ]
    }
    fn constraints(&self, _: f64, q: &[f64; 4]) -> [Constraint<4>; 2] {
        let (sin, cos) = q[3].sin_cos();
        [
            Constraint {
                value: q[1] - q[0] - self.arm * cos,
                jacobian: [-1., 1., 0., self.arm * sin],
            },
            Constraint {
                value: q[2] - self.arm * sin,
                jacobian: [0., 0., 1., -self.arm * cos],
            },
        ]
    }
}

impl SliderPendulum {
    /// Rest state with zero acceleration and reactions, as in
    /// utest_CH_slider_pend. Coordinates are cart x, bob x, bob y, angle.
    pub fn initial(&self, cart_x: f64, angle: f64) -> Option<State<4, 2>> {
        if ![self.cart_mass, self.pendulum_mass, self.inertia, self.arm]
            .iter()
            .all(|&x| x.is_finite() && x > 0.)
            || ![self.stiffness, self.gravity]
                .iter()
                .all(|&x| x.is_finite() && x >= 0.)
        {
            return None;
        }
        let state = State {
            time: 0.,
            position: [
                cart_x,
                cart_x + self.arm * angle.cos(),
                self.arm * angle.sin(),
                angle,
            ],
            velocity: [0.; 4],
            acceleration: [0.; 4],
            multipliers: [0.; 2],
        };
        state.finite().then_some(state)
    }

    pub fn energy(&self, state: &State<4, 2>) -> f64 {
        let q = state.position;
        let twice_ke: f64 = self
            .inertia()
            .iter()
            .zip(state.velocity)
            .map(|(m, v)| m * v * v)
            .sum();
        0.5 * (twice_ke + self.stiffness * q[0] * q[0]) + self.pendulum_mass * self.gravity * q[2]
    }
}
