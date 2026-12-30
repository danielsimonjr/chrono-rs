//! Planar specialization of the LinkLock and LinkMate slider assemblies in
//! utest_CH_slider_pend.cpp. Retain the complete correction and multiplier
//! vectors, including the out-of-plane zero entries used by the WRMS tests.
mod checkpoint;
mod dynamics;
use super::{
    AdaptiveHht, Constraint, ControlledStep, Convergence, ImplicitMethod, ImplicitReport,
    ImplicitSettings, JacobianUpdate, Model, NewmarkReport, NewmarkSettings, NewtonSolver,
    SliderPendulum, State, StepControl, StepPolicy,
};
use super::{AssemblyLevel, AssemblyReport, AssemblySettings, ExplicitReport, ProjectedReport};
use super::{KinematicsReport, SystemAssemblyModel, SystemAssemblyReport, SystemAssemblySettings};
use crate::linear::{LinearError, SparseQr};
use crate::quaternion_rate::QuaternionRate;
use crate::timestepper::{ExplicitStepper, Projection};
pub use dynamics::{DynamicsMethod, DynamicsReport, HhtFrameReport};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SliderJoint {
    Lock,
    Mate,
}

/// Newton solver work including any rejected trials.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct HhtCounts {
    pub iterations: u64,
    pub setup_calls: u64,
    pub solve_calls: u64,
}

/// A horizontal prismatic guide, revolute pendulum and zero-rest-length
/// spring from the cart to an anchor at A (1 − cos(ωt)). Only planar
/// initial conditions and loading are supported.
#[derive(Clone, Debug)]
pub struct SliderAssembly {
    model: AssemblyModel,
    state: State<12, 10>,
    removed: usize,
    step_size: f64,
    num_steps: u64,
    solver: NewtonSolver<12, 10>,
    explicit_rows: Option<[Constraint<12>; 10]>,
    last: HhtCounts,
    total: HhtCounts,
    terminated: u64,
    convergence: Option<Convergence>,
    // Preserve exact quaternion derivatives through load/save until a step commits.
    restored_rotations: Option<[QuaternionRate; 2]>,
}

#[derive(Clone, Copy, Debug)]
struct AssemblyModel {
    slider: SliderPendulum,
    joint: SliderJoint,
    amplitude: f64,
    angular_frequency: f64,
    // DoStaticRelaxing rewinds ChSystem time without recomputing
    // the spring load until the integrator scatters its next state.
    rewound_support: Option<(f64, f64)>,
}

// Test the rank of the transposed guide and pivot Jacobian before
// activating a supplemental Y guide, as in RemoveRedundantConstraints.
// For this assembly the original ten rows always take precedence.
fn factor_rows(rows: &[Constraint<12>]) -> Result<SparseQr, LinearError> {
    let entries = rows.iter().enumerate().flat_map(|(column, row)| {
        row.jacobian
            .iter()
            .enumerate()
            .map(move |(i, &v)| (i, column, v))
    });
    SparseQr::from_triplets(12, rows.len(), entries)
}

impl SliderAssembly {
    /// Start at rest with zero initial accelerations and reactions.
    /// Amplitude is in metres, angular frequency in radians per second.
    /// The optional extra Y guide at the origin duplicates the vertical
    /// prismatic constraint. Remove that row after confirming the rank.
    pub fn new(
        slider: SliderPendulum,
        joint: SliderJoint,
        cart_x: f64,
        angle: f64,
        amplitude: f64,
        angular_frequency: f64,
        redundant_guide: bool,
    ) -> Result<Self, LinearError> {
        if !amplitude.is_finite() || !angular_frequency.is_finite() || angular_frequency < 0. {
            return Err(LinearError::InvalidInput);
        }
        let [x, bx, by, theta] = slider
            .initial(cart_x, angle)
            .ok_or(LinearError::InvalidInput)?
            .position;
        let state = State {
            time: 0.,
            position: [x, 0., 0., 0., 0., 0., bx, by, 0., 0., 0., theta],
            velocity: [0.; 12],
            acceleration: [0.; 12],
            multipliers: [0.; 10],
        };
        let model = AssemblyModel {
            slider,
            joint,
            amplitude,
            angular_frequency,
            rewound_support: None,
        };
        let mut rows = model.constraints(0., &state.position).to_vec();
        factor_rows(&rows)?;
        let mut removed = 0;
        if redundant_guide {
            let mut extra = Constraint {
                value: 0.,
                jacobian: [0.; 12],
            };
            extra.jacobian[1] = -1.;
            extra.jacobian[5] = cart_x;
            rows.push(extra);
            match factor_rows(&rows) {
                Err(LinearError::RankDeficient) => removed = 1,
                Err(error) => return Err(error),
                Ok(_) => return Err(LinearError::InvalidInput),
            }
        }
        Ok(Self {
            model,
            state,
            removed,
            solver: NewtonSolver::new(JacobianUpdate::default()),
            explicit_rows: None,
            last: HhtCounts::default(),
            total: HhtCounts::default(),
            terminated: 0,
            convergence: None,
            step_size: 0.04,
            num_steps: 0,
            restored_rotations: None,
        })
    }

    /// Body order is cart then pendulum. Each block holds x,y,z,rx,ry,rz.
    /// The five guide multipliers and five revolute multipliers follow
    /// Chrono's local constraint frames. The reaction force on the bob in
    /// its own frame is minus multipliers 5, 6 and 7 (zero based).
    pub fn state(&self) -> &State<12, 10> {
        &self.state
    }

    pub fn removed_constraints(&self) -> usize {
        self.removed
    }

    /// The default matches ChTimestepperImplicit (EVERY_STEP).
    pub fn jacobian_update(&self) -> JacobianUpdate {
        self.solver.update
    }

    pub fn set_jacobian_update(&mut self, update: JacobianUpdate) {
        if update == JacobianUpdate::Never && self.solver.update != update {
            self.force_setup();
        }
        self.solver.update = update;
    }

    /// As when ChSystem::ForceUpdate signals a modified integrable.
    /// The next HHT correction must refresh the solver matrix.
    pub fn force_setup(&mut self) {
        self.solver.matrix = None;
        self.explicit_rows = None;
    }

    /// Counts over the most recent completed interval.
    pub fn step_counts(&self) -> HhtCounts {
        self.last
    }

    /// Counts over all completed intervals.
    pub fn counts(&self) -> HhtCounts {
        self.total
    }

    /// Last committed Newton check. Failed steps preserve this report.
    pub fn convergence(&self) -> Option<Convergence> {
        self.convergence
    }

    /// Total accepted fixed steps whose Newton solve failed to converge.
    pub fn num_terminated(&self) -> u64 {
        self.terminated
    }

    /// The supplied spring stiffness applies to both ends of this interval.
    /// No accepted substep or change of controls survives a failed interval.
    pub fn step_controlled(
        &mut self,
        dt: f64,
        stiffness: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
    ) -> Result<ControlledStep<12, 10>, LinearError> {
        self.controlled(dt, stiffness, settings, control, None)
    }

    /// Apply Chrono's step size and termination policy. A shorter final
    /// trial ends at the requested time without reducing the next proposal.
    pub fn step_with_policy(
        &mut self,
        dt: f64,
        stiffness: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        policy: StepPolicy,
    ) -> Result<ControlledStep<12, 10>, LinearError> {
        self.controlled(dt, stiffness, settings, control, Some(policy))
    }

    /// Run ChAssemblyAnalysis at the current time, retaining the most
    /// recent spring stiffness and the moving support configuration.
    pub fn assemble(
        &mut self,
        level: AssemblyLevel,
        settings: AssemblySettings,
    ) -> Result<AssemblyReport<10>, LinearError> {
        let report = self.state.assemble(&self.model, level, settings)?;
        self.record_assembly(report.position_solves, report.solve_calls);
        Ok(report)
    }

    /// ChSystem::DoAssembly with a separate direct acceleration level
    /// and dimensionless residuals evaluated after assembly.
    pub fn do_assembly(
        &mut self,
        level: AssemblyLevel,
        settings: SystemAssemblySettings,
    ) -> Result<SystemAssemblyReport, LinearError> {
        let report = self.state.do_assembly(&self.model, level, settings)?;
        self.record_assembly(report.position_solves, report.solve_calls);
        Ok(report)
    }

    /// Advance the clock once and assemble the current mechanism.
    pub fn do_step_kinematics(
        &mut self,
        step_size: f64,
        settings: SystemAssemblySettings,
    ) -> Result<KinematicsReport, LinearError> {
        let report = self
            .state
            .do_step_kinematics(&self.model, step_size, settings)?;
        self.step_size = report.last_step;
        self.record_assembly(report.position_solves, report.solve_calls);
        Ok(report)
    }

    /// Assemble at each kinematic substep. A no-op request preserves the
    /// previous work counters, predictor history and HHT factorization.
    pub fn do_frame_kinematics(
        &mut self,
        frame_time: f64,
        step_size: f64,
        settings: SystemAssemblySettings,
    ) -> Result<KinematicsReport, LinearError> {
        let report =
            self.state
                .do_frame_kinematics(&self.model, frame_time, step_size, settings)?;
        self.step_size = report.last_step;
        if report.steps > 0 {
            self.record_assembly(report.position_solves, report.solve_calls);
        }
        Ok(report)
    }

    fn record_assembly(&mut self, position_solves: usize, solve_calls: u64) {
        self.force_setup();
        let counts = HhtCounts {
            iterations: position_solves as u64,
            setup_calls: solve_calls,
            solve_calls,
        };
        self.record_work(self.model, counts, 0, None);
    }

    /// Return acceleration bias for all ten bilateral rows.
    pub fn constraint_bias(
        &self,
        interval: f64,
        look_ahead: bool,
    ) -> Result<[f64; 10], LinearError> {
        self.state
            .constraint_bias(&self.model, interval, look_ahead)
    }

    /// One explicit step using direct acceleration constraints or a
    /// penalty spring with diagonal mass. Preserve the last loaded rows
    /// across intervals for ChLinkLock penalty forces.
    pub fn step_explicit(
        &mut self,
        dt: f64,
        stiffness: f64,
        stepper: ExplicitStepper,
    ) -> Result<ExplicitReport, LinearError> {
        if !stiffness.is_finite() || stiffness < 0. {
            return Err(LinearError::InvalidInput);
        }
        let mut model = self.model;
        model.slider.stiffness = stiffness;
        let mut loaded = self.explicit_rows;
        let report = self
            .state
            .explicit_trial(&model, dt, stepper, false, &mut loaded)?;
        self.force_setup();
        let counts = HhtCounts {
            iterations: 0,
            setup_calls: report.solve_calls,
            solve_calls: report.solve_calls,
        };
        self.record_dynamics(dt, model, counts, 0, None);
        self.explicit_rows = loaded;
        Ok(report)
    }

    /// Predict with the inner explicit method then project the velocity
    /// using the ten bilateral rows at the predicted configuration.
    pub fn step_projected(
        &mut self,
        dt: f64,
        stiffness: f64,
        stepper: ExplicitStepper,
        projection: Projection,
    ) -> Result<ProjectedReport, LinearError> {
        if !stiffness.is_finite() || stiffness < 0. {
            return Err(LinearError::InvalidInput);
        }
        let mut model = self.model;
        model.slider.stiffness = stiffness;
        let mut loaded = self.explicit_rows;
        let report = self
            .state
            .projected_trial(&model, dt, stepper, projection, &mut loaded)?;
        self.force_setup();
        let counts = HhtCounts {
            iterations: report.iterations as u64,
            setup_calls: report.solve_calls,
            solve_calls: report.solve_calls,
        };
        self.record_dynamics(dt, model, counts, 0, None);
        self.explicit_rows = loaded;
        Ok(report)
    }

    /// Perform a fixed implicit velocity step. Each correction uses fresh
    /// Jacobian rows regardless of the separately configured HHT policy.
    pub fn step_implicit(
        &mut self,
        dt: f64,
        stiffness: f64,
        method: ImplicitMethod,
        settings: ImplicitSettings,
    ) -> Result<ImplicitReport<10>, LinearError> {
        if !stiffness.is_finite() || stiffness < 0. {
            return Err(LinearError::InvalidInput);
        }
        let mut model = self.model;
        model.slider.stiffness = stiffness;
        let report = self.state.step_implicit(&model, dt, method, settings)?;
        self.force_setup();
        self.record_dynamics(dt, model, report.counts, u64::from(report.terminated), None);
        Ok(report)
    }

    /// Advance one fixed Newmark step with the current Jacobian policy.
    pub fn step_newmark(
        &mut self,
        dt: f64,
        stiffness: f64,
        settings: NewmarkSettings,
    ) -> Result<NewmarkReport, LinearError> {
        if !stiffness.is_finite() || stiffness < 0. {
            return Err(LinearError::InvalidInput);
        }
        let mut model = self.model;
        model.slider.stiffness = stiffness;
        let report = self
            .state
            .step_newmark(&model, dt, settings, self.solver.update)?;
        self.force_setup();
        self.record_dynamics(dt, model, report.counts, u64::from(report.terminated), None);
        Ok(report)
    }

    fn controlled(
        &mut self,
        dt: f64,
        stiffness: f64,
        settings: AdaptiveHht,
        control: &mut StepControl,
        policy: Option<StepPolicy>,
    ) -> Result<ControlledStep<12, 10>, LinearError> {
        if !stiffness.is_finite() || stiffness < 0. {
            return Err(LinearError::InvalidInput);
        }
        let mut model = self.model;
        model.slider.stiffness = stiffness;
        // Trial work, including replacement factorizations, is private
        // until the full interval succeeds.
        let mut solver = self.solver.clone();
        solver.setups = 0;
        let trace = self
            .state
            .controlled(&model, dt, settings, control, &mut solver, policy)?;
        let iterations = trace.report.iterations as u64;
        let setup_calls = solver.setups;
        self.solver = solver;
        let counts = HhtCounts {
            iterations,
            setup_calls,
            solve_calls: iterations,
        };
        self.record_dynamics(
            dt,
            model,
            counts,
            trace.report.terminated as u64,
            Some(trace.convergence),
        );
        Ok(trace)
    }

    fn record_dynamics(
        &mut self,
        dt: f64,
        model: AssemblyModel,
        counts: HhtCounts,
        terminated: u64,
        convergence: Option<Convergence>,
    ) {
        self.step_size = dt;
        self.num_steps = self.num_steps.saturating_add(1);
        self.record_work(model, counts, terminated, convergence);
    }

    fn record_work(
        &mut self,
        model: AssemblyModel,
        counts: HhtCounts,
        terminated: u64,
        convergence: Option<Convergence>,
    ) {
        self.last = counts;
        self.terminated = self.terminated.saturating_add(terminated);
        self.total.iterations = self.total.iterations.saturating_add(counts.iterations);
        self.total.setup_calls = self.total.setup_calls.saturating_add(counts.setup_calls);
        self.total.solve_calls = self.total.solve_calls.saturating_add(counts.solve_calls);
        self.model = model;
        self.explicit_rows = None;
        self.restored_rotations = None;
        self.convergence = convergence;
    }
}

impl Model<12, 10> for AssemblyModel {
    fn equal_state_dimensions(&self) -> bool {
        false
    }

    fn lagged_reactions(&self) -> bool {
        self.joint == SliderJoint::Lock
    }

    fn gather_acceleration(
        &self,
        scatter: &State<12, 10>,
        completed: &State<12, 10>,
        mut a: [f64; 12],
    ) -> [f64; 12] {
        // ChBody scatters q'' at the last trial orientation and reads it
        // with the final Gl matrix. In a planar rotation about Z,
        // q'' = q * (-omega²/4, 0, 0, alpha/2). The two frames differ
        // after projection or termination on the last Newton correction.
        for i in [5, 11] {
            let (s, c) = (0.5 * (completed.position[i] - scatter.position[i])).sin_cos();
            a[i] = c * a[i] + 0.5 * s * scatter.velocity[i] * scatter.velocity[i];
        }
        a
    }

    fn inertia(&self) -> [f64; 12] {
        let m = self.slider.cart_mass;
        let n = self.slider.pendulum_mass;
        [m, m, m, 1., 1., 1., n, n, n, 1., 1., self.slider.inertia]
    }

    fn forces(&self, time: f64, q: &[f64; 12], _: &[f64; 12]) -> [f64; 12] {
        let mut f = [0.; 12];
        let sample = self
            .rewound_support
            .filter(|&(start, _)| start == time)
            .map_or(time, |(_, end)| end);
        let support = self.amplitude * (1. - (self.angular_frequency * sample).cos());
        f[0] = self.slider.stiffness * (support - q[0]);
        // With a compliant guide the cart can move vertically. The
        // zero-rest-length spring still pulls towards the support in Y.
        f[1] = -self.slider.cart_mass * self.slider.gravity - self.slider.stiffness * q[1];
        f[7] = -self.slider.pendulum_mass * self.slider.gravity;
        f
    }

    fn constraints(&self, _: f64, q: &[f64; 12]) -> [Constraint<12>; 10] {
        let mut rows = [Constraint {
            value: 0.,
            jacobian: [0.; 12],
        }; 10];
        // The guide frame points along world X (a +90° Y rotation).
        // The first two rows constrain Z and Y. The next three use the
        // vector part of the relative quaternion, including the 1/2 factor.
        rows[0].value = q[2];
        rows[0].jacobian[2] = 1.;
        rows[0].jacobian[4] = q[0];
        // Evaluate the gap in the cart frame. Penalty forces can let
        // the cart rotate about the world Z axis.
        let (s, c) = q[5].sin_cos();
        rows[1].value = s * q[0] - c * q[1];
        rows[1].jacobian[0] = s;
        rows[1].jacobian[1] = -c;
        rows[1].jacobian[5] = c * q[0] + s * q[1];
        let (s, c) = (0.5 * q[5]).sin_cos();
        rows[2].value = s;
        rows[2].jacobian[5] = 0.5 * c;
        rows[3].value = -0.5 * q[4];
        rows[3].jacobian[4] = -0.5;
        rows[4].value = -0.5 * q[3];
        rows[4].jacobian[3] = -0.5;

        // Express the pivot gap in the pendulum frame. The angular
        // Jacobian uses the current distance to the cart, not the nominal
        // arm length, as the Newton predictor can be off the joint.
        let (sin, cos) = q[11].sin_cos();
        let dx = q[0] - q[6];
        let dy = q[1] - q[7];
        let rx = cos * dx + sin * dy;
        let ry = -sin * dx + cos * dy;
        rows[5].value = rx + self.slider.arm;
        rows[5].jacobian[0] = cos;
        rows[5].jacobian[1] = sin;
        rows[5].jacobian[6] = -cos;
        rows[5].jacobian[7] = -sin;
        rows[5].jacobian[11] = ry;
        rows[6].value = ry;
        rows[6].jacobian[0] = -sin;
        rows[6].jacobian[1] = cos;
        rows[6].jacobian[6] = sin;
        rows[6].jacobian[7] = -cos;
        rows[6].jacobian[11] = -rx;
        rows[7].value = q[2] - q[8];
        rows[7].jacobian[2] = 1.;
        rows[7].jacobian[8] = -1.;
        rows[7].jacobian[9] = -ry;
        rows[7].jacobian[10] = rx;

        let (s, c) = (0.5 * (q[5] - q[11])).sin_cos();
        rows[8].jacobian[3] = 0.5 * c;
        rows[8].jacobian[4] = -0.5 * s;
        rows[8].jacobian[9] = -0.5 * c;
        rows[8].jacobian[10] = -0.5 * s;
        rows[9].jacobian[3] = 0.5 * s;
        rows[9].jacobian[4] = 0.5 * c;
        rows[9].jacobian[9] = 0.5 * s;
        rows[9].jacobian[10] = -0.5 * c;
        rows
    }
}

impl SystemAssemblyModel<12, 10> for AssemblyModel {
    fn variable_blocks(&self) -> &[(usize, usize)] {
        &[(6, 3), (6, 3)]
    }
    fn model_size(&self, time: f64, q: &[f64; 12]) -> f64 {
        let support = self.amplitude * (1. - (self.angular_frequency * time).cos());
        super::system_assembly::slider_size(
            [q[0], q[1]],
            [q[6], q[7]],
            q[11],
            self.slider.arm,
            support,
        )
    }
}
