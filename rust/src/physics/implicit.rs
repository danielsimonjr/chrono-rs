//! The implicit ChTimestepper types on the rigid world: EULER_IMPLICIT, EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL,
//! TRAPEZOIDAL_LINEARIZED, NEWMARK and HHT. [RigidWorld] is the ChIntegrableIIorder view of a [System] that the
//! dynamic [Timestepper] advances; the settings and the step size of the stepper stay in the system between steps,
//! as the timestepper object of a ChSystem does.
use super::{applied::Applied, ConstraintRow, Error, System};
use crate::{
    joints::{AnchorReaction, Joint, MotionImposedLink, Rotation, Solver},
    links::TorsionCurve,
    loads::{LinkLoad, LoadFunction, Modulation},
    math::Vec3,
    solver::Constraint,
};
use crate::{
    linear::LinearError,
    timestepper::{
        Correction, ImplicitControls, Integrable, StateLayout, StepError, Timestepper,
        TimestepperKind, Type,
    },
};
use std::cell::Cell;

/// The timestepper object of a ChSystem for an implicit type: its kind with the parameters of the C++ class, the
/// Newton and step size settings, and the internal step size and success count of HHT (ChTimestepperHHT::h and
/// num_successful_steps).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImplicitStepper {
    pub kind: TimestepperKind,
    pub controls: ImplicitControls,
    /// ChTimestepper::SetVerbose: the next steps write the report of each Newton iteration to
    /// [System::implicit_log].
    pub verbose: bool,
    h: f64,
    successes: usize,
    step: [usize; 3],
    total: [usize; 3],
    terminated: usize,
}

impl ImplicitStepper {
    /// The object that ChSystem::SetTimestepperType makes for `kind` (ChSystem.cpp:485-510): the C++ defaults
    /// (HHT alpha -0.2, Newmark gamma 0.6 and beta 0.3), with at most 4 Newton iterations for EULER_IMPLICIT,
    /// TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED and HHT. None for the other types.
    pub fn for_type(kind: Type) -> Option<Self> {
        let (kind, limited) = match kind {
            Type::EulerImplicit => (TimestepperKind::EulerImplicit, true),
            Type::EulerImplicitProjected => (TimestepperKind::EulerImplicitProjected, false),
            Type::Trapezoidal => (TimestepperKind::Trapezoidal, true),
            Type::TrapezoidalLinearized => (TimestepperKind::TrapezoidalLinearized, true),
            Type::Newmark => (
                TimestepperKind::Newmark {
                    gamma: 0.6,
                    beta: 0.3,
                },
                false,
            ),
            Type::Hht => (TimestepperKind::Hht { alpha: -0.2 }, true),
            _ => return None,
        };
        Some(Self::new(kind, limited))
    }

    fn new(kind: TimestepperKind, limited: bool) -> Self {
        let mut controls = ImplicitControls::default();
        if limited {
            controls.max_iterations = 4;
        }
        Self {
            kind,
            controls,
            verbose: false,
            h: 1e6,
            successes: 0,
            step: [0; 3],
            total: [0; 3],
            terminated: 0,
        }
    }

    /// GetNumStepIterations, GetNumStepSetupCalls and GetNumStepSolveCalls: the counts of the last step.
    pub fn step_counts(&self) -> [usize; 3] {
        self.step
    }

    /// GetNumIterations, GetNumSetupCalls and GetNumSolveCalls: the counts since the type was set.
    pub fn total_counts(&self) -> [usize; 3] {
        self.total
    }

    /// GetNumTerminated: the Newton solves since the type was set that ended at the iteration limit.
    pub fn num_terminated(&self) -> usize {
        self.terminated
    }
}

impl ImplicitStepper {
    /// The checkpoint record: the parameters of the kind, the settings, the verbose flag, the internal step size
    /// and success count of HHT and the counts.
    pub(super) fn write(&self, w: &mut crate::archive::Writer) -> Option<()> {
        let (first, second) = match self.kind {
            TimestepperKind::Hht { alpha } => (alpha, 0.),
            TimestepperKind::Newmark { gamma, beta } => (gamma, beta),
            _ => (0., 0.),
        };
        let c = &self.controls;
        for v in [
            first,
            second,
            c.relative_tolerance,
            c.state_tolerance,
            c.multiplier_tolerance,
            c.min_step,
        ] {
            w.f64(v)?;
        }
        for v in [c.increase_factor, c.decrease_factor, self.h] {
            w.f64(v)?;
        }
        let jacobian = JACOBIAN_UPDATES
            .iter()
            .position(|&j| j == c.jacobian_update)?;
        w.u8(jacobian as u8)?;
        for v in [c.accept_terminated, c.step_control, self.verbose] {
            w.bool(v)?;
        }
        let counts = [
            c.max_iterations,
            c.max_iterations_success,
            c.successful_steps,
            c.max_trials,
            self.successes,
        ];
        for v in counts.into_iter().chain(self.step).chain(self.total) {
            w.usize(v)?;
        }
        w.usize(self.terminated)
    }

    /// Read the record of [Self::write] for the stepper of type `kind`. None for settings that
    /// [System::set_implicit_stepper] refuses or an internal step size that is not finite and positive.
    pub(super) fn read(r: &mut crate::archive::Reader, kind: Type) -> Option<Self> {
        let mut stepper = Self::for_type(kind)?;
        let mut f = [0.; 9];
        for v in &mut f {
            *v = r.f64()?;
        }
        let jacobian = *JACOBIAN_UPDATES.get(usize::from(r.u8()?))?;
        let flags = [r.bool()?, r.bool()?, r.bool()?];
        let mut n = [0; 11];
        for v in &mut n {
            *v = r.usize()?;
        }
        let terminated = r.usize()?;
        let kind = match stepper.kind {
            TimestepperKind::Hht { .. } => TimestepperKind::Hht { alpha: f[0] },
            TimestepperKind::Newmark { .. } => TimestepperKind::Newmark {
                gamma: f[0],
                beta: f[1],
            },
            other => other,
        };
        let controls = ImplicitControls {
            max_iterations: n[0],
            relative_tolerance: f[2],
            state_tolerance: f[3],
            multiplier_tolerance: f[4],
            jacobian_update: jacobian,
            accept_terminated: flags[0],
            step_control: flags[1],
            min_step: f[5],
            max_iterations_success: n[1],
            successful_steps: n[2],
            increase_factor: f[6],
            decrease_factor: f[7],
            max_trials: n[3],
        };
        let mut probe = System {
            implicit: Some(stepper),
            ..System::default()
        };
        probe.set_implicit_stepper(kind, controls).ok()?;
        if !(f[8].is_finite() && f[8] > 0.) {
            return None;
        }
        stepper = probe.implicit?;
        stepper.verbose = flags[2];
        stepper.h = f[8];
        stepper.successes = n[4];
        stepper.step = [n[5], n[6], n[7]];
        stepper.total = [n[8], n[9], n[10]];
        stepper.terminated = terminated;
        Some(stepper)
    }
}

/// The JacobianUpdate values of ChTimestepperImplicit in the order of their C++ declaration.
pub(crate) const JACOBIAN_UPDATES: [crate::constrained_hht::JacobianUpdate; 4] = {
    use crate::constrained_hht::JacobianUpdate as J;
    [J::EveryIteration, J::EveryStep, J::Never, J::Automatic]
};

/// Largest number of correction solves in one step of an implicit type. C++ has no bound: HHT keeps its internal step
/// size between steps and grows it only when twice the size exceeds the size plus the smallest step
/// (ChTimestepperImplicit.cpp:149-153), so with the default settings a step of 1e-10 s followed by a step of 1 s asks
/// for 1e10 substeps. The size grows at most once in each step, so a step takes at least `dt / h` substeps of the
/// size `h` that the last step left; this bound fails a step that needs more than about 50 000 of them, where the C++
/// stepper goes on.
pub const MAX_STEP_SOLVES: usize = 100_000;

/// Extra mechanics admitted by the YAML builder after checking the model and solver selection.
#[derive(PartialEq, Eq)]
enum Scope {
    Rods,
    Yaml {
        lock_masks: Vec<bool>,
        warm_start: bool,
        use_qr: bool,
    },
}

/// A speed motor integrates its command in an independent unit-mass variable.
/// ChLinkMotor{Linear,Rotation}Speed gathers zero position, the target displacement
/// as velocity (aux_dt) and its rate as acceleration (aux_dtdt).
pub(crate) struct SpeedDrive {
    pub(crate) motor: usize,
    pub(crate) joint: usize,
    pub(crate) linear: bool,
    pub(crate) command: LoadFunction,
    pub(crate) state: [f64; 2],
}

/// A prescribed position and rate at a trial time. The solver borrows the
/// YAML function for the duration of one step.
pub(crate) trait PositionDrive {
    fn command_at(&self, time: f64) -> Option<crate::shaft::MotorFunction>;
}

#[derive(Default)]
pub(crate) struct YamlDrives<'a> {
    pub(crate) slots: Vec<usize>,
    pub(crate) descriptor_frames: bool,
    pub(crate) krylov: Option<crate::linear::IterativeLsOptions>,
    pub(crate) bb_diagonal: bool,
    pub(crate) linear_positions: Vec<usize>,
    pub(crate) force_guides: Vec<usize>,
    pub(crate) legacy_euler_seed_scale: Option<f64>,
    pub(crate) functions: Vec<(usize, LoadFunction)>,
    pub(crate) speeds: &'a mut [SpeedDrive],
    pub(crate) positions: &'a [(usize, &'a dyn PositionDrive)],
    pub(crate) curves: &'a [TorsionCurve],
}

// In ChLinkMotorLinearSpeed the auxiliary coordinate is a displacement.
// In ChLinkMotorRotationSpeed it turns the shadow marker. Force and torque
// motors retain the two original mate frames.
struct MotorGuide {
    link: MotionImposedLink,
    displacement: f64,
    angle: Option<f64>,
}

/// ChIntegrableIIorder of the rigid world: the bodies with quaternion positions, the rods as bilateral constraints
/// and the forces of [System::load_residual_f]. The correction matrix including any bushing blocks is factored when the
/// stepper asks for a set-up and reused otherwise, as a direct solver of ChSystem keeps its factors.
pub(super) struct RigidWorld<'a> {
    system: &'a mut System,
    layout: StateLayout,
    factors: Option<super::solve::CorrectionFactors>,
    error: Cell<Option<Error>>,
    scope: Scope,
    constraints: usize,
    // ChLinkLock's mask only receives the Jacobian on LoadConstraintJacobians.
    mask: Vec<ConstraintRow>,
    solves: usize,
    // ChLoadBodyForce and ChLoadBodyTorque retain the previous update's
    // generalized force until the first state scatter of a compiled YAML step.
    pending_loads: Vec<(usize, Vec3)>,
    drives: YamlDrives<'a>,
}

impl RigidWorld<'_> {
    fn motor_guide(&self, id: usize) -> Option<MotorGuide> {
        self.drives.krylov?;
        let speed = self.drives.speeds.iter().find(|drive| drive.joint == id);
        match self.system.joints[id] {
            Joint::MotionImposed(link) => {
                let displacement = if self.drives.force_guides.contains(&id) {
                    0.
                } else {
                    speed.filter(|d| d.linear)?.state[0]
                };
                Some(MotorGuide {
                    link,
                    displacement,
                    angle: None,
                })
            }
            Joint::RotationSpeed(link)
                if self.drives.descriptor_frames
                    && self.system.timestepper_type() == Type::EulerImplicitLinearized
                    && speed.is_some_and(|d| !d.linear) =>
            {
                let (link, angle) = link.guide();
                Some(MotorGuide {
                    link,
                    displacement: 0.,
                    angle: Some(angle),
                })
            }
            _ => None,
        }
    }

    fn new(system: &mut System, scope: Scope) -> Result<RigidWorld<'_>, Error> {
        Ok(RigidWorld {
            layout: system.state_layout()?,
            factors: None,
            error: Cell::new(None),
            constraints: system.num_constraints()?[0],
            mask: Vec::new(),
            scope,
            system,
            solves: 0,
            pending_loads: Vec::new(),
            drives: YamlDrives::default(),
        })
    }

    // ChLinkLock loads its mask at setup. A later trial scatter updates
    // the link, but the next Cq' L residual still uses these Jacobians.
    fn cache_lock_mask(&mut self, rows: &[ConstraintRow]) {
        if matches!(&self.scope, Scope::Yaml { lock_masks, .. } if !lock_masks.is_empty()) {
            self.mask = rows.to_vec();
        }
    }

    /// ChIterativeSolverLS applies the full symmetric descriptor to [Dv, -Dl].
    /// Projected Euler solves twice, first for velocity, then for displacement.
    /// Include the auxiliary speed coordinates in both Krylov spaces, since
    /// even uncoupled unit masses affect a finite iteration budget.
    fn rigid_krylov(
        &mut self,
        options: crate::linear::IterativeLsOptions,
        correction: Correction,
        dv: &mut [f64],
        lambda: &mut [f64],
    ) -> Result<(), LinearError> {
        let n = dv.len();
        let bodies = 6 * self.system.active_count();
        let mass = correction.factors[0];
        let mut diagonal = self
            .system
            .mass_diagonal(&correction.residual[..bodies], mass)
            .map_err(|_| LinearError::InvalidInput)?;
        let mut rows = self
            .system
            .load_constraint_jacobians()
            .map_err(|_| LinearError::InvalidInput)?;
        if rows.len() != lambda.len() || rows.iter().any(|row| row.unilateral) {
            return Err(LinearError::InvalidInput);
        }
        for group in rows.chunk_by_mut(|a, b| a.joint == b.joint) {
            let id = group[0].joint;
            if self.drives.descriptor_frames {
                if let Some(guide) = self.motor_guide(id) {
                    guide
                        .link
                        .guide_jacobians(self.system.bodies(), group, guide.angle);
                }
            }
        }
        if n == 0 && rows.is_empty() {
            return Ok(());
        }
        // Save public indices before permuting the private descriptor.
        if self.system.timestepper_type() == Type::EulerImplicit {
            self.cache_lock_mask(&rows);
        }
        diagonal.resize(n, mass);
        diagonal.resize(n + rows.len(), 0.);

        let mut rhs = correction.residual.to_vec();
        rhs.extend(correction.constraints.iter().map(|v| -v));
        // ChIterativeSolverLS::Setup reads [Dv, -Dl] from the descriptor.
        // Linearized Euler supplies the current velocity (including auxiliary
        // coordinates) and the previous reaction scaled to an impulse.
        let mut guess = options.warm_start.then(|| {
            let mut initial = dv.to_vec();
            initial.extend(lambda.iter().map(|l| -l));
            initial
        });
        let slots = &self.drives.slots;
        if !slots.is_empty() {
            let pack = |x: &mut [f64]| {
                let saved = x[..bodies].to_vec();
                for (&slot, block) in slots.iter().zip(saved.as_chunks::<6>().0) {
                    x[6 * slot..6 * slot + 6].copy_from_slice(block);
                }
            };
            pack(&mut rhs);
            pack(&mut diagonal);
            if let Some(initial) = &mut guess {
                pack(initial);
            }
            for row in &mut rows {
                for (index, _) in &mut row.jacobian {
                    *index = 6 * slots[*index / 6] + *index % 6;
                }
            }
        }
        let inv = crate::linear::inverse_diagonal(&diagonal, options.precondition);
        let mut apply = |x: &[f64], y: &mut [f64]| {
            for i in 0..n {
                y[i] = diagonal[i] * x[i];
            }
            for (i, row) in rows.iter().enumerate() {
                y[n + i] = if options.warm_start
                    && options.method == crate::linear::IterativeLsMethod::Gmres
                {
                    // ChConstraintTwoBodies accumulates one fixed-size Eigen
                    // product per active body. Each six-entry block reduces
                    // the even and odd lanes separately before adding them.
                    let (blocks, tail) = row.jacobian.as_chunks::<6>();
                    debug_assert!(tail.is_empty());
                    blocks
                        .iter()
                        .map(|block| {
                            let p = |k: usize| block[k].1 * x[block[k].0];
                            p(0) + (p(2) + p(4)) + (p(1) + (p(3) + p(5)))
                        })
                        .sum()
                } else {
                    row.product(x)
                };
                for &(column, value) in &row.jacobian {
                    y[column] += value * x[n + i];
                }
            }
            Ok(())
        };
        // ChSystem::StateSolveCorrection scatters the last finite iterate even
        // at the budget limit. Never replace it with a direct correction.
        let (solution, _) = options.solve_operator(&mut apply, &rhs, &inv, guess.as_deref())?;
        dv.copy_from_slice(&solution[..n]);
        for (&slot, block) in slots.iter().zip(dv.as_chunks_mut::<6>().0) {
            block.copy_from_slice(&solution[6 * slot..6 * slot + 6]);
        }
        for (value, minus_lambda) in lambda.iter_mut().zip(&solution[n..]) {
            *value = -minus_lambda;
        }
        Ok(())
    }

    fn record<T: Default>(&self, result: Result<T, Error>) -> T {
        result.unwrap_or_else(|e| {
            self.error.set(self.error.get().or(Some(e)));
            T::default()
        })
    }
}

impl Integrable for RigidWorld<'_> {
    fn num_positions(&self) -> usize {
        7 * self.system.active_count() + self.drives.speeds.len()
    }
    fn num_velocities(&self) -> usize {
        6 * self.system.active_count() + self.drives.speeds.len()
    }
    fn num_constraints(&self) -> usize {
        self.constraints
    }
    fn state_gather(&self, x: &mut [f64], v: &mut [f64]) -> f64 {
        let (x, aux_x) = x.split_at_mut(7 * self.system.active_count());
        let (v, aux_v) = v.split_at_mut(6 * self.system.active_count());
        aux_x.fill(0.);
        for (slot, drive) in aux_v.iter_mut().zip(self.drives.speeds.iter()) {
            *slot = drive.state[0];
        }
        match self.system.state_gather() {
            Ok(state) if state.x.len() == x.len() && state.v.len() == v.len() => {
                x.copy_from_slice(&state.x);
                v.copy_from_slice(&state.v);
                if self.drives.descriptor_frames {
                    for (body, chunk) in self
                        .system
                        .bodies()
                        .iter()
                        .filter(|b| b.is_active())
                        .zip(v.as_chunks_mut::<6>().0)
                    {
                        if let Some((q, rate)) = body.rotation_state() {
                            let w = crate::mbd_matrix::gl_times_q(q, rate);
                            chunk[3..].copy_from_slice(&[w.x, w.y, w.z]);
                        }
                    }
                }
                state.time
            }
            // An invalid body fails the first solve: the scatter of zeros is refused.
            _ => self.system.time,
        }
    }
    fn state_scatter(&mut self, x: &[f64], v: &[f64], time: f64, _full: bool) {
        for (id, vector) in self.pending_loads.drain(..) {
            self.system.loads[id].vector = vector;
        }
        // The velocity solve of projected Euler can see the previous target
        // and the new rate. At scatter, publish both current values for the
        // position correction. A setpoint stays fixed across trial times.
        for &(id, drive) in self.drives.positions {
            let Some(command) = drive.command_at(time) else {
                self.error.set(Some(Error::ConstraintFailure));
                return;
            };
            let Some([value, rate]) = command.sample(time) else {
                self.error.set(Some(Error::ConstraintFailure));
                return;
            };
            let joint = &mut self.system.joints[id];
            let ok = match joint {
                Joint::MotionImposed(_) => joint.set_z_position(command),
                _ => joint.set_rotation_angle(value, rate),
            };
            if !ok {
                self.error.set(Some(Error::ConstraintFailure));
                return;
            }
        }
        for (id, function) in &self.drives.functions {
            let Some(value) = function.value(time) else {
                self.record(Err::<(), _>(Error::ConstraintFailure));
                return;
            };
            match self.system.link_loads.get_mut(*id) {
                Some(
                    LinkLoad::MotorTorque { modulation, .. }
                    | LinkLoad::MotorForce { modulation, .. },
                ) => {
                    *modulation = Modulation::Constant(value);
                }
                _ => {
                    self.record(Err::<(), _>(Error::InvalidBody));
                    return;
                }
            }
        }
        let x = &x[..7 * self.system.active_count()];
        let (v, aux) = v.split_at(6 * self.system.active_count());
        for (&value, drive) in aux.iter().zip(self.drives.speeds.iter_mut()) {
            drive.state[0] = value;
            let Some(speed) = drive.command.value(time) else {
                self.error.set(Some(Error::ConstraintFailure));
                return;
            };
            // Only the instantaneous value and derivative enter the two
            // constraint terms. The next scatter supplies a fresh pair.
            let joint = &mut self.system.joints[drive.joint];
            let ok = if drive.linear {
                joint.set_z_position(crate::shaft::MotorFunction::Ramp {
                    intercept: value - speed * time,
                    slope: speed,
                })
            } else {
                joint.set_rotation_angle(value, speed)
            };
            if !ok {
                self.error.set(Some(Error::ConstraintFailure));
                return;
            }
        }
        let result = self.system.state_scatter(x, v, time);
        if result.is_ok() && self.drives.descriptor_frames {
            for ((b, pos), vel) in self
                .system
                .bodies
                .iter_mut()
                .filter(|b| b.is_active())
                .zip(x.as_chunks::<7>().0)
                .zip(v.as_chunks::<6>().0)
            {
                use crate::math::Quat;
                let q = Quat::new(pos[3], pos[4], pos[5], pos[6]);
                let rate = crate::joints::lock::cross_q(
                    q,
                    Quat::new(0., vel[3] * 0.5, vel[4] * 0.5, vel[5] * 0.5),
                );
                b.rotation_state = Some((q, Some(rate)));
                b.angular_velocity = crate::mbd_matrix::gw(q) * rate;
            }
        }
        // ChLinkRSDA::Update samples at every scattered trial state. The
        // link commits its turn count only after a successful outer step.
        let result = result.and_then(|()| {
            self.system
                .sample_torsion_curves(self.drives.curves)
                .ok_or(Error::InvalidSpring)
        });
        self.record(result);
    }
    fn state_gather_acceleration(&self, a: &mut [f64]) {
        let (a, aux) = a.split_at_mut(6 * self.system.active_count());
        for (slot, drive) in aux.iter_mut().zip(self.drives.speeds.iter()) {
            *slot = drive.state[1];
        }
        if let Ok(acc) = self.system.state_gather_acceleration() {
            if acc.len() == a.len() {
                a.copy_from_slice(&acc);
            }
        }
    }
    fn state_scatter_acceleration(&mut self, a: &[f64]) {
        let (a, aux) = a.split_at(6 * self.system.active_count());
        for (&value, drive) in aux.iter().zip(self.drives.speeds.iter_mut()) {
            drive.state[1] = value;
        }
        let result = self.system.state_scatter_acceleration(a);
        self.record(result);
    }
    fn load_residual_f(&self, r: &mut [f64], c: f64) {
        let (r, aux) = r.split_at_mut(6 * self.system.active_count());
        for (slot, drive) in aux.iter_mut().zip(self.drives.speeds.iter()) {
            let command = drive
                .command
                .value(self.system.time())
                .ok_or(Error::ConstraintFailure);
            *slot += c * self.record(command);
        }
        self.record(self.system.force_residual(
            r,
            c,
            self.scope != Scope::Rods,
            self.drives.descriptor_frames,
        ));
    }
    fn load_residual_mv(&self, r: &mut [f64], w: &[f64], c: f64) {
        let n = 6 * self.system.active_count();
        for (slot, value) in r[n..].iter_mut().zip(&w[n..]) {
            *slot += c * value;
        }
        self.record(self.system.load_residual_mv(&mut r[..n], &w[..n], c));
    }
    fn state_solve_correction(
        &mut self,
        system: Correction,
        dv: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        if self.error.get().is_some() {
            return Err(LinearError::NumericalBreakdown);
        }
        self.solves += 1;
        if self.solves > MAX_STEP_SOLVES {
            self.error.set(Some(Error::InvalidStep));
            return Err(LinearError::InvalidInput);
        }
        if let Some(options) = self.drives.krylov {
            return self.rigid_krylov(options, system, dv, l);
        }
        let psor = self.system.joint_solver == Solver::ChronoPsor;
        let mut c_a = system.factors[0];
        if psor && self.system.compiled_quirks.psor_mass_factor {
            c_a = 1.;
        }
        // The auxiliary variable has no Jacobian columns. Solve the
        // diagonal block separately, retaining its residual in Newton's tests.
        let n = 6 * self.system.active_count();
        let (dv, aux) = dv.split_at_mut(n);
        let (residual, motor_residual) = system.residual.split_at(n);
        for (slot, value) in aux.iter_mut().zip(motor_residual) {
            *slot = value / c_a;
        }
        let system = Correction { residual, ..system };
        // ChIterativeSolverVI::SolveRequiresMatrix is true, even for modified Newton.
        let apgd = self.system.joint_solver == Solver::Apgd;
        let bb = self.system.joint_solver == Solver::ChronoBb;
        let sweep = (psor || apgd || bb) && self.scope != Scope::Rods;
        if system.setup || self.factors.is_none() || sweep {
            let prepare = || -> Result<_, Error> {
                let diagonal = self.system.mass_diagonal(system.residual, c_a)?;
                let rows = self.system.load_constraint_jacobians()?;
                if rows.len() != l.len() || rows.iter().any(|row| row.unilateral) {
                    return Err(Error::ConstraintFailure);
                }
                Ok((diagonal, rows))
            };
            let (diagonal, rows) = prepare().map_err(|e| {
                self.error.set(Some(e));
                LinearError::InvalidInput
            })?;
            self.cache_lock_mask(&rows);
            if sweep {
                let inv: Vec<_> = diagonal.iter().map(|m| 1. / m).collect();
                let free: Vec<_> = system
                    .residual
                    .iter()
                    .zip(&inv)
                    .map(|(f, m)| f * m)
                    .collect();
                let warm_start = matches!(
                    self.scope,
                    Scope::Yaml {
                        warm_start: true,
                        ..
                    }
                );
                let mut constraints = Vec::with_capacity(rows.len());
                let mut flipped = Vec::new();
                let mut rows = rows;
                for group in rows.chunk_by_mut(|a, b| a.joint == b.joint) {
                    for (index, row) in group.iter_mut().enumerate() {
                        let k = constraints.len();
                        let mut bias = system.constraints[k];
                        let mut guess = l[k];
                        // APGD estimates its initial step using the all-ones vector.
                        // Use ChLinkUniversal's B-A point rows for this solve, then
                        // return the multipliers to the system's internal A-B convention.
                        if apgd && self.system.joints[row.joint].output_row_sign(index) < 0. {
                            for (_, coefficient) in &mut row.jacobian {
                                *coefficient = -*coefficient;
                            }
                            bias = -bias;
                            guess = -guess;
                            flipped.push(k);
                        }
                        let mut constraint =
                            Constraint::bilateral(std::mem::take(&mut row.jacobian), bias);
                        if warm_start {
                            // Only the archived Euler PSOR histories scale Dl in place by 1/dt.
                            constraint.lambda = self
                                .drives
                                .legacy_euler_seed_scale
                                .map_or(guess, |scale| guess * scale);
                        }
                        constraints.push(constraint);
                    }
                }
                let velocity = if apgd {
                    let mut solver = self.system.apgd_settings();
                    solver.warm_start = warm_start;
                    solver
                        .solve_rigid::<false>(&inv, &free, &mut constraints, l.len(), &[])
                        .map(|result| result.velocity)
                } else if bb {
                    let budget = self.system.bb_contact_settings().max_iterations;
                    crate::joints::chrono_bb(
                        (budget, self.drives.bb_diagonal, warm_start),
                        &inv,
                        &free,
                        &mut constraints,
                        l.len(),
                        &[],
                    )
                    .map(|result| result.velocity)
                } else {
                    let mut solver = self.system.chrono_psor_settings();
                    solver.warm_start = warm_start;
                    solver
                        .solve(&inv, &free, &mut constraints)
                        .map(|result| result.velocity)
                }
                .map_err(|_| LinearError::NumericalBreakdown)?;
                dv.copy_from_slice(&velocity);
                for (value, row) in l.iter_mut().zip(constraints) {
                    *value = row.lambda;
                }
                for k in flipped {
                    l[k] = -l[k];
                }
                return Ok(());
            }
            let qr = matches!(self.scope, Scope::Yaml { use_qr: true, .. });
            let [_, c_v, c_x] = system.factors;
            self.factors = Some(
                self.system
                    .factor_correction(diagonal, &rows, [c_v, c_x], qr)
                    .map_err(|e| {
                        self.error.set(Some(e));
                        LinearError::RankDeficient
                    })?,
            );
        }
        let factors = self.factors.as_ref().ok_or(LinearError::RankDeficient)?;
        let (step, lambda) = System::solve_correction(factors, system.residual, system.constraints)
            .map_err(|_| LinearError::RankDeficient)?;
        if step.len() != dv.len() || lambda.len() != l.len() {
            return Err(LinearError::InvalidInput);
        }
        dv.copy_from_slice(&step);
        l.copy_from_slice(&lambda);
        Ok(())
    }
    fn state_gather_reactions(&self, l: &mut [f64]) {
        if let Ok(lambda) = self.system.state_gather_reactions() {
            if lambda.len() == l.len() {
                l.copy_from_slice(&lambda);
            }
        }
    }
    fn state_scatter_reactions(&mut self, l: &[f64]) {
        let result = self.system.state_scatter_reactions(l);
        self.record(result);
    }
    fn state_increment_x(&self, x_new: &mut [f64], x: &[f64], dx: &[f64]) {
        let (x_new, aux) = x_new.split_at_mut(7 * self.system.active_count());
        let (x, aux_x) = x.split_at(x_new.len());
        let (dx, aux_dx) = dx.split_at(6 * self.system.active_count());
        for ((slot, p), delta) in aux.iter_mut().zip(aux_x).zip(aux_dx) {
            *slot = p + delta;
        }
        // A prescribed angle constrains the quaternion residual. At small
        // adaptive steps HHT scales it by 1/(beta*h²), so even one ulp in
        // a trial rotation can change the reaction. Use the same portable
        // half-angle evaluation for all bodies in that coupled system.
        let angular =
            self.drives.positions.iter().any(|&(id, _)| {
                matches!(self.system.joints.get(id), Some(Joint::RotationSpeed(_)))
            });
        let next = if angular {
            self.layout.increment_with(x, dx, crate::math::turn_sin_cos)
        } else {
            self.layout.increment(x, dx)
        };
        if let Ok(next) = next {
            if next.len() == x_new.len() {
                x_new.copy_from_slice(&next);
                if self.drives.descriptor_frames {
                    for ((out, old), delta) in x_new
                        .as_chunks_mut::<7>()
                        .0
                        .iter_mut()
                        .zip(x.as_chunks::<7>().0)
                        .zip(dx.as_chunks::<6>().0)
                    {
                        let q = crate::math::Quat::new(old[3], old[4], old[5], old[6]);
                        let dq = crate::rotation_spline::from_rot_vec(Vec3::new(
                            delta[3], delta[4], delta[5],
                        ));
                        out[3..].copy_from_slice(&crate::joints::lock::cross_q(q, dq).components());
                    }
                }
            }
        }
    }
    fn load_constraint_jacobians(&mut self) {
        // ChTimestepperHHT::PrepareStep loads the lock masks at the accepted
        // state. The first trial scatter updates the link but leaves its
        // constraint mask untouched until StateSolveCorrection.
        if matches!(&self.scope, Scope::Yaml { lock_masks, .. } if !lock_masks.is_empty()) {
            self.mask = self.record(self.system.load_constraint_jacobians());
        }
    }
    fn load_residual_cql(&self, r: &mut [f64], l: &[f64], c: f64) {
        let r = &mut r[..6 * self.system.active_count()];
        let lock_masks = match &self.scope {
            Scope::Yaml { lock_masks, .. } if !self.mask.is_empty() => lock_masks,
            _ => {
                self.record(self.system.load_residual_cql(r, l, c));
                return;
            }
        };
        // ChLinkLock.cpp:956,1583 uses the mask from the previous setup for Cq' L.
        // ChLinkMotor updates its rows with the state, including on a modified Newton step.
        self.record(
            self.system
                .load_constraint_jacobians()
                .and_then(|mut rows| {
                    for (row, cached) in rows.iter_mut().zip(&self.mask) {
                        if lock_masks[row.joint] {
                            row.clone_from(cached);
                        }
                    }
                    self.system.add_cql(r, l, c, &rows)
                }),
        );
    }
    fn load_constraint_c(&self, qc: &mut [f64], c: f64, _c_vel: f64, clamp: Option<f64>) {
        self.record(self.system.load_constraint_c_with(qc, c, clamp, |rows| {
            // HHT scales the displacement by 1 / (beta * h²). Use the
            // C++ link's marker arithmetic before scaling or clamping.
            // A tiny lock gap matters to BiCGSTAB. With diagonal scaling
            // an exactly zero constraint RHS can leave its first update
            // orthogonal to the entire body block.
            let raw_locks = self.system.timestepper_type() == Type::EulerImplicitLinearized
                && self.drives.descriptor_frames;
            let locks = match &self.scope {
                Scope::Yaml { lock_masks, .. } if raw_locks || !self.mask.is_empty() => {
                    lock_masks.as_slice()
                }
                _ => &[],
            };
            let guides = self.drives.krylov.is_some()
                && (!self.drives.speeds.is_empty() || !self.drives.force_guides.is_empty());
            if !guides && locks.is_empty() && self.drives.linear_positions.is_empty() {
                return;
            }
            for group in rows.chunk_by_mut(|a, b| a.joint == b.joint) {
                let id = group[0].joint;
                if let Some(guide) = self.motor_guide(id) {
                    let gaps = guide.link.guide_gaps(
                        self.system.bodies(),
                        guide.displacement,
                        guide.angle,
                    );
                    for (row, gap) in group.iter_mut().zip(gaps) {
                        row.gap = gap;
                    }
                    continue;
                }
                if let Joint::MotionImposed(link) = &self.system.joints[id] {
                    let motor_time = if self.drives.linear_positions.contains(&id) {
                        Some(self.system.time())
                    } else if !locks.is_empty() && locks[id] {
                        None
                    } else {
                        continue;
                    };
                    let gaps = link.marker_gaps(self.system.bodies(), motor_time, raw_locks);
                    for (row, gap) in group.iter_mut().zip(gaps) {
                        row.gap = gap;
                    }
                }
            }
        }));
    }
    fn load_constraint_ct(&self, qc: &mut [f64], c: f64, _c_vel: f64) {
        self.record(self.system.load_constraint_ct(qc, c));
    }
    fn load_constraint_cqv(&self, qc: &mut [f64], w: &[f64], c: f64) {
        let w = &w[..6 * self.system.active_count()];
        self.record(self.system.load_constraint_cqv(qc, w, c));
    }
}

impl System {
    /// `ChSystem::GetTimestepper` for an implicit type: the stepper object of [Self::set_timestepper_type]. None for
    /// the default EULER_IMPLICIT_LINEARIZED and the explicit types.
    pub fn implicit_stepper(&self) -> Option<&ImplicitStepper> {
        self.implicit.as_ref()
    }

    /// The report of the Newton iterations of the last step of an implicit type, with [ImplicitStepper::verbose]:
    /// the lines that a verbose C++ timestepper prints. Empty otherwise.
    pub fn implicit_log(&self) -> &str {
        &self.implicit_log
    }

    /// Change the settings of the implicit stepper (ChTimestepperImplicit::SetMaxIters, SetRelTolerance,
    /// SetAbsTolerances, SetStepControl and the others; ChTimestepperHHT::SetAlpha and ChTimestepperNewmark::
    /// SetGammaBeta through the parameters of `kind`). Refused with [Error::InvalidStep] and nothing changed when
    /// the system has no implicit type, when `kind` names another type, or when a setting is out of its range.
    pub fn set_implicit_stepper(
        &mut self,
        kind: TimestepperKind,
        controls: ImplicitControls,
    ) -> Result<(), Error> {
        let stepper = self.implicit.as_mut().ok_or(Error::InvalidStep)?;
        if std::mem::discriminant(&kind) != std::mem::discriminant(&stepper.kind) {
            return Err(Error::InvalidStep);
        }
        // Timestepper::new and set_controls validate the parameters of the kind and the settings.
        let mut empty = System::default();
        let probe = RigidWorld::new(&mut empty, Scope::Rods)?;
        Timestepper::new(kind, probe)
            .and_then(|mut t| t.set_controls(controls))
            .map_err(|_| Error::InvalidStep)?;
        stepper.kind = kind;
        stepper.controls = controls;
        Ok(())
    }

    /// ChTimestepper::SetVerbose on the implicit stepper. Refused with [Error::InvalidStep] when the system has no
    /// implicit type.
    pub fn set_implicit_verbose(&mut self, verbose: bool) -> Result<(), Error> {
        self.implicit.as_mut().ok_or(Error::InvalidStep)?.verbose = verbose;
        Ok(())
    }

    /// One `timestepper->Advance` of an implicit type on the rigid world. The content is that of the explicit
    /// types (free bodies, rods, springs, torsion springs and body loads; no contacts, stiff loads or sleeping),
    /// checked by [Self::check_rigid_solve]: anything else fails with [Error::ConstraintFailure]. A step that needs
    /// more than [MAX_STEP_SOLVES] correction solves fails with [Error::InvalidStep]. A failed step leaves the state,
    /// the stepper and the queued loads unchanged.
    pub(super) fn advance_implicit(&mut self, dt: f64) -> Result<(), Error> {
        self.advance_implicit_in(dt, Scope::Rods, Vec::new(), YamlDrives::default())
    }

    /// Refresh torque without moving either attachment or the turn counter.
    pub(crate) fn sample_torsion_curves(&mut self, curves: &[TorsionCurve]) -> Option<()> {
        for &(id, free, ref law) in curves {
            let [_, angle, rate] = self.torsion(id)?.state(self.bodies())?;
            let torque = law.evaluate(self.time(), free, angle, rate)?;
            self.set_torsion_law(id, 0., 0., torque).then_some(())?;
        }
        Some(())
    }

    /// The YAML parser checks the supported bilateral links and non-stiff motors before publishing the model.
    pub(crate) fn advance_yaml_implicit(
        &mut self,
        dt: f64,
        lock_masks: Vec<bool>,
        warm_start: bool,
        use_qr: bool,
        pending_loads: Vec<(usize, Vec3)>,
        drives: YamlDrives<'_>,
    ) -> Result<(), Error> {
        if pending_loads.iter().any(|(id, _)| *id >= self.loads.len()) {
            return Err(Error::InvalidBody);
        }
        self.advance_implicit_in(
            dt,
            Scope::Yaml {
                lock_masks,
                warm_start,
                use_qr,
            },
            pending_loads,
            drives,
        )?;
        // ChTimestepperEulerImplicitProjected scatters the reactions before
        // stabilizing positions. Its last state_scatter swaps the old pose
        // into next. Consume that pose now, before the scratch buffer is reused.
        let projected = self.timestepper_type() == Type::EulerImplicitProjected;
        let scatter = if projected { &self.next } else { &self.bodies };
        // Generic reaction scatter clears these auxiliary loads. A YAML universal
        // joint also needs both marker wrenches for ChSystem and parser output.
        for (id, joint) in self.joints.iter().enumerate() {
            if matches!(
                joint,
                Joint::Anchored {
                    rotation: Rotation::UniversalMarkers { .. },
                    ..
                }
            ) {
                let Some(&[x, y, z, dot]) = self.multipliers.get(id).and_then(|m| m.of_step())
                else {
                    return Err(Error::ConstraintFailure);
                };
                let loads = joint
                    .universal_marker_loads(scatter, Vec3::new(x, y, z), dot)
                    .map_err(|_| Error::ConstraintFailure)?;
                self.universal_reactions.push((id, loads));
            }
        }
        if projected {
            for (id, loads) in self
                .link_reactions
                .iter_mut()
                .chain(&mut self.universal_reactions)
            {
                let joint = &self.joints[*id];
                if matches!(
                    joint,
                    Joint::MotionImposed(_)
                        | Joint::Anchored {
                            rotation: Rotation::UniversalMarkers { .. },
                            ..
                        }
                ) {
                    let ids = joint.bodies();
                    *loads = AnchorReaction::after_projection(
                        *loads,
                        ids.map(|i| &scatter[i]),
                        ids.map(|i| &self.bodies[i]),
                    )
                    .ok_or(Error::ConstraintFailure)?;
                }
            }
        }
        Ok(())
    }

    fn advance_implicit_in(
        &mut self,
        dt: f64,
        scope: Scope,
        pending_loads: Vec<(usize, Vec3)>,
        drives: YamlDrives<'_>,
    ) -> Result<(), Error> {
        // The YAML Krylov path uses the full rigid descriptor for one
        // linearized correction, without installing Newton history in System.
        let linearized =
            self.timestepper_type() == Type::EulerImplicitLinearized && drives.krylov.is_some();
        let mut stepper = if linearized {
            ImplicitStepper::new(TimestepperKind::EulerImplicitLinearized, false)
        } else {
            self.implicit.ok_or(Error::InvalidEnvironment)?
        };
        let end = self.time + dt;
        if self.sleeping_in_use() || !self.custom_contacts().is_empty() {
            return Err(Error::InvalidEnvironment);
        }
        if !end.is_finite() || end <= self.time {
            return Err(Error::InvalidStep);
        }
        if scope == Scope::Rods {
            self.check_rigid_solve(false)?;
        } else {
            self.check_rigid_items()?;
        }
        // The direct YAML solve uses the integrator’s velocity and position
        // factors. Projected Euler uses mass alone for stabilization.
        // Plastic history needs a separate commit on acceptance.
        if (!self.bushings.is_empty()
            && (scope == Scope::Rods
                || !matches!(
                    stepper.kind,
                    TimestepperKind::Hht { .. }
                        | TimestepperKind::EulerImplicit
                        | TimestepperKind::EulerImplicitProjected
                )
                || self.joint_solver == Solver::ChronoPsor
                || self.bushings.iter().any(|b| b.yield_force.is_some())))
            || self.link_loads.iter().any(|load| {
                scope == Scope::Rods
                    || !matches!(
                        load,
                        LinkLoad::MotorTorque { .. } | LinkLoad::MotorForce { .. }
                    )
            })
        {
            return Err(Error::ConstraintFailure);
        }
        let start = self.time;
        let previous = self.bodies.clone();
        let reactions = self.distance_reactions.clone();
        let applied = Applied::start(&previous, self.gravity, self.nsc.is_none());
        // ChSystem::Integrate_Y enables Qc clamping only for linearized
        // Euler. Limit C/dt before adding the imposed velocity term Ct.
        let recovery_speed =
            linearized.then(|| self.max_penetration_recovery_speed().unwrap_or(0.6));
        let mut world = RigidWorld::new(self, scope)?;
        world.pending_loads = pending_loads;
        world.drives = drives;
        // The settings were checked when they were set: the stepper accepts them.
        let mut timestepper =
            Timestepper::new(stepper.kind, world).map_err(|_| Error::InvalidStep)?;
        let set = timestepper
            .set_recovery_speed(recovery_speed)
            .and_then(|_| timestepper.set_controls(stepper.controls))
            .and_then(|_| timestepper.set_internal_state(stepper.h, stepper.successes));
        timestepper.set_verbose(stepper.verbose);
        let result = set.map_err(|_| Error::InvalidStep).and_then(|_| {
            let advanced = timestepper.advance(dt);
            (stepper.h, stepper.successes) = timestepper.internal_state();
            stepper.step = timestepper.step_counts();
            for (total, step) in stepper.total.iter_mut().zip(stepper.step) {
                *total += step;
            }
            stepper.terminated += timestepper.num_terminated();
            advanced.map_err(|e| match e {
                StepError::MinimumStep(_) => Error::InvalidStep,
                _ => Error::ConstraintFailure,
            })
        });
        let log = timestepper.log().to_owned();
        let error = timestepper.into_integrable().error.get();
        self.implicit_log = log;
        // An error that the view recorded is the cause of the failure of the stepper.
        if let Err(e) = error.map_or(result, Err) {
            self.time = start;
            self.bodies = previous;
            self.distance_reactions = reactions;
            return Err(e);
        }
        if !linearized {
            self.implicit = Some(stepper);
        }
        self.applied = Some(applied);
        for body in &mut self.bodies {
            body.clear_loads();
        }
        for link in &mut self.torsion {
            link.track(&self.bodies);
        }
        Ok(())
    }
}

#[cfg(test)]
mod rsda_tests {
    use super::*;
    use crate::{force_functors::ForceFunctor, math::Quat, physics::Body};

    #[test]
    fn rsda_samples_the_restored_descriptor_trial() {
        let mut system = System::new(Vec3::ZERO);
        let tilt = Quat::from_axis_angle(Vec3::X, 0.6);
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        base.orientation = tilt;
        let base = system.add_body(base);
        let mut moving = Body::new(1., Vec3::ZERO).unwrap();
        moving.orientation = tilt;
        // The ordinary scatter caps the speed before the descriptor restores it.
        moving.limit_speed = true;
        moving.max_angular_speed = 1.;
        let moving = system.add_body(moving);
        let axis = tilt.rotate(Vec3::Z);
        system
            .add_torsion(base, moving, axis, 0., 0., 0.)
            .unwrap();
        let law = ForceFunctor::linear_spring_damper(5., 2., 1.).unwrap();
        let rest = 0.1;
        let time = 0.05;
        let angle = 0.4;
        let q = tilt * Quat::from_axis_angle(Vec3::Z, angle);
        let local_spin = Vec3::new(1., -2., 3.);
        let world_spin = q.rotate(local_spin);
        let expected = law
            .evaluate(time, rest, angle, axis.dot(world_spin))
            .unwrap();
        let curves = [(0, rest, law)];
        let mut world = RigidWorld::new(&mut system, Scope::Rods).unwrap();
        world.drives = YamlDrives {
            descriptor_frames: true,
            curves: &curves,
            ..YamlDrives::default()
        };
        let x = [0., 0., 0., q.w, q.x, q.y, q.z];
        let v = [0., 0., 0., local_spin.x, local_spin.y, local_spin.z];

        world.state_scatter(&x, &v, time, false);

        assert_eq!(world.error.get(), None);
        let current = &world.system.bodies()[moving];
        assert!((current.angular_velocity - world_spin).norm() < 1e-12);
        let [torque, _, _] = world
            .system
            .torsion(0)
            .unwrap()
            .state(world.system.bodies())
            .unwrap();
        assert!((torque - expected).abs() < 1e-12, "{torque} vs {expected}");
    }

    #[test]
    fn invalid_rsda_torque_propagates_from_state_scatter() {
        let mut system = System::new(Vec3::ZERO);
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        let base = system.add_body(base);
        let moving = system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        system
            .add_torsion(base, moving, Vec3::Z, 0., 0., 0.)
            .unwrap();
        system.set_timestepper_type(Type::EulerImplicit).unwrap();
        let law = ForceFunctor::linear_spring(f64::MAX, 0.).unwrap();
        let curves = [(0, -2., law)];
        let drives = YamlDrives {
            descriptor_frames: true,
            curves: &curves,
            ..YamlDrives::default()
        };

        assert_eq!(
            system.advance_yaml_implicit(0.01, Vec::new(), false, false, Vec::new(), drives),
            Err(Error::InvalidSpring)
        );
    }
}
