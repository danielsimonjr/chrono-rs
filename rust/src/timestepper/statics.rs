//! ChStaticAnalysis and ChAssemblyAnalysis for user-made systems (Alessandro Tasora and Radu Serban, Project Chrono,
//! BSD-3-Clause). truss.rs has the analyses of finite element meshes.
use super::integrable::{advance, load_constraint_bias, Correction, Integrable};
use super::stepper::{weighted, MAX_LOG};
use crate::constrained_hht::{AssemblyExit, AssemblyLevel, AssemblySettings};
use crate::linear::LinearError;
use crate::solver::print_number as general;
use crate::truss::StaticTolerance;
use std::fmt::Write;

/// Class of a [StaticSolver].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StaticKind {
    /// ChStaticLinearAnalysis: one solve with the tangent stiffness.
    Linear,
    /// ChStaticNonLinearAnalysis: Newton iteration, 20 iterations by default.
    Nonlinear { max_iterations: usize },
    /// ChStaticNonLinearRheonomicAnalysis: equilibrium with the inertial forces of the speeds and accelerations that the callback
    /// sets or, with `automatic`, that the constraints impose. 20 iterations by default.
    Rheonomic {
        max_iterations: usize,
        automatic: bool,
    },
    /// ChStaticNonLinearAnalysisIncremental: the callback scales the loads by `(k + 1) / steps` in load step `k` (6 by default)
    /// of up to `max_iterations` (5) corrections. A correction is multiplied by `damping` (1). With `adaptive`, a residual that
    /// is `growth` times (1) the last one halves that factor, after the first `delay` (1) corrections.
    Incremental {
        steps: usize,
        max_iterations: usize,
        damping: f64,
        adaptive: Option<(usize, f64)>,
    },
}

impl StaticKind {
    fn valid(self) -> bool {
        match self {
            Self::Linear => true,
            Self::Nonlinear { max_iterations } | Self::Rheonomic { max_iterations, .. } => {
                max_iterations <= 10_000
            }
            Self::Incremental {
                steps,
                max_iterations,
                damping,
                adaptive,
            } => {
                (1..=10_000).contains(&steps)
                    && max_iterations <= 10_000
                    && damping.is_finite()
                    && damping > 0.
                    && adaptive.is_none_or(|(_, growth)| growth.is_finite() && growth > 0.)
            }
        }
    }
}

/// Call of the function given to [StaticSolver::solve_with].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StaticEvent {
    /// OnIterationBegin of a rheonomic analysis. The function can set the velocities and accelerations of the system.
    Iteration(usize),
    /// OnLoadScaling of an incremental analysis: the function scales the external loads of the system to `scale` times the
    /// final ones.
    Load { scale: f64, step: usize },
}

/// ChStaticAnalysis with its system, for [Self::solve]; [Self::assemble] is ChAssemblyAnalysis.
#[derive(Clone, Debug)]
pub struct StaticSolver<S> {
    integrable: S,
    kind: StaticKind,
    tolerance: StaticTolerance,
    verbose: bool,
    /// Halve the correction factor of an incremental analysis as compiled: SetAdaptiveNewtonOFF has no effect in C++.
    pub compiled_quirks: bool,
    log: String,
    x: Vec<f64>,
    v: Vec<f64>,
    a: Vec<f64>,
    l: Vec<f64>,
    iterations: usize,
    converged: bool,
}

/// C++ keeps these values when SetAdaptiveNewtonOFF is called.
const ADAPTIVE: (usize, f64) = (1, 1.);

fn infinity(x: &[f64]) -> f64 {
    x.iter().fold(0., |m, v| m.max(v.abs()))
}

fn finite(values: &[&[f64]]) -> Result<(), LinearError> {
    if values.iter().all(|v| v.iter().all(|x| x.is_finite())) {
        Ok(())
    } else {
        Err(LinearError::NumericalBreakdown)
    }
}

impl<S: Integrable> StaticSolver<S> {
    /// An analysis with the C++ correction test: a weighted correction below 1 for the relative tolerance 1e-4 and the absolute
    /// tolerance 1e-8. Refused for a parameter of `kind` outside its range.
    pub fn new(kind: StaticKind, integrable: S) -> Result<Self, LinearError> {
        if !kind.valid() {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            integrable,
            kind,
            tolerance: StaticTolerance::default(),
            verbose: false,
            compiled_quirks: false,
            log: String::new(),
            x: vec![],
            v: vec![],
            a: vec![],
            l: vec![],
            iterations: 0,
            converged: false,
        })
    }

    /// GetIntegrable.
    pub fn integrable(&self) -> &S {
        &self.integrable
    }
    pub fn integrable_mut(&mut self) -> &mut S {
        &mut self.integrable
    }
    pub fn into_integrable(self) -> S {
        self.integrable
    }
    pub fn kind(&self) -> StaticKind {
        self.kind
    }
    /// SetCorrectionTolerance or SetResidualTolerance.
    pub fn set_tolerance(&mut self, tolerance: StaticTolerance) -> Result<(), LinearError> {
        let valid = match tolerance {
            StaticTolerance::Residual(t) => t.is_finite() && t > 0.,
            StaticTolerance::Correction { relative, absolute } => {
                relative.is_finite() && relative >= 0. && absolute.is_finite() && absolute > 0.
            }
        };
        if !valid {
            return Err(LinearError::InvalidInput);
        }
        self.tolerance = tolerance;
        Ok(())
    }
    /// SetVerbose: describe the settings and each iteration in [Self::log].
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }
    /// The text that C++ prints during the last analysis, up to 1 MiB.
    pub fn log(&self) -> &str {
        &self.log
    }
    /// GetStatePos.
    pub fn state_pos(&self) -> &[f64] {
        &self.x
    }
    /// GetStateVel and GetStateAcc of an assembly.
    pub fn state_vel(&self) -> &[f64] {
        &self.v
    }
    pub fn state_acc(&self) -> &[f64] {
        &self.a
    }
    /// GetLagrangeMultipliers.
    pub fn lagrange_multipliers(&self) -> &[f64] {
        &self.l
    }
    /// Corrections of the last analysis, or GetLastIters of the last assembly.
    pub fn iterations(&self) -> usize {
        self.iterations
    }
    /// The test of the last analysis passed. C++ does not tell.
    pub fn converged(&self) -> bool {
        self.converged
    }

    /// StaticAnalysis. An incremental analysis needs [Self::solve_with] and is refused here; C++ calls a null callback.
    pub fn solve(&mut self) -> Result<(), LinearError> {
        if matches!(self.kind, StaticKind::Incremental { .. }) {
            return Err(LinearError::InvalidInput);
        }
        self.protected(|s| s.run(None))
    }

    /// StaticAnalysis with the callback of a rheonomic or incremental analysis. After an error the system has its state from
    /// before the call; changes made by the callback stay.
    pub fn solve_with(
        &mut self,
        mut callback: impl FnMut(StaticEvent, &mut S),
    ) -> Result<(), LinearError> {
        self.protected(|s| s.run(Some(&mut callback)))
    }

    fn protected<T>(
        &mut self,
        run: impl FnOnce(&mut Self) -> Result<T, LinearError>,
    ) -> Result<T, LinearError> {
        let s = &self.integrable;
        let (mut x, mut v) = (vec![0.; s.num_positions()], vec![0.; s.num_velocities()]);
        let (mut a, mut l) = (v.clone(), vec![0.; s.num_constraints()]);
        let t = s.state_gather(&mut x, &mut v);
        s.state_gather_acceleration(&mut a);
        s.state_gather_reactions(&mut l);
        self.log.clear();
        self.iterations = 0;
        self.converged = false;
        let result = run(self);
        if result.is_err() {
            self.integrable.state_scatter(&x, &v, t, true);
            self.integrable.state_scatter_acceleration(&a);
            self.integrable.state_scatter_reactions(&l);
        }
        result
    }

    fn say(&mut self, text: std::fmt::Arguments) {
        if self.verbose && self.log.len() < MAX_LOG {
            let _ = self.log.write_fmt(text);
        }
    }

    fn describe(&mut self, title: &str, limit: Option<usize>) {
        self.say(format_args!("\n{title}\n"));
        if let Some(limit) = limit {
            self.say(format_args!("   max iterations:     {limit}\n"));
        }
        if let StaticKind::Incremental {
            steps,
            max_iterations,
            adaptive,
            ..
        } = self.kind
        {
            self.say(format_args!(
                "   max Newton iterations per load step:     {max_iterations}\n"
            ));
            self.say(format_args!(
                "   external load incremental steps:  {steps}\n"
            ));
            if let Some((delay, growth)) = adaptive {
                self.say(format_args!(
                    "   using adaptive step for Newton iteration:\n"
                ));
                self.say(format_args!(
                    "      step shrinking tolerance:    {}\n",
                    general(growth)
                ));
                self.say(format_args!(
                    "      policy delayed for first steps:    {delay}\n"
                ));
            }
        }
        match self.tolerance {
            StaticTolerance::Correction { relative, absolute } => {
                self.say(format_args!("   stopping test:      correction\n"));
                self.say(format_args!(
                    "      relative tol:    {}\n",
                    general(relative)
                ));
                self.say(format_args!(
                    "      absolute tol:    {}\n\n",
                    general(absolute)
                ));
            }
            StaticTolerance::Residual(tolerance) => {
                self.say(format_args!("   stopping test:      residual\n"));
                self.say(format_args!(
                    "      tolerance:       {}\n\n",
                    general(tolerance)
                ));
            }
        }
    }

    fn solve_linear(
        &mut self,
        factors: [f64; 3],
        r: &[f64],
        qc: &[f64],
        dx: &mut [f64],
        l: &mut [f64],
    ) -> Result<(), LinearError> {
        let system = Correction {
            residual: r,
            constraints: qc,
            factors,
            setup: true,
            analyze: true,
        };
        self.integrable.state_solve_correction(system, dx, l)?;
        finite(&[dx, l])
    }

    fn end(&mut self, v: &[f64], t: f64) {
        self.integrable.state_scatter(&self.x, v, t, true);
        self.integrable.state_scatter_reactions(&self.l);
        self.integrable.state_on_end_step(t);
    }

    /// Scatter, then `R = F + Cqᵀ L` and `Qc = C`.
    fn residuals(&mut self, v: &[f64], t: f64) -> (Vec<f64>, Vec<f64>) {
        self.integrable.state_scatter(&self.x, v, t, false);
        let (mut r, mut qc) = (vec![0.; v.len()], vec![0.; self.l.len()]);
        self.integrable.load_residual_f(&mut r, 1.);
        self.integrable.load_residual_cql(&mut r, &self.l, 1.);
        self.integrable.load_constraint_c(&mut qc, 1., 0., None);
        (r, qc)
    }

    /// The tests of the nonlinear analyses before (`change` is None) and after a correction.
    fn passes(&mut self, i: usize, r: &[f64], qc: &[f64], change: Option<&[f64]>) -> bool {
        let (r, qc) = (infinity(r), infinity(qc));
        match (self.tolerance, change) {
            (StaticTolerance::Residual(tolerance), None) => {
                self.say(format_args!(
                    "--- Nonlinear statics iteration {i}  |R|_inf = {}  |Qc|_inf = {}\n",
                    general(r),
                    general(qc)
                ));
                let pass = r < tolerance && qc < tolerance;
                if pass {
                    let stop = if matches!(self.kind, StaticKind::Rheonomic { .. }) {
                        "."
                    } else {
                        ""
                    };
                    self.say(format_args!(
                        "+++ Newton procedure converged in {} iterations{stop}\n\n",
                        i + 1
                    ));
                }
                pass
            }
            (StaticTolerance::Correction { relative, absolute }, Some(old)) => {
                let change: Vec<f64> = self.x.iter().zip(old).map(|(a, b)| a - b).collect();
                let size = weighted(&change, &self.x, relative, absolute);
                self.say(format_args!(
                    "--- Nonlinear statics iteration {i}  |Dx|_wrms = {}\n",
                    general(size)
                ));
                // The rheonomic analysis makes at least five iterations.
                let pass =
                    size < 1. && (i > 3 || !matches!(self.kind, StaticKind::Rheonomic { .. }));
                if pass {
                    self.say(format_args!(
                        "+++ Newton procedure converged in {} iterations.\n",
                        i + 1
                    ));
                    self.say(format_args!(
                        "    |R|_inf = {}  |Qc|_inf = {}\n\n",
                        general(r),
                        general(qc)
                    ));
                }
                pass
            }
            _ => false,
        }
    }

    #[allow(clippy::type_complexity)]
    fn run(
        &mut self,
        callback: Option<&mut dyn FnMut(StaticEvent, &mut S)>,
    ) -> Result<(), LinearError> {
        let (n, nv, m) = (
            self.integrable.num_positions(),
            self.integrable.num_velocities(),
            self.integrable.num_constraints(),
        );
        self.x = vec![0.; n];
        self.l = vec![0.; m];
        let title = match self.kind {
            StaticKind::Linear => None,
            StaticKind::Nonlinear { max_iterations } => {
                Some(("Nonlinear statics", Some(max_iterations)))
            }
            StaticKind::Rheonomic { max_iterations, .. } => {
                Some(("Nonlinear static rheonomic", Some(max_iterations)))
            }
            StaticKind::Incremental { .. } => {
                Some(("Nonlinear statics with incremental external load", None))
            }
        };
        if let Some((title, limit)) = title {
            self.describe(title, limit);
        }
        let t = self.integrable.state_gather(&mut self.x, &mut vec![0.; nv]);
        let still = vec![0.; nv];
        self.integrable.state_scatter(&self.x, &still, t, true);
        match self.kind {
            StaticKind::Linear => {
                let (r, qc) = self.residuals(&still, t);
                let (mut dx, mut l) = (still.clone(), vec![0.; m]);
                self.solve_linear([0., 0., -1.], &r, &qc, &mut dx, &mut l)?;
                self.x = advance(&self.integrable, &self.x, &dx, 1.);
                self.l = l;
                self.iterations = 1;
                self.converged = true;
                self.end(&still, t);
                Ok(())
            }
            StaticKind::Nonlinear { max_iterations } => self.nonlinear(&still, t, max_iterations),
            StaticKind::Rheonomic {
                max_iterations,
                automatic,
            } => self.rheonomic(t, max_iterations, automatic, callback),
            StaticKind::Incremental { .. } => {
                let callback = callback.ok_or(LinearError::InvalidInput)?;
                self.incremental(&still, t, callback)
            }
        }
    }

    fn nonlinear(&mut self, v: &[f64], t: f64, limit: usize) -> Result<(), LinearError> {
        let (mut dx, mut dl) = (v.to_vec(), vec![0.; self.l.len()]);
        for i in 0..limit {
            let (r, qc) = self.residuals(v, t);
            if self.passes(i, &r, &qc, None) {
                self.converged = true;
                break;
            }
            self.solve_linear([0., 0., -1.], &r, &qc, &mut dx, &mut dl)?;
            self.iterations += 1;
            let old = std::mem::take(&mut self.x);
            self.x = advance(&self.integrable, &old, &dx, 1.);
            self.l.iter_mut().zip(&dl).for_each(|(l, d)| *l += d);
            finite(&[&self.x, &self.l])?;
            if self.passes(i, &r, &qc, Some(&old)) {
                self.converged = true;
                break;
            }
            self.integrable.state_scatter(&self.x, v, t, false);
            self.integrable.state_scatter_reactions(&self.l);
            self.integrable.state_on_end_step(t);
        }
        self.end(v, t);
        Ok(())
    }

    /// The velocities that the constraints impose: `[-dF/dx, Cqᵀ; Cq, 0] [v; -l] = [0; -Ct]`.
    fn imposed(&mut self, qc: &[f64]) -> Result<Vec<f64>, LinearError> {
        let n = self.integrable.num_velocities();
        let (mut v, mut l) = (vec![0.; n], vec![0.; qc.len()]);
        self.solve_linear([0., 0., -1.], &vec![0.; n], qc, &mut v, &mut l)?;
        Ok(v)
    }

    #[allow(clippy::type_complexity)]
    fn rheonomic(
        &mut self,
        mut t: f64,
        limit: usize,
        automatic: bool,
        mut callback: Option<&mut dyn FnMut(StaticEvent, &mut S)>,
    ) -> Result<(), LinearError> {
        const PERTURBATION: f64 = 1e-5;
        let (nv, m) = (self.integrable.num_velocities(), self.l.len());
        let (mut v, mut a) = (vec![0.; nv], vec![0.; nv]);
        let (mut dx, mut dl) = (v.clone(), vec![0.; m]);
        for i in 0..limit {
            self.integrable.state_scatter(&self.x, &v, t, false);
            if let Some(callback) = &mut callback {
                callback(StaticEvent::Iteration(i), &mut self.integrable);
                t = self.integrable.state_gather(&mut self.x, &mut v);
                self.integrable.state_gather_acceleration(&mut a);
            }
            if i == 0 && automatic {
                let mut ct = vec![0.; m];
                self.integrable.load_constraint_ct(&mut ct, 1., 0.);
                v = self.imposed(&ct)?;
                let moved = |s: &mut Self, step: f64| {
                    let x = advance(&s.integrable, &s.x, &v, step);
                    s.integrable.state_scatter(&x, &v, t, false);
                    s.imposed(&ct)
                };
                let after = moved(self, PERTURBATION)?;
                let before = moved(self, -PERTURBATION)?;
                a = after
                    .iter()
                    .zip(&before)
                    .map(|(p, m)| (p - m) / (2. * PERTURBATION))
                    .collect();
                self.integrable.state_scatter(&self.x, &v, t, true);
                self.integrable.state_scatter_acceleration(&a);
            }
            let (mut r, mut qc) = (vec![0.; nv], vec![0.; m]);
            self.integrable.load_residual_f(&mut r, 1.);
            self.integrable.load_residual_cql(&mut r, &self.l, 1.);
            self.integrable.load_residual_mv(&mut r, &a, -1.);
            self.integrable.load_constraint_c(&mut qc, 1., 0., None);
            if self.passes(i, &r, &qc, None) {
                self.converged = true;
                break;
            }
            self.solve_linear([0., 0., -1.], &r, &qc, &mut dx, &mut dl)?;
            self.iterations += 1;
            let old = std::mem::take(&mut self.x);
            self.x = advance(&self.integrable, &old, &dx, 1.);
            self.l.iter_mut().zip(&dl).for_each(|(l, d)| *l += d);
            finite(&[&self.x, &self.l])?;
            if self.passes(i, &r, &qc, Some(&old)) {
                self.converged = true;
                break;
            }
        }
        if automatic {
            for _ in 0..limit {
                self.integrable.state_scatter(&self.x, &v, t, true);
                let (mut r, mut qc) = (vec![0.; nv], vec![0.; m]);
                self.integrable.load_residual_f(&mut r, 1.);
                self.integrable.load_residual_cql(&mut r, &self.l, 1.);
                self.integrable.load_residual_mv(&mut r, &a, -1.);
                self.integrable.load_constraint_ct(&mut qc, 1., 0.);
                self.solve_linear([0., 0., -1.], &r, &qc, &mut v, &mut dl)?;
                self.l.iter_mut().zip(&dl).for_each(|(l, d)| *l += d);
                finite(&[&self.l])?;
            }
            let mut ct = vec![0.; m];
            self.integrable.load_constraint_ct(&mut ct, 1., 0.);
            v = self.imposed(&ct)?;
            self.integrable.state_scatter(&self.x, &v, t, false);
            self.integrable.state_scatter_acceleration(&a);
        }
        self.end(&v, t);
        Ok(())
    }

    fn incremental(
        &mut self,
        v: &[f64],
        t: f64,
        callback: &mut dyn FnMut(StaticEvent, &mut S),
    ) -> Result<(), LinearError> {
        let StaticKind::Incremental {
            steps,
            max_iterations,
            damping,
            adaptive,
        } = self.kind
        else {
            return Err(LinearError::InvalidInput);
        };
        let adaptive = if self.compiled_quirks {
            adaptive.or(Some(ADAPTIVE))
        } else {
            adaptive
        };
        for step in 0..steps {
            let scale = (step as f64 + 1.) / steps as f64;
            callback(StaticEvent::Load { scale, step }, &mut self.integrable);
            self.say(format_args!(
                "--- Nonlinear statics, outer iteration {step}, load scaling: {}\n",
                general(scale)
            ));
            let (mut dx, mut dl) = (v.to_vec(), vec![0.; self.l.len()]);
            let mut factor = damping;
            let mut last = 0.;
            self.converged = false;
            for i in 0..max_iterations {
                let (r, qc) = self.residuals(v, t);
                let (size, gap) = (infinity(&r), infinity(&qc));
                self.say(format_args!(
                    "---   inner Newton iteration {i},  |R|_inf = {}  |Qc|_inf = {} step_factor={}\n",
                    general(size),
                    general(gap),
                    general(factor)
                ));
                if let Some((delay, growth)) = adaptive {
                    if i > delay && size > growth * last {
                        // Go back, then forward with half the factor.
                        let back = advance(&self.integrable, &self.x, &dx, -factor);
                        self.l
                            .iter_mut()
                            .zip(&dl)
                            .for_each(|(l, d)| *l -= d * factor);
                        factor *= 0.5;
                        self.x = advance(&self.integrable, &back, &dx, factor);
                        self.l
                            .iter_mut()
                            .zip(&dl)
                            .for_each(|(l, d)| *l += d * factor);
                        self.say(format_args!(
                            "---     >>> |R| old={}, |R|={}. Diverges! Repeat w/smaller step factor: {}\n",
                            general(last),
                            general(size),
                            general(factor)
                        ));
                        continue;
                    }
                }
                factor = (factor * 2.).min(damping);
                last = size;
                if matches!(self.tolerance, StaticTolerance::Residual(limit) if size < limit && gap < limit)
                {
                    self.say(format_args!(
                        "+++   Newton procedure converged in {} iterations\n\n",
                        i + 1
                    ));
                    self.converged = true;
                    break;
                }
                self.solve_linear([0., 0., -1.], &r, &qc, &mut dx, &mut dl)?;
                self.iterations += 1;
                let old = std::mem::take(&mut self.x);
                self.x = advance(&self.integrable, &old, &dx, factor);
                self.l
                    .iter_mut()
                    .zip(&dl)
                    .for_each(|(l, d)| *l += d * factor);
                finite(&[&self.x, &self.l])?;
                if let StaticTolerance::Correction { relative, absolute } = self.tolerance {
                    let change: Vec<f64> = self.x.iter().zip(&old).map(|(a, b)| a - b).collect();
                    let update = weighted(&change, &self.x, relative, absolute);
                    if update < 1. {
                        self.say(format_args!(
                            "+++  Newton procedure converged in {} iterations.\n",
                            i + 1
                        ));
                        self.say(format_args!(
                            "     |R|_inf = {}  |Qc|_inf = {} |Dx|_wrms = {}\n\n",
                            general(size),
                            general(gap),
                            general(update)
                        ));
                        self.converged = true;
                        break;
                    }
                }
            }
            self.end(v, t);
        }
        Ok(())
    }

    // --- ChAssemblyAnalysis.

    /// AssemblyAnalysis: correct the positions, project the velocities, and find the accelerations and multipliers that satisfy
    /// the constraints, as `level` asks. The time stays.
    pub fn assemble(
        &mut self,
        level: AssemblyLevel,
        settings: AssemblySettings,
    ) -> Result<AssemblyExit, LinearError> {
        let limits = [
            settings.relative_tolerance_update,
            settings.absolute_tolerance_update,
            settings.absolute_tolerance_residual,
            settings.bias_interval,
        ];
        let valid = settings.dt.is_finite()
            && settings.dt > 0.
            && settings.max_iterations <= 10_000
            && limits.iter().all(|v| v.is_finite() && *v >= 0.);
        if !valid {
            return Err(LinearError::InvalidInput);
        }
        self.protected(|s| s.run_assembly(level as u16, settings))
    }

    fn velocity_terms(&self, dt: f64) -> Vec<f64> {
        let mut qc = vec![0.; self.l.len()];
        self.integrable
            .load_constraint_c(&mut qc, 1. / dt, 0., Some(0.));
        self.integrable.load_constraint_c(&mut qc, 0., 1., None);
        self.integrable.load_constraint_ct(&mut qc, 1., dt);
        qc
    }

    fn run_assembly(
        &mut self,
        level: u16,
        settings: AssemblySettings,
    ) -> Result<AssemblyExit, LinearError> {
        let (nv, m) = (
            self.integrable.num_velocities(),
            self.integrable.num_constraints(),
        );
        self.x = vec![0.; self.integrable.num_positions()];
        self.v = vec![0.; nv];
        self.a = vec![0.; nv];
        self.l = vec![0.; m];
        let (position, velocity, acceleration) = (level & 1 != 0, level & 2 != 0, level & 4 != 0);
        let mut exit = if position {
            AssemblyExit::NotConverged
        } else {
            AssemblyExit::Success
        };
        let mut t = self.integrable.state_gather(&mut self.x, &mut self.v);
        if position {
            while self.iterations < settings.max_iterations {
                t = self.integrable.state_gather(&mut self.x, &mut self.v);
                let mut qc = vec![0.; m];
                self.l = vec![0.; m];
                self.integrable.load_constraint_c(&mut qc, 1., 0., None);
                if infinity(&qc) < settings.absolute_tolerance_residual {
                    exit = AssemblyExit::AbsTolResidual;
                    break;
                }
                let (mut dx, mut l) = (vec![0.; nv], vec![0.; m]);
                self.solve_linear([1., 0., 0.], &vec![0.; nv], &qc, &mut dx, &mut l)?;
                self.l = l;
                self.x = advance(&self.integrable, &self.x, &dx, 1.);
                finite(&[&self.x])?;
                self.integrable.state_scatter(&self.x, &self.v, t, true);
                if infinity(&dx) < settings.absolute_tolerance_update {
                    exit = AssemblyExit::AbsTolUpdate;
                    break;
                }
                if dx.len() == self.x.len() && dx.iter().all(|&d| d != 0.) {
                    let relative = dx
                        .iter()
                        .zip(&self.x)
                        .fold(0_f64, |m, (d, x)| m.max((d / x).abs()));
                    if relative < settings.relative_tolerance_update {
                        exit = AssemblyExit::RelTolUpdate;
                        break;
                    }
                }
                self.iterations += 1;
            }
        }
        self.converged = !matches!(exit, AssemblyExit::NotConverged);
        let dt = settings.dt;
        if velocity {
            let mut r = vec![0.; nv];
            self.integrable.load_residual_mv(&mut r, &self.v, 1.);
            let qc = self.velocity_terms(dt);
            let (mut v, mut l) = (self.v.clone(), vec![0.; m]);
            self.solve_linear([1., 0., 0.], &r, &qc, &mut v, &mut l)?;
            (self.v, self.l) = (v, l);
            self.integrable.state_scatter(&self.x, &self.v, t, true);
        }
        if !acceleration {
            return Ok(exit);
        }
        let interval = settings.bias_interval;
        let (mut r, mut qc) = (vec![0.; nv], vec![0.; m]);
        if velocity {
            let mut bias = vec![0.; m];
            load_constraint_bias(
                &mut self.integrable,
                &mut bias,
                &self.x,
                &self.v,
                t,
                1.,
                interval,
                true,
            );
            self.integrable.load_residual_f(&mut r, dt);
            self.integrable.load_residual_mv(&mut r, &self.v, 1.);
            for ((q, term), b) in qc.iter_mut().zip(self.velocity_terms(dt)).zip(bias) {
                *q = term + dt * b;
            }
            let (mut v, mut l) = (self.v.clone(), vec![0.; m]);
            self.solve_linear([1., 0., 0.], &r, &qc, &mut v, &mut l)?;
            self.a = v
                .iter()
                .zip(&self.v)
                .map(|(new, old)| (new - old) * (1. / dt))
                .collect();
            self.l = l.iter().map(|l| l * (1. / dt)).collect();
        } else {
            self.integrable.load_residual_f(&mut r, 1.);
            load_constraint_bias(
                &mut self.integrable,
                &mut qc,
                &self.x,
                &self.v,
                t,
                1.,
                interval,
                true,
            );
            let (mut a, mut l) = (vec![0.; nv], vec![0.; m]);
            self.solve_linear([1., 0., 0.], &r, &qc, &mut a, &mut l)?;
            (self.a, self.l) = (a, l);
        }
        finite(&[&self.a, &self.l])?;
        self.integrable.state_scatter_acceleration(&self.a);
        self.integrable.state_scatter_reactions(&self.l);
        Ok(exit)
    }
}
