//! BASIC and NESTEROV iterations from ChSolverADMM.cpp (Alessandro Tasora,
//! Project Chrono, BSD-3-Clause). Eliminate block-diagonal mass analytically and
//! factor the regularized constraint Schur matrix, or give the full KKT matrix to a [DirectLs].
use super::{cone, finite, Constraint, DirectLs, SolveError};
use crate::dense::{Cholesky, MAX_DOF};
use crate::linear::LinearError;
use crate::sparsity::SparseMatrix;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Admm {
    pub max_iterations: usize,
    pub primal_tolerance: f64,
    pub dual_tolerance: f64,
    pub rho: f64,
    pub sigma: f64,
    /// BALANCED_FAST with the Chrono defaults. False holds rho fixed.
    pub adaptive: bool,
}

impl Default for Admm {
    fn default() -> Self {
        Self {
            max_iterations: 50,
            primal_tolerance: 1e-6,
            dual_tolerance: 1e-6,
            rho: 0.1,
            sigma: 1e-6,
            adaptive: true,
        }
    }
}

#[derive(Clone, Debug)]
pub struct AdmmSolution {
    pub velocity: Vec<f64>,
    /// Number of completed KKT solves, including the converged trial.
    pub iterations: usize,
    /// Infinity norm of the difference between projected and KKT impulses.
    pub primal: f64,
    /// Infinity norm of the internal impulse change times rho divided by
    /// the Schur scale. This uses projected impulses in BASIC and
    /// pre-extrapolation KKT impulses in NESTEROV.
    pub dual: f64,
    pub converged: bool,
}

fn norm(x: &[f64]) -> f64 {
    let squared = super::dot(x, x);
    if squared.is_normal() {
        squared.sqrt()
    } else {
        x.iter().fold(0_f64, |m, &v| crate::math::hypot(m, v))
    }
}

fn inf(v: &[f64]) -> f64 {
    v.iter().fold(0_f64, |m, a| m.max(a.abs()))
}

fn factor(matrix: &[f64], penalty: &[f64], sigma: f64) -> Result<Cholesky, SolveError> {
    let n = penalty.len();
    let mut a = matrix.to_vec();
    for i in 0..n {
        a[i * n + i] += penalty[i] + sigma;
    }
    Cholesky::new(&a).map_err(|_| SolveError::NumericalOverflow)
}

/// The regularized KKT system `[M, J'; J, -(E + sigma + rho)] [v; -l] = [M v_free; c]` in the direct solver of the caller.
struct Kkt<'a> {
    engine: &'a mut DirectLs,
    /// Entries without the diagonal of the constraints.
    entries: Vec<(usize, usize, f64)>,
    compliance: Vec<f64>,
    /// M v_free, and v_free of a fixed DOF, whose row of the matrix is a unit row.
    force: Vec<f64>,
    /// J v_free, which the Schur form has moved to the load.
    offset: Vec<f64>,
}

impl<'a> Kkt<'a> {
    fn new(
        engine: &'a mut DirectLs,
        mass: &AdmmMass<'_>,
        free: &[f64],
        rows: &[Constraint],
        scale: &[f64],
    ) -> Result<Self, SolveError> {
        let dofs = free.len();
        let mut entries = Vec::new();
        let mut force = free.to_vec();
        match mass {
            AdmmMass::Diagonal(inverse) => {
                for (i, &m) in inverse.iter().enumerate() {
                    let m = if m == 0. { 1. } else { finite(m.recip())? };
                    entries.push((i, i, m));
                    force[i] = finite(free[i] * m)?;
                }
            }
            AdmmMass::Blocks(blocks) => {
                let mut start = 0;
                for block in blocks.iter() {
                    let width = block.len().isqrt();
                    let factor = Cholesky::new(block).map_err(|_| SolveError::InvalidState)?;
                    let columns = (0..width)
                        .map(|j| {
                            let mut unit = vec![0.; width];
                            unit[j] = 1.;
                            factor
                                .solve(&unit)
                                .map_err(|_| SolveError::NumericalOverflow)
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    for i in 0..width {
                        let mut sum = 0.;
                        for j in 0..width {
                            let m = 0.5 * (columns[i][j] + columns[j][i]);
                            sum += m * free[start + j];
                            entries.push((start + i, start + j, m));
                        }
                        force[start + i] = finite(sum)?;
                    }
                    start += width;
                }
            }
        }
        let moves = |k: usize| !matches!(mass, AdmmMass::Diagonal(inverse) if inverse[k] == 0.);
        let mut offset = Vec::with_capacity(rows.len());
        for (i, row) in rows.iter().enumerate() {
            let mut sum = 0.;
            for &(k, value) in row.jacobian.iter().filter(|&&(k, _)| moves(k)) {
                let value = finite(value * scale[i])?;
                sum += value * free[k];
                entries.push((dofs + i, k, value));
                entries.push((k, dofs + i, value));
            }
            offset.push(finite(sum)?);
        }
        Ok(Self {
            engine,
            entries,
            compliance: rows
                .iter()
                .zip(scale)
                .map(|(row, s)| finite(row.compliance * s * s))
                .collect::<Result<_, _>>()?,
            force,
            offset,
        })
    }

    fn factor(&mut self, penalty: &[f64], sigma: f64, analyze: bool) -> Result<(), SolveError> {
        let size = self.force.len() + penalty.len();
        let assemble = || -> Result<SparseMatrix, LinearError> {
            let mut matrix = SparseMatrix::new(size, size, false)?;
            for &(i, j, value) in &self.entries {
                matrix.set_element(i, j, value, 0., false)?;
            }
            for (i, (compliance, p)) in self.compliance.iter().zip(penalty).enumerate() {
                let i = self.force.len() + i;
                matrix.set_element(i, i, -(compliance + sigma + p), 0., false)?;
            }
            Ok(matrix)
        };
        let matrix = assemble().map_err(engine_error)?;
        self.engine.set_matrix(matrix).map_err(engine_error)?;
        self.engine.setup_current(analyze).map_err(engine_error)?;
        Ok(())
    }

    fn solve(&mut self, load: &[f64]) -> Result<Vec<f64>, SolveError> {
        let mut rhs = self.force.clone();
        for (value, offset) in load.iter().zip(&self.offset) {
            rhs.push(finite(value + offset)?);
        }
        self.engine.set_rhs(&rhs).map_err(engine_error)?;
        self.engine.solve_current().map_err(engine_error)?;
        let unknowns = &self.engine.solution()[self.force.len()..];
        unknowns.iter().map(|&l| finite(-l)).collect()
    }
}

fn engine_error(error: LinearError) -> SolveError {
    match error {
        LinearError::InvalidInput => SolveError::InvalidSettings,
        _ => SolveError::NumericalOverflow,
    }
}

// The linear system of one iteration, in the multipliers alone or with the velocities.
enum Factored<'a> {
    Schur(Cholesky),
    Kkt(Kkt<'a>),
}

impl Factored<'_> {
    fn update(&mut self, matrix: &[f64], penalty: &[f64], sigma: f64) -> Result<(), SolveError> {
        match self {
            Self::Schur(system) => *system = factor(matrix, penalty, sigma)?,
            Self::Kkt(system) => system.factor(penalty, sigma, false)?,
        }
        Ok(())
    }

    fn solve(&mut self, load: &[f64]) -> Result<Vec<f64>, SolveError> {
        match self {
            Self::Schur(system) => system
                .solve(load)
                .map_err(|_| SolveError::NumericalOverflow),
            Self::Kkt(system) => system.solve(load),
        }
    }
}

// ChSolverADMM::_SolveFast uses the initial penalty (even when rho
// adapts) to measure progress, and restarts when it stops decreasing.
struct Momentum {
    alpha: f64,
    previous: f64,
}

impl Momentum {
    fn weight(&mut self, rho: f64, dl: &[f64], dy: &[f64]) -> Result<f64, SolveError> {
        const ETA: f64 = 0.9999;
        let current = finite(norm(dy) / rho + rho * norm(dl))?;
        if current < ETA * self.previous {
            let next = (1. + (1. + 4. * self.alpha * self.alpha).sqrt()) * 0.5;
            let weight = (self.alpha - 1.) / next;
            self.alpha = next;
            self.previous = current;
            Ok(weight)
        } else {
            self.alpha = 1.;
            self.previous = finite(current / ETA)?;
            Ok(0.)
        }
    }
}

/// Chrono's contact penalty adjustment policies. The lock penalty stays fixed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdmmStepPolicy {
    /// Hold the initial contact penalty throughout the solve.
    None,
    /// Compare the two solver-coordinate residuals directly.
    BalancedUnscaled,
    /// Normalize solver-coordinate residuals by current impulse and dual norms.
    BalancedFast,
    /// Normalize physical residuals by their respective positive tolerances.
    BalancedRange,
}

/// Parameters of ChSolverADMM's penalty adjustment, including its defaults.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdmmSteps {
    pub policy: AdmmStepPolicy,
    /// Positive frequency, counting the first solve as iteration zero.
    pub each: usize,
    /// Recompute the factorization only for changes outside `[1/threshold, threshold]`.
    pub threshold: f64,
    /// Clamp the change to `[1/max_factor, max_factor]` before thresholding.
    pub max_factor: f64,
}

impl Default for AdmmSteps {
    fn default() -> Self {
        Self {
            policy: AdmmStepPolicy::BalancedFast,
            each: 5,
            threshold: 1.5,
            max_factor: 50.,
        }
    }
}

impl AdmmSteps {
    pub(crate) fn validate(self, solver: &Admm) -> Result<(), SolveError> {
        if self.each == 0
            || self.each > i32::MAX as usize
            || !self.threshold.is_finite()
            || self.threshold < 1.
            || !self.max_factor.is_finite()
            || self.max_factor < 1.
            || (self.policy == AdmmStepPolicy::BalancedRange
                && (solver.primal_tolerance == 0. || solver.dual_tolerance == 0.))
        {
            return Err(SolveError::InvalidSettings);
        }
        Ok(())
    }
}

/// Per-solve ADMM choices. The default matches [Admm::solve_contacts].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdmmOptions<'a> {
    /// Use NESTEROV acceleration instead of BASIC.
    pub nesterov: bool,
    /// Use Chrono's diagonal Schur scaling, averaged per contact triple.
    pub precondition: bool,
    /// Penalty for all leading lock rows, independent of contact adaptation.
    pub rho_bilaterals: f64,
    /// Previous descriptor velocity. If present, seed the impulses from the
    /// supplied rows. Keep DOF and row order consistent between calls.
    pub warm_velocity: Option<&'a [f64]>,
}

impl Default for AdmmOptions<'_> {
    fn default() -> Self {
        Self {
            nesterov: false,
            precondition: false,
            rho_bilaterals: Admm::DEFAULT_RHO_BILATERALS,
            warm_velocity: None,
        }
    }
}

/// Inverse mass layout for [Admm::solve_recorded].
#[derive(Clone, Copy, Debug)]
pub enum AdmmMass<'a> {
    /// One diagonal entry per DOF, with zero for a fixed DOF.
    Diagonal(&'a [f64]),
    /// Dense positive definite blocks as in [Admm::solve_blocks].
    Blocks(&'a [&'a [f64]]),
}

impl<'a> AdmmMass<'a> {
    fn prepare(self, dofs: usize) -> Result<InverseMass<'a>, SolveError> {
        let blocks = match self {
            Self::Diagonal(inv) => {
                if inv.len() != dofs || inv.iter().any(|&m| !m.is_finite() || m < 0.) {
                    return Err(SolveError::InvalidState);
                }
                return Ok(InverseMass::Diagonal(inv));
            }
            Self::Blocks(blocks) => blocks,
        };
        if blocks.is_empty() {
            return Err(SolveError::InvalidState);
        }
        let mut columns = Vec::with_capacity(dofs);
        for &block in blocks {
            let start = columns.len();
            let width = block.len().isqrt();
            if width == 0 || width > MAX_DOF || width * width != block.len() || width > dofs - start
            {
                return Err(SolveError::InvalidState);
            }
            for (i, row) in block.chunks_exact(width).enumerate() {
                if (0..i).any(|j| row[j] != block[j * width + i]) {
                    return Err(SolveError::InvalidState);
                }
                columns.push((start, row));
            }
            Cholesky::new(block).map_err(|_| SolveError::InvalidState)?;
        }
        if columns.len() != dofs {
            return Err(SolveError::InvalidState);
        }
        Ok(InverseMass::Blocks(columns))
    }
}

/// Chrono's two violation recording vectors. Both contain one entry per
/// allowed iteration, including zeros after early termination.
#[derive(Clone, Debug, PartialEq)]
pub struct AdmmHistory {
    /// Combined physical discrepancy in BASIC or restart measure in NESTEROV.
    pub violation: Vec<f64>,
    /// L2 norm of the pre-extrapolation impulse change in solver coordinates.
    pub delta_lambda: Vec<f64>,
}

struct Run<'a> {
    steps: AdmmSteps,
    engine: Option<&'a mut DirectLs>,
    history: Option<&'a mut AdmmHistory>,
}

// Look up one sparse column of M^-1. The common diagonal path requires
// no index table. Symmetry lets the block path borrow each column as a row.
enum InverseMass<'a> {
    Diagonal(&'a [f64]),
    Blocks(Vec<(usize, &'a [f64])>),
}

impl InverseMass<'_> {
    fn column(&self, k: usize) -> (usize, &[f64]) {
        match self {
            Self::Diagonal(diag) => (k, &diag[k..=k]),
            Self::Blocks(columns) => columns[k],
        }
    }

    fn increment(
        &self,
        row: &Constraint,
        velocity: &mut [f64],
        delta: f64,
    ) -> Result<(), SolveError> {
        if let Self::Diagonal(diag) = self {
            return row.increment(velocity, diag, delta);
        }
        for &(k, j) in &row.jacobian {
            let (start, column) = self.column(k);
            for (v, &entry) in velocity[start..].iter_mut().zip(column) {
                *v = finite(*v + entry * j * delta)?;
            }
        }
        Ok(())
    }
}

impl Admm {
    /// Chrono's default lock penalty, independent of contact step adjustment.
    pub const DEFAULT_RHO_BILATERALS: f64 = 1e-9;

    /// Leading bilateral rows followed by one normal/U/V triple per friction
    /// coefficient (256 rows total). Each row contributes its own diagonal
    /// compliance. As in Chrono, even an exhausted solve returns the KKT
    /// impulses in rows, which may still violate the cone. On errors the
    /// caller's multipliers are unchanged.
    pub fn solve_contacts(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_mixed(inv, free, rows, friction, Self::DEFAULT_RHO_BILATERALS)
    }

    /// Chrono NESTEROV with the same data layout as [Self::solve_contacts].
    /// Projection precedes the KKT solve. On exhaustion the returned impulses
    /// and velocities include the final extrapolation. Residuals measure the
    /// last solver trial before extrapolation.
    pub fn solve_nesterov_contacts(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_nesterov_mixed(inv, free, rows, friction, Self::DEFAULT_RHO_BILATERALS)
    }

    /// BASIC with a custom positive lock penalty. All rows before the
    /// trailing contact triples must be unbounded. A small lock penalty
    /// reduces the dual norm even on the first solve, as in ChSolverADMM.
    pub fn solve_mixed(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                ..Default::default()
            },
        )
    }

    /// NESTEROV with the layout and lock penalty of [Self::solve_mixed].
    pub fn solve_nesterov_mixed(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                nesterov: true,
                ..Default::default()
            },
        )
    }

    /// Repeat a BASIC solve with the previous solver velocity and the
    /// impulses in `rows`. The new free velocity is independent of the
    /// previous solution. The caller must preserve DOF and row order.
    pub fn solve_warm(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
        previous: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                warm_velocity: Some(previous),
                ..Default::default()
            },
        )
    }

    /// Repeat a NESTEROV solve with the inputs of [Self::solve_warm].
    /// Momentum and adaptive contact penalties restart on each call.
    pub fn solve_nesterov_warm(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        rho_bilaterals: f64,
        previous: &[f64],
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_options(
            inv,
            free,
            rows,
            friction,
            AdmmOptions {
                rho_bilaterals,
                nesterov: true,
                warm_velocity: Some(previous),
                ..Default::default()
            },
        )
    }

    fn default_steps(&self) -> AdmmSteps {
        let mut steps = AdmmSteps::default();
        if !self.adaptive {
            steps.policy = AdmmStepPolicy::None;
        }
        steps
    }

    /// Solve with an optional diagonal preconditioner. Use the layout of
    /// [Self::solve_contacts]. Velocities, multipliers and both termination
    /// tolerances are always in the original coordinates.
    pub fn solve_with_options(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_with_steps(inv, free, rows, friction, options, self.default_steps())
    }

    /// As [Self::solve_with_options] with explicit step adjustment parameters.
    /// The supplied policy overrides [Admm::adaptive]. Each call restarts at
    /// [Admm::rho], including warm starts.
    pub fn solve_with_steps(
        &self,
        inv: &[f64],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
        steps: AdmmSteps,
    ) -> Result<AdmmSolution, SolveError> {
        self.iterate(
            AdmmMass::Diagonal(inv),
            free,
            rows,
            friction,
            options,
            Run {
                steps,
                engine: None,
                history: None,
            },
        )
    }

    /// Use consecutive dense inverse mass blocks in global DOF order. Each
    /// flat row-major block must be positive definite with exactly matching
    /// symmetric entries and size 1..=256. The block list must be nonempty
    /// and the dimensions must sum to the length of `free`. For
    /// example, supply one 6 × 6 block per rigid body with coupled inertia.
    /// The layout and warm-start rules match [Self::solve_with_options].
    pub fn solve_blocks(
        &self,
        blocks: &[&[f64]],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
    ) -> Result<AdmmSolution, SolveError> {
        self.solve_blocks_with_steps(blocks, free, rows, friction, options, self.default_steps())
    }

    /// As [Self::solve_blocks] with explicit step adjustment parameters.
    /// The supplied policy overrides [Admm::adaptive]. Each call restarts at
    /// [Admm::rho], including warm starts.
    pub fn solve_blocks_with_steps(
        &self,
        blocks: &[&[f64]],
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
        steps: AdmmSteps,
    ) -> Result<AdmmSolution, SolveError> {
        self.iterate(
            AdmmMass::Blocks(blocks),
            free,
            rows,
            friction,
            options,
            Run {
                steps,
                engine: None,
                history: None,
            },
        )
    }

    /// Solve with ChIterativeSolverVI violation recording enabled. The
    /// histories use the same max_iterations length as Chrono, capped at
    /// 100,000 entries per vector. Use the solution's iteration count to
    /// distinguish completed zero-error trials from the padding.
    pub fn solve_recorded(
        &self,
        mass: AdmmMass<'_>,
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
        steps: AdmmSteps,
    ) -> Result<(AdmmSolution, AdmmHistory), SolveError> {
        if !(1..=100_000).contains(&self.max_iterations) {
            return Err(SolveError::InvalidSettings);
        }
        let mut history = AdmmHistory {
            violation: vec![0.; self.max_iterations],
            delta_lambda: vec![0.; self.max_iterations],
        };
        let solution = self.iterate(
            mass,
            free,
            rows,
            friction,
            options,
            Run {
                steps,
                engine: None,
                history: Some(&mut history),
            },
        )?;
        Ok((solution, history))
    }

    /// ChSolverADMM(my_LS_engine): solve with `engine`, which factors the KKT matrix of the velocities and the multipliers
    /// instead of the Schur matrix. It keeps the last matrix, right-hand side and solution (velocities, then the opposite
    /// of the multipliers in solver coordinates), and it counts one set-up for each change of the penalty and one solve
    /// for each iteration. A fixed DOF has a unit row. The impulses change only on success; the engine can keep the state
    /// of a failed solve.
    #[allow(clippy::too_many_arguments)]
    pub fn solve_with_engine(
        &self,
        engine: &mut DirectLs,
        mass: AdmmMass<'_>,
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
        steps: AdmmSteps,
    ) -> Result<AdmmSolution, SolveError> {
        let run = Run {
            steps,
            engine: Some(engine),
            history: None,
        };
        self.iterate(mass, free, rows, friction, options, run)
    }

    /// Archive spelling of ChSolver::Type::ADMM.
    pub const fn solver_type(&self) -> &'static str {
        "ADMM"
    }

    pub(crate) fn validate_settings(&self, rho_bilaterals: f64) -> Result<(), SolveError> {
        if !rho_bilaterals.is_finite()
            || rho_bilaterals <= 0.
            || self.max_iterations == 0
            || self.rho <= 0.
            || [
                self.primal_tolerance,
                self.dual_tolerance,
                self.rho,
                self.sigma,
            ]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.)
        {
            return Err(SolveError::InvalidSettings);
        }
        Ok(())
    }

    fn iterate(
        &self,
        mass: AdmmMass<'_>,
        free: &[f64],
        rows: &mut [Constraint],
        friction: &[f64],
        options: AdmmOptions<'_>,
        run: Run<'_>,
    ) -> Result<AdmmSolution, SolveError> {
        let Run {
            steps,
            engine,
            mut history,
        } = run;
        let inv = mass.prepare(free.len())?;
        steps.validate(self)?;
        let AdmmOptions {
            rho_bilaterals,
            nesterov: fast,
            warm_velocity: warm,
            precondition,
        } = options;
        if warm.is_some_and(|v| v.len() != free.len() || !v.iter().all(|x| x.is_finite())) {
            return Err(SolveError::InvalidState);
        }
        let n = rows.len();
        if n > MAX_DOF || friction.len() > n / 3 {
            return Err(SolveError::InvalidSettings);
        }
        self.validate_settings(rho_bilaterals)?;
        let joints = n - 3 * friction.len();
        for (i, c) in rows[..joints].iter().enumerate() {
            if c.lower != f64::NEG_INFINITY || c.upper != f64::INFINITY {
                return Err(SolveError::InvalidConstraint(i));
            }
        }
        let mu: Vec<_> = friction.iter().map(|&v| [v, 0., 0.]).collect();
        cone::validate_layout(rows, joints, &mu)?;
        if free.iter().any(|v| !v.is_finite()) {
            return Err(SolveError::InvalidState);
        }
        let mut seen = vec![usize::MAX; free.len()];
        for (i, c) in rows.iter().enumerate() {
            c.validate(i, &mut seen, false)?;
        }
        let mut velocity = free.to_vec();
        let mut s = AdmmSolution {
            velocity: Vec::new(),
            iterations: 0,
            primal: 0.,
            dual: 0.,
            converged: n == 0,
        };
        if n == 0 {
            s.velocity = velocity;
            return Ok(s);
        }

        // Build J M^-1 J^T + CFM using a single scratch velocity. Clear
        // every affected column, including DOFs absent from the source row.
        let mut scratch = vec![0.; free.len()];
        let mut matrix = vec![0.; n * n];
        let mut load = Vec::with_capacity(n);
        for (i, c) in rows.iter().enumerate() {
            load.push(-c.residual(free, 0.)?);
            inv.increment(c, &mut scratch, 1.)?;
            for (j, d) in rows[..=i].iter().enumerate() {
                let v: f64 = d.jacobian.iter().map(|&(k, x)| x * scratch[k]).sum();
                let entry = finite(if i == j { v + c.compliance } else { v })?;
                if i == j && (entry < 0. || (i < joints && entry == 0.)) {
                    return Err(SolveError::SingularConstraint(i));
                }
                matrix[i * n + j] = entry;
                matrix[j * n + i] = entry;
            }
            for &(k, _) in &c.jacobian {
                let (start, column) = inv.column(k);
                scratch[start..start + column.len()].fill(0.);
            }
        }
        // ChSolverADMM scales the KKT system by diag(I, S) on both
        // sides, before adding sigma and rho. A common scale per contact
        // keeps the sliding cone circular.
        let mut scale = vec![1.; n];
        if precondition {
            let mut diagonals: Vec<_> = (0..n).map(|i| (matrix[i * n + i], 0.)).collect();
            super::average_contact_diagonals(&mut diagonals, joints)?;
            for (i, (d, _)) in diagonals.into_iter().enumerate() {
                scale[i] = d.sqrt();
                load[i] = finite(load[i] * scale[i])?;
                for j in 0..=i {
                    let entry = finite(scale[i] * matrix[i * n + j] * scale[j])?;
                    matrix[i * n + j] = entry;
                    matrix[j * n + i] = entry;
                }
            }
        }
        let mut rho = self.rho;
        let mut penalty = vec![rho; n];
        penalty[..joints].fill(rho_bilaterals);
        let mut system = match engine {
            None => Factored::Schur(factor(&matrix, &penalty, self.sigma)?),
            Some(engine) => {
                let mut system = Kkt::new(engine, &mass, free, rows, &scale)?;
                system.factor(&penalty, self.sigma, true)?;
                Factored::Kkt(system)
            }
        };
        let mut z = vec![0.; n];
        let mut y = vec![0.; n];
        let mut rhs = vec![0.; n];
        let mut lambda = vec![0.; n];
        if let Some(previous) = warm {
            // ChSolverADMM seeds z with unprojected impulses. Rebuild the
            // dual using the *previous* velocity and the current Jacobian,
            // bias and compliance. Chrono stores E = -diag(compliance).
            for (i, row) in rows.iter().enumerate() {
                lambda[i] = finite(row.lambda / scale[i])?;
                z[i] = lambda[i];
                y[i] = finite(-row.residual(previous, row.lambda)? * scale[i])?;
            }
        }
        let mut dl = vec![0.; n];
        let mut dy = vec![0.; n];
        let mut momentum = Momentum {
            alpha: 1.,
            previous: 1e10,
        };
        let project = |out: &mut [f64], l: &[f64], y: &[f64], penalty: &[f64]| {
            for i in 0..n {
                out[i] = finite(l[i] + y[i] / penalty[i])?;
            }
            cone::project(&mut out[joints..], &mu, |i| -rows[joints + i].lower)
        };
        for iter in 0..self.max_iterations {
            if fast {
                project(&mut z, &lambda, &y, &penalty)?;
            }
            for i in 0..n {
                rhs[i] = load[i] + (penalty[i] + self.sigma) * z[i] - y[i];
            }
            let trial = system.solve(&rhs)?;
            if !fast {
                project(&mut rhs, &trial, &y, &penalty)?;
                // Keep old z in rhs for the BASIC dual residual.
                std::mem::swap(&mut rhs, &mut z);
            }
            s.iterations = iter + 1;
            s.primal = 0.;
            s.dual = 0.;
            // BALANCED_FAST and BALANCED_UNSCALED use internal residuals.
            // BALANCED_RANGE and convergence use the physical coordinates.
            let mut primal_pre = 0_f64;
            let mut dual_pre = 0_f64;
            for i in 0..n {
                let diff = finite(trial[i] - z[i])?;
                let old = y[i];
                y[i] = finite(old + penalty[i] * diff)?;
                let change = if fast {
                    dy[i] = y[i] - old;
                    dl[i] = trial[i] - lambda[i];
                    dl[i]
                } else {
                    let change = z[i] - rhs[i];
                    if history.is_some() {
                        // Reuse scratch space after consuming the previous z.
                        dl[i] = trial[i] - lambda[i];
                        dy[i] = diff * scale[i];
                        rhs[i] = change / scale[i];
                    }
                    change
                };
                let dual = finite(penalty[i] * change)?.abs();
                primal_pre = primal_pre.max(diff.abs());
                dual_pre = dual_pre.max(dual);
                s.primal = s.primal.max(finite(diff.abs() * scale[i])?);
                s.dual = s.dual.max(finite(dual / scale[i])?);
            }
            if let Some(record) = history.as_deref_mut() {
                let delta = finite(norm(&dl))?;
                record.delta_lambda[iter] = delta;
                record.violation[iter] = finite(if fast {
                    // The acceleration measure uses the initial contact
                    // penalty even after a step adjustment.
                    self.rho.recip() * norm(&dy) + self.rho * delta
                } else {
                    norm(&dy) + norm(&rhs)
                })?;
            }
            lambda = trial;
            if s.primal < self.primal_tolerance && s.dual < self.dual_tolerance {
                s.converged = true;
                break;
            }
            if fast && iter > 1 {
                let weight = momentum.weight(self.rho, &dl, &dy)?;
                for i in 0..n {
                    lambda[i] = finite(lambda[i] + weight * dl[i])?;
                    y[i] = finite(y[i] + weight * dy[i])?;
                }
            }
            if steps.policy != AdmmStepPolicy::None
                && joints < n
                && iter.is_multiple_of(steps.each)
                && iter + 1 < self.max_iterations
            {
                // There is no imbalance to correct at equilibrium. In a
                // fixed-iteration run repeated shrinking would underflow rho.
                if primal_pre == 0. && dual_pre == 0. {
                    continue;
                }
                let ratio = match steps.policy {
                    AdmmStepPolicy::None => continue,
                    // A nonzero primal with zero dual gives +infinity,
                    // which saturates at the upper factor bound.
                    AdmmStepPolicy::BalancedUnscaled => primal_pre / dual_pre,
                    AdmmStepPolicy::BalancedFast => {
                        let primal = finite(primal_pre / (inf(&lambda).max(inf(&z)) + 1e-10))?;
                        let dual = dual_pre / (inf(&y) + 1e-10);
                        primal / (dual + 1e-10)
                    }
                    AdmmStepPolicy::BalancedRange => {
                        let primal = s.primal / self.primal_tolerance;
                        let dual = s.dual / self.dual_tolerance;
                        primal / (dual + 1e-10)
                    }
                };
                let change = finite(ratio.sqrt().clamp(1. / steps.max_factor, steps.max_factor))?;
                if !(1. / steps.threshold..=steps.threshold).contains(&change) {
                    rho = finite(rho * change)?;
                    if rho == 0. {
                        return Err(SolveError::NumericalOverflow);
                    }
                    penalty[joints..].fill(rho);
                    system.update(&matrix, &penalty, self.sigma)?;
                }
            }
        }
        // Velocity is affine in lambda. Reconstruct it once using the
        // extrapolated impulses instead of storing every velocity iterate.
        for ((row, impulse), factor) in rows.iter().zip(&mut lambda).zip(scale) {
            *impulse = finite(*impulse * factor)?;
            inv.increment(row, &mut velocity, *impulse)?;
        }
        for (row, impulse) in rows.iter_mut().zip(lambda) {
            row.lambda = impulse;
        }
        s.velocity = velocity;
        Ok(s)
    }
}

#[cfg(test)]
mod tests {
    use super::Momentum;

    #[test]
    fn acceleration_restarts_on_stalled_progress() {
        let mut m = Momentum {
            alpha: 1.,
            previous: 1e10,
        };
        // At rho=2, the progress measure is 2 |dl| + |dy| / 2.
        assert_eq!(m.weight(2., &[3.], &[0.]).unwrap(), 0.);
        assert!(m.weight(2., &[1.], &[0.]).unwrap() > 0.);
        assert_eq!(m.weight(2., &[0.], &[4.]).unwrap(), 0.);
        assert_eq!(m.alpha, 1.);
        assert_eq!(m.weight(2., &[0.], &[2.]).unwrap(), 0.);
        assert!(m.weight(2., &[0.], &[1.]).unwrap() > 0.);
    }
}
