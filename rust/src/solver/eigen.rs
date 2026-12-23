//! The shared part of the generalized eigenvalue solvers (ChGeneralizedEigenSolverBase): settings, timers, diagnostic text,
//! the assembled pencils of a system with constraints, residuals, and [EigenSolver::solve_eigen_problem], which merges the modes
//! of several requests (Dario Mangoni and Alessandro Tasora, Project Chrono, BSD-3-Clause). The iterations are those of
//! [crate::modal_eigen].
use super::direct::general;
use crate::linear::ComplexLu;
use crate::modal_eigen::{
    dotc, norm, KrylovSchurSolver, LanczosSolver, ModalError, ModalSolution, ModeRequest, Operator,
    RigidBodyModes, SparseMatrix, C64,
};
use crate::timer::Timer;
use std::f64::consts::TAU;
use std::fmt::Write;

/// Iteration of an [EigenSolver].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EigenMethod {
    /// ChGeneralizedEigenSolverKrylovSchur: real matrices, complex eigenvalues.
    KrylovSchur,
    /// ChGeneralizedEigenSolverLanczos: symmetric real matrices, real eigenvalues.
    Lanczos,
}

/// The four intervals of ChGeneralizedEigenSolverBase.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EigenTimer {
    /// Assembly of the pencil by [EigenSolver::solve_undamped_generalized]. C++ never starts this timer.
    MatrixAssembly,
    /// Rigid-body modes of a system.
    Setup,
    Solver,
    PostProcessing,
}

/// Matrices of a problem `A x = λ B x`.
#[derive(Clone, Debug, PartialEq)]
pub struct EigenPencil {
    pub a: SparseMatrix,
    pub b: SparseMatrix,
    /// Factor of the constraints in `a`. The multipliers of the system are this factor times the last rows of `x`.
    pub scaling: f64,
}

fn check_system(
    m: &SparseMatrix,
    others: &[&SparseMatrix],
    cq: &SparseMatrix,
) -> Result<usize, ModalError> {
    let n = m.rows();
    if n == 0
        || m.cols() != n
        || cq.cols() != n
        || others.iter().any(|k| k.rows() != n || k.cols() != n)
    {
        return Err(ModalError::InvalidInput);
    }
    Ok(n)
}

fn constraint_scaling(k: &SparseMatrix, scale: bool) -> f64 {
    if scale {
        (0..k.rows()).map(|i| k.get(i, i)).sum::<f64>() / k.rows() as f64
    } else {
        1.
    }
}

/// CountNonZerosForEachRow: add the number of stored entries of each row of `q` to `counts[offset + row]`. [SparseMatrix] stores
/// no zero entries, so an explicit zero of an Eigen matrix does not count here. Fails with `counts` unchanged when
/// `offset + q.rows()` exceeds `counts.len()`, where C++ writes past the end of the vector.
pub fn count_nonzeros_per_row(
    q: &SparseMatrix,
    counts: &mut [usize],
    offset: usize,
) -> Result<(), ModalError> {
    let end = offset
        .checked_add(q.rows())
        .ok_or(ModalError::InvalidInput)?;
    let counts = counts
        .get_mut(offset..end)
        .ok_or(ModalError::InvalidInput)?;
    for (i, count) in counts.iter_mut().enumerate() {
        *count += q.row(i).len();
    }
    Ok(())
}

/// CountNonZerosForEachRowTransposed: add the number of stored entries of each row of the transpose of `q_transposed`, that is
/// of each column of `q_transposed`, to `counts[offset + column]`. Fails with `counts` unchanged when
/// `offset + q_transposed.cols()` exceeds `counts.len()`.
pub fn count_nonzeros_per_row_transposed(
    q_transposed: &SparseMatrix,
    counts: &mut [usize],
    offset: usize,
) -> Result<(), ModalError> {
    let end = offset
        .checked_add(q_transposed.cols())
        .ok_or(ModalError::InvalidInput)?;
    let counts = counts
        .get_mut(offset..end)
        .ok_or(ModalError::InvalidInput)?;
    for (_, j, _) in q_transposed.entries() {
        counts[j] += 1;
    }
    Ok(())
}

/// PlaceMatrix: write `scale` times each stored entry of `h` into `hcq`, with the top-left corner of `h` at
/// (`row_start`, `col_start`). An entry of `hcq` that `h` does not store keeps its value, as with `coeffRef(...) =`. Fails with
/// `hcq` unchanged for a scale that is not finite or an entry that falls outside `hcq`, where C++ asserts.
pub fn place_matrix(
    hcq: &mut SparseMatrix,
    h: &SparseMatrix,
    row_start: usize,
    col_start: usize,
    scale: f64,
) -> Result<(), ModalError> {
    if !scale.is_finite() {
        return Err(ModalError::InvalidInput);
    }
    let mut entries: std::collections::BTreeMap<(usize, usize), f64> =
        hcq.entries().map(|(i, j, v)| ((i, j), v)).collect();
    for (i, j, v) in h.entries() {
        let (Some(row), Some(col)) = (i.checked_add(row_start), j.checked_add(col_start)) else {
            return Err(ModalError::InvalidInput);
        };
        if row >= hcq.rows() || col >= hcq.cols() {
            return Err(ModalError::InvalidInput);
        }
        entries.insert((row, col), scale * v);
    }
    *hcq = SparseMatrix::from_triplets(
        hcq.rows(),
        hcq.cols(),
        entries.into_iter().map(|((i, j), v)| (i, j, v)),
    )?;
    Ok(())
}

/// GetPermutationMatrix: the indices `0..num_elements` sorted by `ordering`, a strict weak order that answers whether its first
/// index goes before the second. Entry `k` is the index that moves to position `k`, as in the `indices()` of the Eigen
/// permutation. Equal elements keep their order here; std::sort may reorder them.
pub fn permutation_order(
    num_elements: usize,
    mut ordering: impl FnMut(usize, usize) -> bool,
) -> Vec<usize> {
    let mut order: Vec<usize> = (0..num_elements).collect();
    order.sort_by(|&a, &b| {
        if ordering(a, b) {
            std::cmp::Ordering::Less
        } else if ordering(b, a) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    });
    order
}

fn transposed(h: &SparseMatrix) -> Result<SparseMatrix, ModalError> {
    SparseMatrix::from_triplets(h.cols(), h.rows(), h.entries().map(|(i, j, v)| (j, i, v)))
}

impl EigenPencil {
    /// BuildUndampedSystem: `A = [-K, -s Cqᵀ; -s Cq, 0]` and `B = [M, 0; 0, 0]`, for the modes `(K + λ M) u + Cqᵀ μ = 0` with
    /// `λ = -w²` and `x = [u; μ / s]`. With `scale_constraints`, `s` is the mean diagonal entry of `K`; otherwise 1.
    pub fn undamped(
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        scale_constraints: bool,
    ) -> Result<Self, ModalError> {
        let n = check_system(m, &[k], cq)?;
        let size = n + cq.rows();
        let scaling = constraint_scaling(k, scale_constraints);
        let mut a = SparseMatrix::from_triplets(size, size, [])?;
        let mut b = a.clone();
        place_matrix(&mut a, k, 0, 0, -1.)?;
        place_matrix(&mut a, &transposed(cq)?, 0, n, -scaling)?;
        place_matrix(&mut a, cq, n, 0, -scaling)?;
        place_matrix(&mut b, m, 0, 0, 1.)?;
        Ok(Self { a, b, scaling })
    }

    /// BuildDampedSystem: `A = [0, I, 0; -K, -R, -s Cqᵀ; -s Cq, 0, 0]` and `B = [I, 0, 0; 0, M, 0; 0, 0, 0]`, for the modes
    /// `(λ² M + λ R + K) u + Cqᵀ μ = 0` with `x = [u; λ u; μ / s]`.
    pub fn damped(
        m: &SparseMatrix,
        r: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        scale_constraints: bool,
    ) -> Result<Self, ModalError> {
        let n = check_system(m, &[r, k], cq)?;
        let size = 2 * n + cq.rows();
        let scaling = constraint_scaling(k, scale_constraints);
        let identity = SparseMatrix::from_triplets(n, n, (0..n).map(|i| (i, i, 1.)))?;
        let mut a = SparseMatrix::from_triplets(size, size, [])?;
        let mut b = a.clone();
        place_matrix(&mut a, k, n, 0, -1.)?;
        place_matrix(&mut a, cq, 2 * n, 0, -scaling)?;
        place_matrix(&mut a, &identity, 0, n, 1.)?;
        place_matrix(&mut a, r, n, n, -1.)?;
        place_matrix(&mut a, &transposed(cq)?, n, 2 * n, -scaling)?;
        place_matrix(&mut b, &identity, 0, 0, 1.)?;
        place_matrix(&mut b, m, n, n, 1.)?;
        Ok(Self { a, b, scaling })
    }

    /// GetMaxResidual: the largest entry of `|A x - λ B x|` over all modes. C++ returns -1 without modes, this returns 0.
    pub fn max_residual(&self, modes: &ModalSolution) -> Result<f64, ModalError> {
        largest(modes, self.a.cols(), |lambda, x| {
            let bx = self.b.multiply_complex(x);
            let terms = self.a.multiply_complex(x).into_iter().zip(bx);
            peak(terms.map(|(a, b)| a - lambda * b))
        })
    }
}

fn peak(values: impl Iterator<Item = C64>) -> f64 {
    values.map(C64::abs).fold(0., f64::max)
}

fn largest(
    modes: &ModalSolution,
    length: usize,
    residual: impl Fn(C64, &[C64]) -> f64,
) -> Result<f64, ModalError> {
    if modes.eigenvalues.len() != modes.eigenvectors.len()
        || modes.eigenvectors.iter().any(|x| x.len() != length)
    {
        return Err(ModalError::InvalidInput);
    }
    let pairs = modes.eigenvalues.iter().zip(&modes.eigenvectors);
    Ok(pairs.map(|(&l, x)| residual(l, x)).fold(0., f64::max))
}

fn transposed_product(cq: &SparseMatrix, mu: &[C64]) -> Vec<C64> {
    let part = |f: fn(&C64) -> f64| cq.multiply_transposed(&mu.iter().map(f).collect::<Vec<_>>());
    let (re, im) = (part(|z| z.re), part(|z| z.im));
    re.into_iter()
        .zip(im)
        .map(|(a, b)| C64::new(a, b))
        .collect()
}

/// GetMaxResidual of the undamped problem: the largest entry of `|K u + Cqᵀ μ + λ M u|` and `|Cq u|` over all modes, whose vectors
/// are `[u; μ]`.
pub fn max_residual_undamped(
    m: &SparseMatrix,
    k: &SparseMatrix,
    cq: &SparseMatrix,
    modes: &ModalSolution,
) -> Result<f64, ModalError> {
    let n = check_system(m, &[k], cq)?;
    largest(modes, n + cq.rows(), |lambda, x| {
        let (u, mu) = x.split_at(n);
        let (ku, mass, constraint) = (
            k.multiply_complex(u),
            m.multiply_complex(u),
            transposed_product(cq, mu),
        );
        let state = (0..n).map(|i| ku[i] + constraint[i] + lambda * mass[i]);
        peak(state).max(peak(cq.multiply_complex(u).into_iter()))
    })
}

/// GetMaxResidual of the damped problem: the largest entry of `|w - λ u|`, `|K u + R w + Cqᵀ μ + λ M w|` and `|Cq u|` over all
/// modes, whose vectors are `[u; w; μ]` with `w = λ u`.
pub fn max_residual_damped(
    m: &SparseMatrix,
    r: &SparseMatrix,
    k: &SparseMatrix,
    cq: &SparseMatrix,
    modes: &ModalSolution,
) -> Result<f64, ModalError> {
    let n = check_system(m, &[r, k], cq)?;
    largest(modes, 2 * n + cq.rows(), |lambda, x| {
        let (u, rest) = x.split_at(n);
        let (w, mu) = rest.split_at(n);
        let (ku, rw) = (k.multiply_complex(u), r.multiply_complex(w));
        let (mass, constraint) = (m.multiply_complex(w), transposed_product(cq, mu));
        let state = (0..n).map(|i| ku[i] + rw[i] + constraint[i] + lambda * mass[i]);
        peak((0..n).map(|i| w[i] - lambda * u[i]))
            .max(peak(state))
            .max(peak(cq.multiply_complex(u).into_iter()))
    })
}

/// ChKrylovSchurEig::ShiftInvertOperator: `x -> (A - σ B)⁻¹ B x`, whose eigenvalues are `1 / (λ - σ)` for `A x = λ B x`.
#[derive(Clone, Debug)]
pub struct ShiftInvertOperator {
    b: SparseMatrix,
    lu: ComplexLu,
}

impl ShiftInvertOperator {
    /// Factor `A - σ B`. Refused with [ModalError::Factorization] when `σ` is an eigenvalue.
    pub fn new(a: &SparseMatrix, b: &SparseMatrix, sigma: C64) -> Result<Self, ModalError> {
        let n = a.rows();
        if n == 0 || a.cols() != n || b.rows() != n || b.cols() != n || !sigma.is_finite() {
            return Err(ModalError::InvalidInput);
        }
        let shifted = b
            .entries()
            .map(|(i, j, v)| (i, j, -sigma.re * v, -sigma.im * v));
        let lu =
            ComplexLu::from_triplets(n, a.entries().map(|(i, j, v)| (i, j, v, 0.)).chain(shifted))
                .map_err(|_| ModalError::Factorization)?;
        Ok(Self { b: b.clone(), lu })
    }
}

impl Operator for ShiftInvertOperator {
    fn apply(&mut self, x: &[C64]) -> Result<Vec<C64>, ModalError> {
        if x.len() != self.b.cols() {
            return Err(ModalError::InvalidInput);
        }
        let bx = self.b.multiply_complex(x);
        let re: Vec<f64> = bx.iter().map(|z| z.re).collect();
        let im: Vec<f64> = bx.iter().map(|z| z.im).collect();
        let (re, im) = self
            .lu
            .solve(&re, &im)
            .map_err(|_| ModalError::Factorization)?;
        Ok(re
            .into_iter()
            .zip(im)
            .map(|(a, b)| C64::new(a, b))
            .collect())
    }
}

/// A generalized eigenvalue solver with the state of ChGeneralizedEigenSolverBase around the solvers
/// [KrylovSchurSolver] and [LanczosSolver].
#[derive(Clone, Debug)]
pub struct EigenSolver {
    method: EigenMethod,
    tolerance: f64,
    max_iterations: usize,
    sort: bool,
    verbose: bool,
    timers: [Timer; 4],
    log: String,
    rigid_body: Option<RigidBodySummary>,
}

/// What a solve of a system with constraints keeps of its [RigidBodyModes].
#[derive(Clone, Debug, PartialEq)]
pub struct RigidBodySummary {
    /// The rigid-body modes in the coordinates of the system.
    pub modes: Vec<Vec<f64>>,
    /// First elastic angular frequency in rad/s to a few percent, zero if there is none.
    pub first_elastic_frequency: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Found {
    count: usize,
    shift: C64,
    modes: ModalSolution,
    // Closest to the shift first.
    order: Vec<usize>,
}

impl EigenSolver {
    /// The defaults of Chrono: tolerance 1e-6, 500 iterations, sorted modes, no diagnostic text.
    pub fn new(method: EigenMethod) -> Self {
        Self {
            method,
            tolerance: 1e-6,
            max_iterations: 500,
            sort: true,
            verbose: false,
            timers: [Timer::default(); 4],
            log: String::new(),
            rigid_body: None,
        }
    }
    pub fn method(&self) -> EigenMethod {
        self.method
    }
    /// SetTolerance: convergence tolerance relative to each eigenvalue. Refused unless positive and finite.
    pub fn set_tolerance(&mut self, tolerance: f64) -> Result<(), ModalError> {
        if !tolerance.is_finite() || tolerance <= 0. {
            return Err(ModalError::InvalidInput);
        }
        self.tolerance = tolerance;
        Ok(())
    }
    /// GetTolerance.
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }
    /// SetMaxIterations. Zero is refused.
    pub fn set_max_iterations(&mut self, max_iterations: usize) -> Result<(), ModalError> {
        if max_iterations == 0 {
            return Err(ModalError::InvalidInput);
        }
        self.max_iterations = max_iterations;
        Ok(())
    }
    /// GetMaxIterations.
    pub fn max_iterations(&self) -> usize {
        self.max_iterations
    }
    /// SetSortRitzPairs: sort the modes by increasing magnitude of the eigenvalue.
    pub fn set_sort_ritz_pairs(&mut self, sort: bool) {
        self.sort = sort;
    }
    /// SetVerbose: describe the modes in [Self::log].
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }
    /// IsVerbose.
    pub fn is_verbose(&self) -> bool {
        self.verbose
    }
    /// The summary that C++ prints after a solve of a system: the number of modes, the rigid-body modes, the first elastic
    /// frequency in Hz and the eigenvalues. The iteration counts of each request are not part of it.
    pub fn log(&self) -> &str {
        &self.log
    }
    /// GetTimeMatrixAssembly, GetTimeEigenSetup, GetTimeEigenSolver and GetTimeSolutionPostProcessing: cumulative seconds.
    pub fn time(&self, timer: EigenTimer) -> f64 {
        self.timers[timer as usize]
            .read_at(super::direct::clock())
            .map_or(0., |r| r.seconds)
    }
    /// GetNaturalFrequencies in Hz: `|λ| / 2π` for the Krylov-Schur method, whose eigenvalues are `i w`, and `sqrt(|λ|) / 2π` for
    /// the Lanczos method, whose eigenvalues are `-w²`. Use the second for undamped modes of either method.
    pub fn natural_frequencies(&self, eigenvalues: &[C64]) -> Vec<f64> {
        match self.method {
            EigenMethod::KrylovSchur => KrylovSchurSolver::natural_frequencies(eigenvalues),
            EigenMethod::Lanczos => LanczosSolver::natural_frequencies(eigenvalues),
        }
    }
    /// ChModeSearch::GetRigidBodyModes of the last solve of a system.
    pub fn rigid_body_modes(&self) -> Option<&RigidBodySummary> {
        self.rigid_body.as_ref()
    }

    pub(crate) fn timer_mut(&mut self, timer: EigenTimer) -> &mut Timer {
        &mut self.timers[timer as usize]
    }

    fn timed<T>(&mut self, timer: EigenTimer, f: impl FnOnce(&mut Self) -> T) -> T {
        self.timer_mut(timer)
            .start_at(super::direct::clock(), false);
        let result = f(self);
        // The clock never runs backward.
        let _ = self.timer_mut(timer).stop_at(super::direct::clock());
        result
    }

    /// Solve: up to `num_modes` converged eigenpairs of `A x = λ B x` closest to `shift`, which must be real for the Lanczos
    /// method.
    pub fn solve(
        &self,
        a: &SparseMatrix,
        b: &SparseMatrix,
        num_modes: usize,
        shift: C64,
    ) -> Result<ModalSolution, ModalError> {
        self.iterate(a, b, num_modes, shift, self.sort)
    }

    fn iterate(
        &self,
        a: &SparseMatrix,
        b: &SparseMatrix,
        num_modes: usize,
        shift: C64,
        sort: bool,
    ) -> Result<ModalSolution, ModalError> {
        let (tolerance, max_iterations) = (self.tolerance, self.max_iterations);
        match self.method {
            EigenMethod::KrylovSchur => KrylovSchurSolver {
                tolerance,
                max_iterations,
            }
            .solve(a, b, num_modes, shift, sort),
            EigenMethod::Lanczos if shift.im == 0. => LanczosSolver {
                tolerance,
                max_iterations,
            }
            .solve(a, b, num_modes, shift.re, sort),
            EigenMethod::Lanczos => Err(ModalError::InvalidInput),
        }
    }

    /// SolveUndamped: the modes `(K + λ M) u + Cqᵀ μ = 0`, `Cq u = 0` with `λ = -w²` closest to each request (Hz), each once.
    /// The vectors hold `u`, and `μ` unless `positions_only`. The set-up finds the rigid-body modes.
    pub fn solve_undamped(
        &mut self,
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<ModalSolution, ModalError> {
        self.run(EigenTask::System {
            system: [m.clone(), k.clone(), cq.clone()],
            damping: None,
            requests: requests.to_vec(),
            scale_constraints,
            positions_only,
        })
    }

    /// SolveQuadratic: the modes `(λ² M + λ R + K) u + Cqᵀ μ = 0`, `Cq u = 0` closest to `i w` for each request (Hz), each once.
    /// The vectors hold `u` or, unless `positions_only`, `[u; λ u; μ]`. The Lanczos method refuses the problem.
    #[allow(clippy::too_many_arguments)]
    pub fn solve_quadratic(
        &mut self,
        m: &SparseMatrix,
        r: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<ModalSolution, ModalError> {
        self.run(EigenTask::System {
            system: [m.clone(), k.clone(), cq.clone()],
            damping: Some(r.clone()),
            requests: requests.to_vec(),
            scale_constraints,
            positions_only,
        })
    }

    /// SolveUndampedGeneralized, the default ChGeneralizedEigenSolver::SolveUndamped: solve the assembled pencil
    /// [EigenPencil::undamped] around `-w²` of each request (Hz) with [Self::solve_eigen_problem]. Unlike
    /// [Self::solve_undamped], it does not separate the rigid-body modes: the base frequencies of a system that has some must be
    /// well above zero.
    pub fn solve_undamped_generalized(
        &mut self,
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<ModalSolution, ModalError> {
        let task = self.timed(EigenTimer::MatrixAssembly, |_| {
            EigenTask::undamped_pencil(m, k, cq, requests, scale_constraints, positions_only)
        })?;
        self.run(task)
    }

    /// SolveEigenProblem: the modes of `A x = λ B x` closest to the shift of each request `(count, shift)`. With `uniquify`, a mode
    /// found by several requests and the conjugate of a complex mode are returned once. Only the leading `clip` rows of the vectors
    /// are compared and returned if it is given. [ModalError::InaccurateMode] is returned when an eigenvalue and the Rayleigh
    /// quotient of its vector differ by more than 100 times the tolerance.
    pub fn solve_eigen_problem(
        &mut self,
        a: &SparseMatrix,
        b: &SparseMatrix,
        requests: &[(usize, C64)],
        uniquify: bool,
        clip: Option<usize>,
    ) -> Result<ModalSolution, ModalError> {
        self.run(EigenTask::Pencil {
            a: a.clone(),
            b: b.clone(),
            requests: requests.to_vec(),
            uniquify,
            clip,
            multipliers: None,
        })
    }

    fn run(&mut self, task: EigenTask) -> Result<ModalSolution, ModalError> {
        self.timed(EigenTimer::Setup, |s| s.begin(&task))?;
        let found = self.timed(EigenTimer::Solver, |s| s.search(&task))?;
        self.timed(EigenTimer::PostProcessing, |s| s.conclude(&task, found))
    }

    /// First phase: check the task and find the rigid-body modes of a system.
    pub(crate) fn begin(&mut self, task: &EigenTask) -> Result<(), ModalError> {
        let rigid_body = match task {
            EigenTask::Pencil {
                a, requests, clip, ..
            } => {
                if requests.iter().any(|r| !r.1.is_finite())
                    || clip.is_some_and(|n| n == 0 || n > a.rows())
                {
                    return Err(ModalError::InvalidInput);
                }
                None
            }
            EigenTask::System {
                damping: Some(_), ..
            } if self.method == EigenMethod::Lanczos => {
                return Err(ModalError::InvalidInput);
            }
            EigenTask::System {
                system: [m, k, cq], ..
            } => {
                let found = RigidBodyModes::find_system(m, k, cq)?;
                Some(RigidBodySummary {
                    modes: found.modes().to_vec(),
                    first_elastic_frequency: found.first_elastic_frequency(),
                })
            }
        };
        self.rigid_body = rigid_body;
        self.log.clear();
        Ok(())
    }

    /// Second phase: the iterations.
    pub(crate) fn search(&self, task: &EigenTask) -> Result<EigenSearch, ModalError> {
        let (tolerance, max_iterations) = (self.tolerance, self.max_iterations);
        let krylov = KrylovSchurSolver {
            tolerance,
            max_iterations,
        };
        match task {
            EigenTask::System {
                system: [m, k, cq],
                damping,
                requests,
                scale_constraints,
                positions_only,
            } => {
                let (scale, positions) = (*scale_constraints, *positions_only);
                let modes = match (damping, self.method) {
                    (Some(r), _) => krylov.solve_quadratic(m, r, k, cq, requests, scale, positions),
                    (None, EigenMethod::KrylovSchur) => {
                        krylov.solve_undamped(m, k, cq, requests, scale, positions)
                    }
                    (None, EigenMethod::Lanczos) => LanczosSolver {
                        tolerance,
                        max_iterations,
                    }
                    .solve_undamped(m, k, cq, requests, scale, positions),
                }?;
                Ok(EigenSearch::Merged(modes))
            }
            EigenTask::Pencil {
                a,
                b,
                requests,
                uniquify,
                ..
            } => {
                let pairs = *uniquify && self.method == EigenMethod::KrylovSchur;
                let found = requests.iter().map(|&(count, shift)| {
                    let wanted = if pairs {
                        count.saturating_mul(2)
                    } else {
                        count
                    };
                    let modes = self.iterate(a, b, wanted, shift, false)?;
                    let mut order: Vec<usize> = (0..modes.eigenvalues.len()).collect();
                    let distance = |i: usize| (modes.eigenvalues[i] - shift).abs();
                    order.sort_by(|&i, &j| distance(i).total_cmp(&distance(j)));
                    Ok(Found {
                        count,
                        shift,
                        modes,
                        order,
                    })
                });
                Ok(EigenSearch::Requests(
                    found.collect::<Result<_, ModalError>>()?,
                ))
            }
        }
    }

    /// Last phase: merge the requests of a pencil, sort, and describe the modes of a system.
    pub(crate) fn conclude(
        &mut self,
        task: &EigenTask,
        found: EigenSearch,
    ) -> Result<ModalSolution, ModalError> {
        let mut modes = match (found, task) {
            (EigenSearch::Merged(modes), _) => modes,
            (
                EigenSearch::Requests(found),
                EigenTask::Pencil {
                    a,
                    b,
                    uniquify,
                    clip,
                    ..
                },
            ) => {
                let complex = self.method == EigenMethod::KrylovSchur;
                merge(
                    a,
                    b,
                    &found,
                    *uniquify,
                    clip.unwrap_or(a.rows()),
                    complex,
                    100. * self.tolerance,
                )?
            }
            _ => return Err(ModalError::InvalidInput),
        };
        if self.sort {
            sort_ritz_pairs(&mut modes);
        }
        if let EigenTask::Pencil {
            multipliers: Some((start, scaling)),
            ..
        } = task
        {
            for v in modes.eigenvectors.iter_mut().flat_map(|x| &mut x[*start..]) {
                *v = v.scale(*scaling);
            }
        }
        if let (true, Some(rigid)) = (self.verbose, &self.rigid_body) {
            let _ = writeln!(
                self.log,
                "{} modes found. The system has {} rigid-body modes; its first elastic frequency is about {}.",
                modes.eigenvalues.len(),
                rigid.modes.len(),
                general(rigid.first_elastic_frequency / TAU)
            );
            for (i, z) in modes.eigenvalues.iter().enumerate() {
                let value = match self.method {
                    EigenMethod::KrylovSchur => format!("({},{})", general(z.re), general(z.im)),
                    EigenMethod::Lanczos => general(z.re),
                };
                let _ = writeln!(self.log, "   Eig {i}= {value}");
            }
        }
        Ok(modes)
    }
}

/// A problem for the phases of an [EigenSolver].
#[derive(Clone, Debug)]
pub(crate) enum EigenTask {
    /// `M`, `K`, `Cq` and the damping matrix.
    System {
        system: [SparseMatrix; 3],
        damping: Option<SparseMatrix>,
        requests: Vec<ModeRequest>,
        scale_constraints: bool,
        positions_only: bool,
    },
    Pencil {
        a: SparseMatrix,
        b: SparseMatrix,
        requests: Vec<(usize, C64)>,
        uniquify: bool,
        clip: Option<usize>,
        /// First row of the multipliers and their scale.
        multipliers: Option<(usize, f64)>,
    },
}

impl EigenTask {
    pub(crate) fn undamped_pencil(
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        requests: &[ModeRequest],
        scale_constraints: bool,
        positions_only: bool,
    ) -> Result<Self, ModalError> {
        let EigenPencil { a, b, scaling } = EigenPencil::undamped(m, k, cq, scale_constraints)?;
        let shift = |r: &ModeRequest| (r.count, C64::real(-r.angular_frequency().powi(2)));
        Ok(Self::Pencil {
            a,
            b,
            requests: requests.iter().map(shift).collect(),
            uniquify: true,
            clip: positions_only.then_some(m.rows()),
            multipliers: (!positions_only).then_some((m.rows(), scaling)),
        })
    }
}

/// The modes between the second and the last phase.
#[derive(Clone, Debug)]
pub(crate) enum EigenSearch {
    Merged(ModalSolution),
    Requests(Vec<Found>),
}

/// SortRitzPairs with its default ordering: the modes by increasing magnitude of the eigenvalue, equal magnitudes in their
/// order and NaN last. It is the sort that the iterations of [crate::modal_eigen] use.
pub fn sort_ritz_pairs(modes: &mut ModalSolution) {
    modes.sort_by_magnitude();
}

/// SortRitzPairs with an ordering function: `ordering(eigenvalues, a, b)` answers whether mode `a` goes before mode `b`. The
/// order comes from [permutation_order]. Fails with the modes unchanged when the counts of values and vectors differ.
pub fn sort_ritz_pairs_by(
    modes: &mut ModalSolution,
    mut ordering: impl FnMut(&[C64], usize, usize) -> bool,
) -> Result<(), ModalError> {
    if modes.eigenvalues.len() != modes.eigenvectors.len() {
        return Err(ModalError::InvalidInput);
    }
    let values = &modes.eigenvalues;
    let order = permutation_order(values.len(), |a, b| ordering(values, a, b));
    modes.eigenvalues = order.iter().map(|&k| modes.eigenvalues[k]).collect();
    let mut vectors: Vec<_> = std::mem::take(&mut modes.eigenvectors)
        .into_iter()
        .map(Some)
        .collect();
    modes.eigenvectors = order.iter().filter_map(|&k| vectors[k].take()).collect();
    Ok(())
}

// Relative tolerance of equal eigenvalues and of equal vectors.
const SAME_MODE: f64 = 1e-3;

fn in_span(v: &[C64], vectors: &[Vec<C64>], indices: &[usize]) -> bool {
    if indices.is_empty() {
        return false;
    }
    // Orthonormal basis by Gram-Schmidt with a second pass; dependent vectors add nothing.
    let mut basis: Vec<Vec<C64>> = Vec::with_capacity(indices.len());
    let project_out = |basis: &[Vec<C64>], x: &mut [C64]| {
        for q in basis.iter().chain(basis) {
            let c = dotc(q, x);
            for (r, q) in x.iter_mut().zip(q) {
                *r -= c * *q;
            }
        }
    };
    for &j in indices {
        let mut x = vectors[j].clone();
        project_out(&basis, &mut x);
        let size = norm(&x);
        if size > 1e-12 * norm(&vectors[j]) {
            x.iter_mut().for_each(|z| *z = *z / size);
            basis.push(x);
        }
    }
    let mut rest = v.to_vec();
    project_out(&basis, &mut rest);
    norm(&rest) <= SAME_MODE * norm(v)
}

fn conjugate(v: &[C64]) -> Vec<C64> {
    v.iter().map(|z| z.conj()).collect()
}

fn merge(
    a: &SparseMatrix,
    b: &SparseMatrix,
    requests: &[Found],
    uniquify: bool,
    rows: usize,
    complex: bool,
    tolerance: f64,
) -> Result<ModalSolution, ModalError> {
    let mut scale = 0_f64;
    let mut check_scale = 0_f64;
    for r in requests {
        let value = |i: usize| r.modes.eigenvalues[i].abs();
        scale = r
            .order
            .iter()
            .map(|&i| value(i))
            .fold(scale.max(r.shift.abs()), f64::max);
        let returned = r.order.iter().take(r.count).map(|&i| value(i));
        check_scale = returned.fold(check_scale.max(r.shift.abs()), f64::max);
    }
    // The eigenvalue must match the Rayleigh quotient of its vector; a mixture of modes does not.
    let accurate = |lambda: C64, v: &[C64]| {
        let quotient = dotc(v, &b.multiply_complex(v));
        if quotient == C64::ZERO {
            return false;
        }
        let difference = (dotc(v, &a.multiply_complex(v)) / quotient - lambda).abs();
        difference <= tolerance * (lambda.abs() + check_scale)
    };
    let mut kept = ModalSolution {
        eigenvalues: vec![],
        eigenvectors: vec![],
    };
    let close = |kept: &ModalSolution, lambda: C64| -> Vec<usize> {
        let size = lambda.abs();
        let same = |other: C64| {
            (size - other.abs()).abs() <= SAME_MODE * size.max(other.abs())
                || (lambda - other).abs() <= SAME_MODE * scale
        };
        (0..kept.eigenvalues.len())
            .filter(|&j| same(kept.eigenvalues[j]))
            .collect()
    };
    // A complex pair is represented by its member with positive imaginary part.
    let keep_positive = |kept: &mut ModalSolution, lambda: C64, v: &[C64], indices: &[usize]| {
        if !complex || lambda.im <= 0. {
            return;
        }
        let other = conjugate(v);
        for &j in indices {
            if kept.eigenvalues[j].im < 0. && in_span(&other, &kept.eigenvectors, &[j]) {
                kept.eigenvalues[j] = lambda;
                kept.eigenvectors[j] = v.to_vec();
                return;
            }
        }
    };
    for r in requests {
        let mut added = 0;
        for &i in &r.order {
            if added == r.count {
                break;
            }
            let lambda = r.modes.eigenvalues[i];
            let full = &r.modes.eigenvectors[i];
            let v = &full[..rows];
            if uniquify {
                // Rounding errors split a repeated real eigenvalue into a pair with a small imaginary part.
                let pair = complex && lambda.im.abs() > SAME_MODE * (lambda - r.shift).abs();
                let indices = close(&kept, lambda);
                if in_span(v, &kept.eigenvectors, &indices) {
                    if pair {
                        keep_positive(&mut kept, lambda, v, &indices);
                    }
                    continue;
                }
                if pair {
                    let indices = close(&kept, lambda.conj());
                    if in_span(&conjugate(v), &kept.eigenvectors, &indices) {
                        keep_positive(&mut kept, lambda, v, &indices);
                        continue;
                    }
                }
            }
            if !accurate(lambda, full) {
                return Err(ModalError::InaccurateMode);
            }
            kept.eigenvalues.push(lambda);
            kept.eigenvectors.push(v.to_vec());
            added += 1;
        }
    }
    Ok(kept)
}
