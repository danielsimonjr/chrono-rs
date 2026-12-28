//! The direct linear solvers of the system `[[H, Jᵀ], [J, -E]] (q, -λ) = (f, -b)`: ChDirectSolverLS with
//! ChSolverSparseLU and ChSolverSparseQR (Radu Serban, Project Chrono, BSD-3-Clause), including the bookkeeping of the
//! sparsity pattern, the call counters, the timers and the text that Chrono prints or writes to files.
use super::SolverType;
use crate::descriptor::{output, SystemDescriptor};
use crate::linear::{DirectSolver, LinearError, SparseQr};
use crate::sparsity::SparseMatrix;
use crate::timer::Timer;
use std::collections::BTreeMap;
use std::fmt::Write;

/// Largest system that a rank-deficient QR solve accepts: it works on a dense copy of the matrix.
pub const MAX_SINGULAR_QR: usize = 1024;
/// Default limit of the stored entries of the factors.
pub const DIRECT_LS_MAX_ENTRIES: usize = 2_000_000;

/// Factorization of a [DirectLs].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectKind {
    /// ChSolverSparseLU. A singular matrix fails.
    SparseLu,
    /// ChSolverSparseQR. A singular matrix gives the least-squares solution of least norm; C++ sets the unknowns of the
    /// dependent columns to zero instead, so the velocities agree and the multipliers of dependent rows differ.
    SparseQr,
}

impl DirectKind {
    /// ChSolver::GetType.
    pub const fn solver_type(self) -> SolverType {
        match self {
            Self::SparseLu => SolverType::SparseLu,
            Self::SparseQr => SolverType::SparseQr,
        }
    }
}

/// ChDirectSolverLS::MatrixSymmetryType. As in Chrono, the two solvers of this module factor the whole matrix and store
/// this value for a back-end that can use it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MatrixSymmetry {
    #[default]
    General,
    SymmetricPosDef,
    SymmetricIndef,
    StructuralSymmetric,
}

/// Eigen::ComputationInfo of the last factorization or solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ComputationInfo {
    Success,
    NumericalIssue,
    NoConvergence,
    InvalidInput,
}

impl ComputationInfo {
    /// ChDirectSolverLS::ComputationInfoString.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Success => "Success",
            Self::NumericalIssue => "NumericalIssue",
            Self::NoConvergence => "NoConvergence",
            Self::InvalidInput => "InvalidInput",
        }
    }
}

/// The four intervals of ChDirectSolverLS.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectTimer {
    SetupAssembly,
    SetupSolverCall,
    SolveAssembly,
    SolveSolverCall,
}

/// What a set-up did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SetupReport {
    /// Number of unknowns.
    pub size: usize,
    /// Stored entries of the matrix, explicit zeros included.
    pub nonzeros: usize,
    /// The pattern was analyzed: requested, or forced by a new size or a new number of stored entries.
    pub analyzed: bool,
    /// The sparsity pattern learner built the matrix pattern.
    pub learned: bool,
    /// Entries per row reserved from the sparsity estimate, when the learner is off.
    pub reserved: Option<usize>,
}

/// QR of a square real matrix that also solves singular systems.
#[derive(Clone, Debug)]
pub(super) enum QrFactor {
    Sparse(SparseQr),
    // The transposed matrix by columns.
    Dense(Vec<f64>),
}

impl QrFactor {
    pub(super) fn new(
        n: usize,
        entries: &[(usize, usize, f64)],
        max_entries: usize,
    ) -> Result<Self, LinearError> {
        let mut columns = vec![0.; n];
        for &(_, j, v) in entries {
            columns[j] = crate::math::hypot(columns[j], v);
        }
        let largest = columns.iter().copied().fold(0., f64::max);
        match SparseQr::from_triplets_with_limit(n, n, entries.iter().copied(), max_entries) {
            Ok(qr) => {
                // The sparse factorization has no column pivoting, so a nearly dependent column can pass. A solution that
                // grows past the rank threshold of Eigen, 40 n ε times the largest column, shows it.
                let probe: Vec<f64> = (0..n)
                    .map(|i| if (i * i + 3 * i) % 7 < 3 { 1. } else { -1. })
                    .collect();
                let size = |x: &[f64]| x.iter().fold(0., |r, &v| crate::math::hypot(r, v));
                let full_rank = qr.solve(&probe).is_ok_and(|fit| {
                    size(&fit.x) * largest * 40. * n as f64 * f64::EPSILON < size(&probe)
                });
                if full_rank {
                    return Ok(Self::Sparse(qr));
                }
            }
            Err(LinearError::RankDeficient) => {}
            Err(error) => return Err(error),
        }
        if n > MAX_SINGULAR_QR {
            return Err(LinearError::StorageLimit);
        }
        let mut transposed = vec![0.; n * n];
        for &(i, j, v) in entries {
            transposed[i * n + j] = v;
        }
        Ok(Self::Dense(transposed))
    }

    pub(super) fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        let n = rhs.len();
        let x = match self {
            Self::Sparse(qr) => qr.solve(rhs)?.x,
            Self::Dense(a) => crate::dense::constrained_correction(a, n, n, rhs, n * n)?.0,
        };
        if x.iter().all(|v| v.is_finite()) {
            Ok(x)
        } else {
            Err(LinearError::NumericalBreakdown)
        }
    }

    pub(super) fn is_rank_deficient(&self) -> bool {
        matches!(self, Self::Dense(_))
    }
}

#[derive(Debug)]
enum Factor {
    None,
    Empty,
    Lu,
    Qr(QrFactor),
}

/// The set-up between its assembly and its factorization.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Prepared {
    report: SetupReport,
    current: bool,
}

#[cfg(target_arch = "wasm32")]
impl Prepared {
    pub(crate) fn report(&self) -> SetupReport {
        self.report
    }
}

/// ChDirectSolverLS with the factorization of a [DirectKind].
///
/// [Self::setup] assembles and factors the matrix of a [SystemDescriptor] and [Self::solve] writes the unknowns back;
/// [Self::setup_current] and [Self::solve_current] use a matrix and a right-hand side given by the caller. The matrix keeps
/// its stored entries from one set-up to the next unless the pattern is learned or reserved again. A refused argument leaves
/// the solver and the system unchanged. After a failed factorization the calls are counted as in C++, the factors are gone
/// and a solve is refused; C++ writes the output of the failed solve into the system.
#[derive(Debug)]
pub struct DirectLs {
    kind: DirectKind,
    lock: bool,
    learner: bool,
    force_update: bool,
    permutation: bool,
    rhs_sparsity: bool,
    null_pivots: Option<f64>,
    symmetry: MatrixSymmetry,
    sparsity: f64,
    conditioning: f64,
    max_entries: usize,
    verbose: bool,
    write: Option<[String; 2]>,
    /// Text of SetupCurrent as compiled: the size of the last system descriptor (0 without one) instead of the size of
    /// the matrix.
    pub compiled_quirks: bool,
    matrix: Option<SparseMatrix>,
    rhs: Vec<f64>,
    solution: Vec<f64>,
    dim: usize,
    analyzed: Option<[usize; 2]>,
    setup_calls: u32,
    solve_calls: u32,
    timers: [Timer; 4],
    engine: Option<(Vec<[usize; 2]>, DirectSolver)>,
    factor: Factor,
    null_columns: Vec<usize>,
    info: ComputationInfo,
    log: String,
    files: BTreeMap<String, String>,
}

#[cfg(not(target_arch = "wasm32"))]
pub(super) fn clock() -> u64 {
    static ORIGIN: std::sync::OnceLock<std::time::Instant> = std::sync::OnceLock::new();
    ORIGIN
        .get_or_init(std::time::Instant::now)
        .elapsed()
        .as_nanos() as u64
}

// The host supplies the clock through DirectLs::timer_mut.
#[cfg(target_arch = "wasm32")]
pub(super) fn clock() -> u64 {
    0
}

fn entries(matrix: &SparseMatrix) -> Vec<(usize, usize, f64)> {
    matrix.entries().map(|(i, j, v, _)| (i, j, v)).collect()
}

pub(super) fn norm(x: impl Iterator<Item = f64>) -> f64 {
    x.fold(0., crate::math::hypot)
}

/// `x` as a C++ stream prints it with six significant digits.
pub(crate) fn general(x: f64) -> String {
    if x == 0. {
        return if x.is_sign_negative() { "-0" } else { "0" }.into();
    }
    if !x.is_finite() {
        return if x.is_nan() {
            "nan"
        } else if x > 0. {
            "inf"
        } else {
            "-inf"
        }
        .into();
    }
    let raw = format!("{x:.5e}");
    let (digits, exponent) = raw.split_once('e').unwrap_or((&raw, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    let trim = |s: &str| {
        if s.contains('.') {
            s.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            s.to_owned()
        }
    };
    if (-4..6).contains(&exponent) {
        trim(&format!("{x:.*}", (5 - exponent) as usize))
    } else {
        format!("{}e{exponent:+03}", trim(digits))
    }
}

/// ChDirectSolverLS::WriteMatrix: one-based coordinates of the nonzero values, and the last corner in any case.
fn matrix_file(matrix: &SparseMatrix) -> String {
    if matrix.rows() == 0 {
        return String::new();
    }
    let mut out = String::new();
    let last = (matrix.rows() - 1, matrix.columns() - 1);
    let mut corner = false;
    for (i, j, v, _) in matrix.entries() {
        if v != 0. || (i, j) == last {
            corner |= (i, j) == last;
            let _ = write!(out, "{} {} ", i + 1, j + 1);
            output::number(&mut out, v);
        }
    }
    if !corner {
        let _ = write!(out, "{} {} ", last.0 + 1, last.1 + 1);
        output::number(&mut out, 0.);
    }
    out
}

fn vector_file(values: &[f64]) -> String {
    let mut out = String::new();
    for &v in values {
        output::number(&mut out, v);
    }
    out
}

impl DirectLs {
    /// A solver with the Chrono defaults: no lock, the pattern learner on, a general matrix, conditioning factor 1.
    pub fn new(kind: DirectKind) -> Self {
        Self {
            kind,
            lock: false,
            learner: true,
            force_update: true,
            permutation: false,
            rhs_sparsity: false,
            null_pivots: None,
            symmetry: MatrixSymmetry::General,
            sparsity: 0.9,
            conditioning: 1.,
            max_entries: DIRECT_LS_MAX_ENTRIES,
            verbose: false,
            write: None,
            compiled_quirks: false,
            matrix: None,
            rhs: vec![],
            solution: vec![],
            dim: 0,
            analyzed: None,
            setup_calls: 0,
            solve_calls: 0,
            timers: [Timer::default(); 4],
            engine: None,
            factor: Factor::None,
            null_columns: vec![],
            info: ComputationInfo::Success,
            log: String::new(),
            files: BTreeMap::new(),
        }
    }

    pub fn kind(&self) -> DirectKind {
        self.kind
    }
    /// GetType, from which IsIterative (false), IsDirect (true) and SolveRequiresMatrix (false) follow.
    pub fn solver_type(&self) -> SolverType {
        self.kind.solver_type()
    }

    /// LockSparsityPattern: take the pattern as unchanged from call to call (default false).
    pub fn lock_sparsity_pattern(&mut self, lock: bool) {
        self.lock = lock;
    }
    pub fn is_sparsity_pattern_locked(&self) -> bool {
        self.lock
    }
    /// UseSparsityPatternLearner: find the exact pattern before the assembly (default true).
    pub fn use_sparsity_pattern_learner(&mut self, learner: bool) {
        self.learner = learner;
    }
    pub fn uses_sparsity_pattern_learner(&self) -> bool {
        self.learner
    }
    /// ForceSparsityPatternUpdate: learn the pattern again in the next analysis although it is locked. No effect with the
    /// learner off.
    pub fn force_sparsity_pattern_update(&mut self) {
        self.force_update = true;
    }
    /// SetSparsityEstimate: the fraction of zeros in the matrix, from 0 (dense) to 1 (default 0.9). It sets
    /// [SetupReport::reserved] when the learner is off. As in C++, 0 stands for the default.
    pub fn set_sparsity_estimate(&mut self, sparsity: f64) -> Result<(), LinearError> {
        if !(0. ..=1.).contains(&sparsity) {
            return Err(LinearError::InvalidInput);
        }
        self.sparsity = if sparsity > 0. { sparsity } else { 0.9 };
        Ok(())
    }
    pub fn sparsity_estimate(&self) -> f64 {
        self.sparsity
    }
    /// SetMatrixSymmetryType.
    pub fn set_matrix_symmetry_type(&mut self, symmetry: MatrixSymmetry) {
        self.symmetry = symmetry;
    }
    pub fn matrix_symmetry_type(&self) -> MatrixSymmetry {
        self.symmetry
    }
    /// UsePermutationVector: let the LU factor the matrix in the minimum degree order of its pattern (default false). The
    /// back-ends of Chrono_core store the flag and use their own order in any case.
    pub fn use_permutation_vector(&mut self, permutation: bool) {
        if self.permutation != permutation {
            self.engine = None;
            self.factor = Factor::None;
            self.analyzed = None;
        }
        self.permutation = permutation;
    }
    pub fn uses_permutation_vector(&self) -> bool {
        self.permutation
    }
    /// LeverageRhsSparsity: stored for a back-end that can use it, as in C++ (default false).
    pub fn leverage_rhs_sparsity(&mut self, leverage: bool) {
        self.rhs_sparsity = leverage;
    }
    pub fn leverages_rhs_sparsity(&self) -> bool {
        self.rhs_sparsity
    }
    /// EnableNullPivotDetection: the LU records in [Self::null_pivots] the columns without a pivot above the absolute
    /// `threshold`, in the units of the matrix, and fails if there is one. The C++ base class drops the threshold.
    pub fn enable_null_pivot_detection(
        &mut self,
        enable: bool,
        threshold: f64,
    ) -> Result<(), LinearError> {
        if !threshold.is_finite() || threshold < 0. {
            return Err(LinearError::InvalidInput);
        }
        self.null_pivots = enable.then_some(threshold);
        Ok(())
    }
    /// The threshold of the null pivot detection, if it is on.
    pub fn null_pivot_detection(&self) -> Option<f64> {
        self.null_pivots
    }
    /// Unknowns without a pivot in the last LU, in elimination order. Empty unless the detection is on.
    pub fn null_pivots(&self) -> &[usize] {
        &self.null_columns
    }
    /// SetConditioningFactor: scale of the mass block and the forces (default 1). Zero is refused.
    pub fn set_conditioning_factor(&mut self, factor: f64) -> Result<(), LinearError> {
        if !factor.is_finite() || factor == 0. {
            return Err(LinearError::InvalidInput);
        }
        self.conditioning = factor;
        Ok(())
    }
    pub fn conditioning_factor(&self) -> f64 {
        self.conditioning
    }
    /// Limit of the stored entries of the factors ([DIRECT_LS_MAX_ENTRIES] by default). A larger fill fails.
    pub fn set_max_entries(&mut self, max_entries: usize) -> Result<(), LinearError> {
        if max_entries == 0 {
            return Err(LinearError::InvalidInput);
        }
        self.max_entries = max_entries;
        self.engine = None;
        self.factor = Factor::None;
        self.analyzed = None;
        Ok(())
    }
    /// SetVerbose: describe each call in [Self::log].
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }
    pub fn is_verbose(&self) -> bool {
        self.verbose
    }
    /// EnableWrite: keep the text of the files `<directory>/LS_<frame>_A.dat`, `_F.dat`, `_b.dat` and `_x.dat` of
    /// [Self::setup] and [Self::solve] in [Self::files]. The caller stores them; C++ writes them to disk.
    pub fn enable_write(&mut self, enable: bool, frame: &str, directory: &str) {
        self.write = enable.then(|| [directory.to_owned(), frame.to_owned()]);
    }
    /// Path and contents of the files since [Self::enable_write], the last version of each path.
    pub fn files(&self) -> &BTreeMap<String, String> {
        &self.files
    }
    /// The text that C++ prints during the last set-up or solve: the verbose report and the error messages.
    pub fn log(&self) -> &str {
        &self.log
    }
    /// The status of the last factorization, as Eigen reports it.
    pub fn computation_info(&self) -> ComputationInfo {
        self.info
    }
    /// PrintErrorMessage of the solver for the last status.
    pub fn error_message(&self) -> &'static str {
        error_message(self.kind, self.info)
    }
    /// The QR found dependent columns: [Self::solution] is the least-squares solution of least norm.
    pub fn is_rank_deficient(&self) -> bool {
        matches!(&self.factor, Factor::Qr(qr) if qr.is_rank_deficient())
    }

    /// ResetTimers.
    pub fn reset_timers(&mut self) {
        self.timers.iter_mut().for_each(Timer::reset);
    }
    /// GetTimeSetup_Assembly, GetTimeSetup_SolverCall, GetTimeSolve_Assembly and GetTimeSolve_SolverCall: cumulative time
    /// in seconds since [Self::reset_timers].
    pub fn time(&self, timer: DirectTimer) -> f64 {
        self.timers[timer as usize]
            .read_at(clock())
            .map_or(0., |r| r.seconds)
    }
    /// GetNumSetupCalls.
    pub fn setup_calls(&self) -> u32 {
        self.setup_calls
    }
    /// GetNumSolveCalls.
    pub fn solve_calls(&self) -> u32 {
        self.solve_calls
    }

    /// GetMatrix and A: the matrix of the last set-up, or of [Self::set_matrix].
    pub fn matrix(&self) -> Option<&SparseMatrix> {
        self.matrix.as_ref()
    }
    /// Fill A for [Self::setup_current]. The matrix must be real and square.
    /// SparseLU accepts [SparseMatrix::default] for an empty system.
    pub fn set_matrix(&mut self, matrix: SparseMatrix) -> Result<(), LinearError> {
        if matrix.is_complex()
            || matrix.rows() != matrix.columns()
            || (matrix.rows() == 0 && self.kind != DirectKind::SparseLu)
        {
            return Err(LinearError::InvalidInput);
        }
        self.factor = Factor::None;
        self.matrix = Some(matrix);
        Ok(())
    }
    /// b.
    pub fn rhs(&self) -> &[f64] {
        &self.rhs
    }
    /// Fill b for [Self::solve_current].
    pub fn set_rhs(&mut self, rhs: &[f64]) -> Result<(), LinearError> {
        if rhs.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        self.rhs = rhs.to_vec();
        Ok(())
    }
    /// x of the last solve.
    pub fn solution(&self) -> &[f64] {
        &self.solution
    }

    pub(crate) fn timer_mut(&mut self, timer: DirectTimer) -> &mut Timer {
        &mut self.timers[timer as usize]
    }
    fn start(&mut self, timer: DirectTimer) {
        self.timer_mut(timer).start_at(clock(), false);
    }
    fn stop(&mut self, timer: DirectTimer) {
        // The clock never runs backward.
        let _ = self.timer_mut(timer).stop_at(clock());
    }

    /// Setup: assemble the matrix of `system` and factor it. With `analyze` the pattern is analyzed again; a new size or a
    /// new number of stored entries forces that. An empty system is refused. A singular matrix gives
    /// [LinearError::RankDeficient] from the LU.
    pub fn setup(
        &mut self,
        system: &SystemDescriptor,
        analyze: bool,
    ) -> Result<SetupReport, LinearError> {
        self.start(DirectTimer::SetupAssembly);
        let prepared = self.assemble(system, analyze);
        self.stop(DirectTimer::SetupAssembly);
        self.finish_setup(prepared?)
    }

    /// SetupCurrent: factor the matrix of [Self::set_matrix].
    pub fn setup_current(&mut self, analyze: bool) -> Result<SetupReport, LinearError> {
        self.start(DirectTimer::SetupAssembly);
        let prepared = self.prepare_current(analyze);
        self.stop(DirectTimer::SetupAssembly);
        self.finish_setup(prepared?)
    }

    fn finish_setup(&mut self, prepared: Prepared) -> Result<SetupReport, LinearError> {
        self.start(DirectTimer::SetupSolverCall);
        let result = self.factorize(prepared);
        self.stop(DirectTimer::SetupSolverCall);
        self.report_setup(prepared, result)
    }

    pub(crate) fn assemble(
        &mut self,
        system: &SystemDescriptor,
        analyze: bool,
    ) -> Result<Prepared, LinearError> {
        let n = system.active_dofs() + system.active_constraints();
        if n == 0 && self.kind != DirectKind::SparseLu {
            return Err(LinearError::InvalidInput);
        }
        let mut analyzed = analyze || self.analyzed.is_none_or(|a| a[0] != n);
        let learned = self.learner && analyzed && (self.force_update || !self.lock);
        let reserve = !self.learner && analyzed && (self.setup_calls == 0 || !self.lock);
        let mut matrix = if n == 0 {
            SparseMatrix::default()
        } else {
            system.matrix(self.conditioning)?
        };
        if let Some(old) = self.matrix.as_ref().filter(|_| !learned && !reserve) {
            // The matrix keeps its stored entries, and only gains new ones.
            for (i, j, ..) in old.entries().filter(|&(i, j, ..)| i < n && j < n) {
                matrix.set_element(i, j, 0., 0., false)?;
            }
        }
        if learned {
            self.force_update = false;
        }
        let nonzeros = matrix.entries().len();
        analyzed |= self.analyzed.is_none_or(|a| a[1] != nonzeros);
        self.dim = n;
        self.write_file("A", || matrix_file(&matrix));
        self.matrix = Some(matrix);
        Ok(Prepared {
            report: SetupReport {
                size: n,
                nonzeros,
                analyzed,
                learned,
                reserved: reserve.then_some((n as f64 * (1. - self.sparsity)) as usize),
            },
            current: false,
        })
    }

    pub(crate) fn prepare_current(&mut self, analyze: bool) -> Result<Prepared, LinearError> {
        let matrix = self.matrix.as_ref().ok_or(LinearError::InvalidInput)?;
        let shape = [matrix.rows(), matrix.entries().len()];
        Ok(Prepared {
            report: SetupReport {
                size: shape[0],
                nonzeros: shape[1],
                analyzed: analyze || self.analyzed != Some(shape),
                learned: false,
                reserved: None,
            },
            current: true,
        })
    }

    /// FactorizeMatrix.
    pub(crate) fn factorize(&mut self, prepared: Prepared) -> Result<(), LinearError> {
        self.factor = Factor::None;
        self.null_columns.clear();
        let matrix = self.matrix.as_ref().ok_or(LinearError::InvalidInput)?;
        let n = matrix.rows();
        let entries = entries(matrix);
        match self.kind {
            DirectKind::SparseQr => {
                self.factor = Factor::Qr(QrFactor::new(n, &entries, self.max_entries)?);
            }
            DirectKind::SparseLu if n == 0 => {
                self.engine = None;
                self.factor = Factor::Empty;
            }
            DirectKind::SparseLu => {
                let pattern: Vec<[usize; 2]> = entries.iter().map(|&(i, j, _)| [i, j]).collect();
                let known = !prepared.report.analyzed
                    && self.engine.as_ref().is_some_and(|(p, _)| *p == pattern);
                if !known {
                    self.engine = None;
                    let order = if self.permutation {
                        let pairs = pattern.iter().map(|&[i, j]| (i, j));
                        Some(crate::linear::minimum_degree_order(n, pairs)?)
                    } else {
                        None
                    };
                    let solver = DirectSolver::analyze_ordered(
                        n,
                        &pattern,
                        self.max_entries,
                        false,
                        order.as_deref(),
                    )?;
                    self.engine = Some((pattern, solver));
                }
                let (_, solver) = self.engine.as_mut().ok_or(LinearError::InvalidInput)?;
                let values: Vec<f64> = entries.iter().map(|&(_, _, v)| v).collect();
                let report = solver.factor(&values, self.null_pivots.unwrap_or(0.))?;
                if !report.null_pivots.is_empty() {
                    if self.null_pivots.is_some() {
                        self.null_columns = report.null_pivots;
                    }
                    return Err(LinearError::RankDeficient);
                }
                self.factor = Factor::Lu;
            }
        }
        Ok(())
    }

    pub(crate) fn report_setup(
        &mut self,
        prepared: Prepared,
        result: Result<(), LinearError>,
    ) -> Result<SetupReport, LinearError> {
        let report = prepared.report;
        self.info = if result.is_ok() {
            ComputationInfo::Success
        } else {
            ComputationInfo::NumericalIssue
        };
        if report.analyzed {
            self.analyzed = result.is_ok().then_some([report.size, report.nonzeros]);
        }
        let mut log = String::new();
        if result.is_err() {
            let name = match self.kind {
                DirectKind::SparseLu => "SparseLU",
                DirectKind::SparseQr => "SparseQR",
            };
            let _ = writeln!(
                log,
                "{name} FACTORIZE failed with error code {}",
                self.info.as_str()
            );
        }
        if !prepared.current {
            if let Some(matrix) = self.matrix.take() {
                self.write_file("F", || matrix_file(&matrix));
                self.matrix = Some(matrix);
            }
        }
        if self.verbose {
            let size = if prepared.current && self.compiled_quirks {
                self.dim
            } else {
                report.size
            };
            let _ = writeln!(
                log,
                "  Solver setup [{}] n = {size}  nnz = {}",
                self.setup_calls, report.nonzeros
            );
            if !prepared.current {
                for (name, value) in [
                    ("analyze?        ", report.analyzed),
                    ("use learner?    ", self.learner),
                    ("pattern locked? ", self.lock),
                    ("call learner?   ", report.learned),
                    ("call reserve?   ", report.reserved.is_some()),
                ] {
                    let _ = writeln!(log, "     {name}{}", u8::from(value));
                }
                for (name, timer) in [
                    ("matrix:   ", DirectTimer::SetupAssembly),
                    ("analyze+factorize: ", DirectTimer::SetupSolverCall),
                ] {
                    let kind = if timer == DirectTimer::SetupAssembly {
                        "assembly "
                    } else {
                        ""
                    };
                    let _ = writeln!(
                        log,
                        "     timer {kind}{name}{} s",
                        general(self.time(timer))
                    );
                }
            }
        }
        self.setup_calls = self.setup_calls.saturating_add(1);
        if result.is_err() {
            let call = if prepared.current {
                " SetupCurrent()"
            } else {
                " setup"
            };
            let _ = writeln!(log, "Solver{call} failed\n{}", self.error_message());
        }
        self.log = log;
        result.map(|()| report)
    }

    fn write_file(&mut self, name: &str, text: impl FnOnce() -> String) {
        if let Some([directory, frame]) = &self.write {
            self.files
                .insert(format!("{directory}/LS_{frame}_{name}.dat"), text());
        }
    }

    /// Solve: assemble the right-hand side of `system`, substitute, and write the state and the multipliers. The system must
    /// have the size of the last set-up, which must have succeeded.
    pub fn solve(&mut self, system: &mut SystemDescriptor) -> Result<(), LinearError> {
        self.start(DirectTimer::SolveAssembly);
        let ready = self.load_rhs(system);
        self.stop(DirectTimer::SolveAssembly);
        ready?;
        self.start(DirectTimer::SolveSolverCall);
        let result = self.substitute();
        self.stop(DirectTimer::SolveSolverCall);
        result?;
        self.start(DirectTimer::SolveAssembly);
        let result = self.scatter(system);
        self.stop(DirectTimer::SolveAssembly);
        result
    }

    /// SolveCurrent: solve for the right-hand side of [Self::set_rhs]. The result is [Self::solution].
    pub fn solve_current(&mut self) -> Result<(), LinearError> {
        self.start(DirectTimer::SolveSolverCall);
        let result = self.substitute();
        self.stop(DirectTimer::SolveSolverCall);
        result?;
        self.report_solve(true);
        Ok(())
    }

    fn factored_size(&self) -> Option<usize> {
        match self.factor {
            Factor::None => None,
            _ => self.matrix.as_ref().map(SparseMatrix::rows),
        }
    }

    pub(crate) fn load_rhs(&mut self, system: &SystemDescriptor) -> Result<(), LinearError> {
        if self.factored_size() != Some(system.active_dofs() + system.active_constraints()) {
            return Err(LinearError::InvalidInput);
        }
        self.rhs = system.rhs(self.conditioning)?;
        let rhs = std::mem::take(&mut self.rhs);
        self.write_file("b", || vector_file(&rhs));
        self.rhs = rhs;
        Ok(())
    }

    /// SolveSystem.
    pub(crate) fn substitute(&mut self) -> Result<(), LinearError> {
        if self.factored_size() != Some(self.rhs.len()) {
            return Err(LinearError::InvalidInput);
        }
        self.solution = match (&self.factor, &self.engine) {
            (Factor::Empty, _) => Vec::new(),
            (Factor::Qr(qr), _) => qr.solve(&self.rhs)?,
            (Factor::Lu, Some((_, solver))) => solver.solve(&self.rhs, false)?.x,
            _ => return Err(LinearError::InvalidInput),
        };
        Ok(())
    }

    pub(crate) fn scatter(&mut self, system: &mut SystemDescriptor) -> Result<(), LinearError> {
        system.set_unknowns(&self.solution, self.conditioning)?;
        let solution = std::mem::take(&mut self.solution);
        self.write_file("x", || vector_file(&solution));
        self.solution = solution;
        self.report_solve(false);
        Ok(())
    }

    /// Euclidean norm of `b - A x` of the last solve.
    pub fn residual_norm(&self) -> Option<f64> {
        let matrix = self.matrix.as_ref()?;
        if self.rhs.len() != matrix.rows() || self.solution.len() != matrix.rows() {
            return None;
        }
        let mut residual = self.rhs.clone();
        for (i, j, v, _) in matrix.entries() {
            residual[i] -= v * self.solution[j];
        }
        Some(norm(residual.into_iter()))
    }

    pub(crate) fn report_solve(&mut self, current: bool) {
        self.log.clear();
        if self.verbose {
            let indent = if current { " " } else { "  " };
            let residual = general(self.residual_norm().unwrap_or(f64::NAN));
            let _ = writeln!(
                self.log,
                "{indent}Solver solve [{}]  |residual| = {residual}",
                self.solve_calls
            );
        }
        self.solve_calls = self.solve_calls.saturating_add(1);
    }
}

pub(super) fn error_message(kind: DirectKind, info: ComputationInfo) -> &'static str {
    match (info, kind) {
        (ComputationInfo::Success, _) => "computation was successful",
        (ComputationInfo::NumericalIssue, DirectKind::SparseLu) => {
            "LU factorization reported a problem, zero diagonal for instance"
        }
        (ComputationInfo::NumericalIssue, DirectKind::SparseQr) => {
            "QR factorization reported a problem"
        }
        (ComputationInfo::InvalidInput, _) => {
            "inputs are invalid, or the algorithm has been improperly called"
        }
        (ComputationInfo::NoConvergence, _) => "",
    }
}
