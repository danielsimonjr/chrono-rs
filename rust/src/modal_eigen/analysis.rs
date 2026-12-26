//! `ChModalAnalysis` (ChModalAnalysis.h) with `ChModalAnalysisUndamped` and `ChModalAnalysisDamped`: the frequency
//! spans of a modal analysis, the matrices of a rigid system that `LoadMatrices` pastes, and the solve of the spans
//! with the Krylov-Schur eigensolvers of [super::search]. Frequencies in Hz, times in s.
//!
//! The crate has no clock: [ModalAnalysis::set_clock] gives one to a native caller, and [ModalAnalysis::timed_solve] stops
//! at each reading until its caller brings the time.
use super::{
    search::{KrylovSchurSolver, LanczosSolver},
    ModalError, ModalSolution, ModeRequest, SparseMatrix,
};
use crate::physics::{Error, System, SystemMatrix};
use crate::timer::{run_now, Clock, TimedStep, Timer};

/// Most frequency spans of one analysis.
pub const MAX_FREQUENCY_SPANS: usize = 1024;

/// The settings of a `ChModalAnalysis`: frequency spans, the position clipping of the eigenvectors and the scaling
/// of the constraint Jacobian, with the cumulative timers. The text that the verbose C++ prints is in [Self::report].
#[derive(Clone, Debug)]
pub struct ModalAnalysis {
    spans: Vec<ModeRequest>,
    clip_position_coords: bool,
    scale_cq: bool,
    clock: Option<fn() -> u64>,
    // Matrix assembly, eigensolver and postprocessing.
    timers: [Timer; 3],
    verbose: bool,
    report: String,
}

/// The modes that `ChModalAnalysisUndamped::Solve(assembly)` and `ChModalAnalysisDamped::Solve(assembly)` give.
#[derive(Clone, Debug)]
pub struct SystemModes {
    pub modes: ModalSolution,
    /// The natural frequency of each mode in Hz.
    pub frequencies: Vec<f64>,
}

/// The matrices that `ChModalAnalysis::LoadMatrices` pastes: stiffness, damping and mass of the active variables,
/// and the constraint Jacobian.
#[derive(Clone, Debug)]
pub struct ModalMatrices {
    pub k: SparseMatrix,
    pub r: SparseMatrix,
    pub m: SparseMatrix,
    pub cq: SparseMatrix,
}

/// What [ModalAnalysis::timed_solve] solves: `Solve(assembly)` or `Solve(K, R, M, Cq)`, which has no matrix assembly.
#[derive(Debug)]
pub enum ModalInput {
    System(Box<System>),
    Matrices(ModalMatrices),
}

enum Source<'a> {
    System(&'a System),
    Matrices(&'a ModalMatrices),
}

fn sparse(matrix: SystemMatrix) -> Result<SparseMatrix, ModalError> {
    SparseMatrix::from_triplets(matrix.rows, matrix.cols, matrix.entries)
}

impl ModalAnalysis {
    /// `ChModalAnalysis(n_lower_modes, base_freq, scaleCq, verbose)`: one span of `n_lower_modes` modes around
    /// `base_freq` Hz; position clipping on, as the C++ starts. None for a frequency that is not finite.
    pub fn new(n_lower_modes: usize, base_freq: f64, scale_cq: bool) -> Option<Self> {
        Self::with_spans(
            vec![ModeRequest {
                count: n_lower_modes,
                frequency: base_freq,
            }],
            scale_cq,
        )
    }

    /// `ChModalAnalysis(freq_spans, scaleCq, verbose)`. None for no span, more than [MAX_FREQUENCY_SPANS] or a
    /// frequency that is not finite.
    pub fn with_spans(spans: Vec<ModeRequest>, scale_cq: bool) -> Option<Self> {
        (!spans.is_empty()
            && spans.len() <= MAX_FREQUENCY_SPANS
            && spans.iter().all(|s| s.frequency.is_finite()))
        .then_some(Self {
            spans,
            clip_position_coords: true,
            scale_cq,
            clock: None,
            timers: Default::default(),
            verbose: false,
            report: String::new(),
        })
    }

    /// `ChModalAnalysis::GetNumRequestedModes`: the sum of the mode counts of the spans (saturating).
    pub fn num_requested_modes(&self) -> usize {
        self.spans.iter().fold(0, |n, s| n.saturating_add(s.count))
    }

    /// `ChModalAnalysis::GetFrequencySpans`.
    pub fn frequency_spans(&self) -> &[ModeRequest] {
        &self.spans
    }

    /// `ChModalAnalysis::SetClipPositionCoords`: keep only the position part of each eigenvector.
    pub fn set_clip_position_coords(&mut self, clip: bool) {
        self.clip_position_coords = clip;
    }

    /// The position clipping (`m_clip_position_coords`), on by default.
    pub fn clip_position_coords(&self) -> bool {
        self.clip_position_coords
    }

    /// `m_scale_Cq`.
    pub fn scale_cq(&self) -> bool {
        self.scale_cq
    }

    /// The clock of the timers in ns, or none, with which they stay at 0.
    pub fn set_clock(&mut self, clock: Option<fn() -> u64>) {
        self.clock = clock;
    }

    /// `ChModalAnalysis::GetTimeMatrixAssembly`: the cumulative time of the matrix assembly of [Self::solve_system].
    pub fn time_matrix_assembly(&self) -> f64 {
        self.time(0)
    }

    /// `ChModalAnalysis::GetTimeEigenSolver`: the cumulative time of the eigensolver.
    pub fn time_eigen_solver(&self) -> f64 {
        self.time(1)
    }

    /// `ChModalAnalysis::GetTimeSolutionPostProcessing`: the cumulative time in which the frequencies are made of the
    /// eigenvalues.
    pub fn time_solution_post_processing(&self) -> f64 {
        self.time(2)
    }

    fn time(&self, timer: usize) -> f64 {
        // A solve leaves no timer running.
        self.timers[timer].read_at(0).map_or(0., |r| r.seconds)
    }

    /// The `verbose` argument of the constructors (`m_verbose`), off by default: collect the text that the eigensolver
    /// prints for each solve.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    pub fn verbose(&self) -> bool {
        self.verbose
    }

    /// The text of the last solve; empty unless it was verbose. As with `ChModalAnalysis::VerboseGuard`, the setting ends
    /// with the solve: another call of the same solver collects nothing.
    pub fn report(&self) -> &str {
        &self.report
    }

    /// `Solve(assembly)` of ChModalAnalysisUndamped or, with `damped`, of ChModalAnalysisDamped: [Self::load_matrices],
    /// the modes of the spans and their frequencies, each with its timer. A system without matrices gives
    /// [ModalError::InvalidInput].
    pub fn solve_system(
        &mut self,
        system: &System,
        solver: &KrylovSchurSolver,
        damped: bool,
    ) -> Result<SystemModes, ModalError> {
        self.solve(Source::System(system), solver, damped)
    }

    fn solve(
        &mut self,
        source: Source<'_>,
        solver: &KrylovSchurSolver,
        damped: bool,
    ) -> Result<SystemModes, ModalError> {
        let clock = Clock::native(self.clock);
        run_now(self.run(source, solver, damped, clock)).unwrap_or(Err(ModalError::InvalidInput))
    }

    /// The solve of `input` with the clock of the caller, for a target without one: see [TimedStep]. The analysis and the
    /// input come back at the end.
    pub fn timed_solve(
        mut self,
        input: ModalInput,
        solver: KrylovSchurSolver,
        damped: bool,
    ) -> TimedStep<(Self, ModalInput), Result<SystemModes, ModalError>> {
        TimedStep::new(|time| async move {
            let source = match &input {
                ModalInput::System(system) => Source::System(system),
                ModalInput::Matrices(matrices) => Source::Matrices(matrices),
            };
            let modes = self
                .run(source, &solver, damped, Clock::manual(&time))
                .await;
            ((self, input), modes)
        })
    }

    // Times of an assembly that the source does not need are not read, as in the C++.
    async fn run(
        &mut self,
        source: Source<'_>,
        solver: &KrylovSchurSolver,
        damped: bool,
        mut clock: Clock,
    ) -> Option<Result<SystemModes, ModalError>> {
        self.report.clear();
        let loaded;
        let mut now = clock.now().await?;
        let matrices = match source {
            Source::Matrices(m) => Some(m),
            Source::System(system) => {
                loaded = Self::load_matrices(system).ok();
                now = self.lap(0, now, &mut clock).await?;
                loaded.as_ref()
            }
        };
        let Some(m) = matrices else {
            return Some(Err(ModalError::InvalidInput));
        };
        let mut log = self.verbose.then(String::new);
        let flags = [self.scale_cq, self.clip_position_coords];
        let modes = if damped {
            solver.quadratic_with_log([&m.m, &m.r, &m.k, &m.cq], &self.spans, flags, &mut log)
        } else {
            solver.undamped_with_log([&m.m, &m.k, &m.cq], &self.spans, flags, &mut log)
        };
        self.report = log.unwrap_or_default();
        now = self.lap(1, now, &mut clock).await?;
        let modes = modes.map(|modes| SystemModes {
            frequencies: if damped {
                KrylovSchurSolver::natural_frequencies(&modes.eigenvalues)
            } else {
                LanczosSolver::natural_frequencies(&modes.eigenvalues)
            },
            modes,
        });
        self.lap(2, now, &mut clock).await?;
        Some(modes)
    }

    // Add the interval since `start` to a timer, and give its end.
    async fn lap(&mut self, timer: usize, start: u64, clock: &mut Clock) -> Option<u64> {
        let now = clock.now().await?;
        self.timers[timer].start_at(start, false);
        self.timers[timer].stop_at(now)?;
        Some(now)
    }

    /// `ChModalAnalysis::LoadMatrices` of the rigid world of `system`: K and R from the KRM blocks (zero for rigid
    /// bodies, with the structure of the mass matrix), M and Cq, as [System::stiffness_matrix],
    /// [System::damping_matrix], [System::mass_matrix] and [System::constraint_jacobian_matrix] give them; their
    /// refusals pass through.
    pub fn load_matrices(system: &System) -> Result<ModalMatrices, Error> {
        let convert = |m: SystemMatrix| sparse(m).map_err(|_| Error::InvalidEnvironment);
        Ok(ModalMatrices {
            k: convert(system.stiffness_matrix()?)?,
            r: convert(system.damping_matrix()?)?,
            m: convert(system.mass_matrix()?)?,
            cq: convert(system.constraint_jacobian_matrix()?)?,
        })
    }

    /// `ChModalAnalysisUndamped::Solve` with the spans of the analysis on loaded matrices.
    pub fn solve_undamped(
        &mut self,
        solver: &KrylovSchurSolver,
        m: &ModalMatrices,
    ) -> Result<ModalSolution, ModalError> {
        let modes = self.solve(Source::Matrices(m), solver, false);
        modes.map(|m| m.modes)
    }

    /// `ChModalAnalysisDamped::Solve` with the spans of the analysis on loaded matrices.
    pub fn solve_damped(
        &mut self,
        solver: &KrylovSchurSolver,
        m: &ModalMatrices,
    ) -> Result<ModalSolution, ModalError> {
        let modes = self.solve(Source::Matrices(m), solver, true);
        modes.map(|m| m.modes)
    }
}
