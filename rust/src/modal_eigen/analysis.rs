//! `ChModalAnalysis` (ChModalAnalysis.h) with `ChModalAnalysisUndamped` and `ChModalAnalysisDamped`: the frequency
//! spans of a modal analysis, the matrices of a rigid system that `LoadMatrices` pastes, and the solve of the spans
//! with the Krylov-Schur eigensolvers of [super::search]. Frequencies in Hz.
use super::{search::KrylovSchurSolver, ModalError, ModalSolution, ModeRequest, SparseMatrix};
use crate::physics::{Error, System, SystemMatrix};

/// Most frequency spans of one analysis.
pub const MAX_FREQUENCY_SPANS: usize = 1024;

/// The settings of a `ChModalAnalysis`: frequency spans, the position clipping of the eigenvectors and the scaling
/// of the constraint Jacobian. The C++ verbose flag prints only; the port prints nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct ModalAnalysis {
    spans: Vec<ModeRequest>,
    clip_position_coords: bool,
    scale_cq: bool,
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
        &self,
        solver: &KrylovSchurSolver,
        m: &ModalMatrices,
    ) -> Result<ModalSolution, ModalError> {
        solver.solve_undamped(
            &m.m,
            &m.k,
            &m.cq,
            &self.spans,
            self.scale_cq,
            self.clip_position_coords,
        )
    }

    /// `ChModalAnalysisDamped::Solve` with the spans of the analysis on loaded matrices.
    pub fn solve_damped(
        &self,
        solver: &KrylovSchurSolver,
        m: &ModalMatrices,
    ) -> Result<ModalSolution, ModalError> {
        solver.solve_quadratic(
            &m.m,
            &m.r,
            &m.k,
            &m.cq,
            &self.spans,
            self.scale_cq,
            self.clip_position_coords,
        )
    }
}
