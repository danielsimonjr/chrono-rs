//! ChStaticLinearAnalysis and ChStaticNonLinearAnalysis at the current mesh geometry.
use super::{AnalysisError, LinearError, Mesh, Vec3};

/// Nonlinear equilibrium tests from ChStaticNonLinearAnalysis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StaticTolerance {
    /// Test force and constraint infinity norms before the next solve.
    Residual(f64),
    /// Test the weighted RMS displacement after a correction.
    Correction { relative: f64, absolute: f64 },
}

impl Default for StaticTolerance {
    fn default() -> Self {
        Self::Correction {
            relative: 1e-4,
            absolute: 1e-8,
        }
    }
}

impl StaticTolerance {
    pub(super) fn valid(self) -> bool {
        match self {
            Self::Residual(tol) => tol.is_finite() && tol > 0.,
            Self::Correction { relative, absolute } => {
                relative.is_finite() && relative >= 0. && absolute.is_finite() && absolute > 0.
            }
        }
    }
}

/// Static analysis at the current pose, with active node velocities cleared.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StaticAnalysis {
    Linear,
    Nonlinear {
        max_iterations: usize,
        tolerance: StaticTolerance,
    },
}

impl Default for StaticAnalysis {
    fn default() -> Self {
        Self::Nonlinear {
            max_iterations: 20,
            tolerance: StaticTolerance::default(),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct StaticReport {
    /// Number of tangent factorizations and correction solves.
    pub iterations: usize,
    /// True on a successful linear solve or a passing nonlinear test.
    /// Chrono retains the final finite iterate on iteration exhaustion.
    pub converged: bool,
    /// State position of active nodes, in mesh order.
    pub positions: Vec<Vec3>,
    /// World reaction on the first node in each node-node link.
    pub reactions: Vec<Vec3>,
}

impl Mesh {
    /// One linearized correction at the current geometry. The separate
    /// solve_static convenience method linearizes at reference geometry.
    pub fn do_static_linear(
        &mut self,
        links: &[[usize; 2]],
    ) -> Result<StaticReport, AnalysisError> {
        self.do_static_analysis(StaticAnalysis::Linear, links)
    }

    /// ChSystem::DoStaticNonlinear uses the default WRMS correction test.
    pub fn do_static_nonlinear(
        &mut self,
        max_iterations: usize,
        links: &[[usize; 2]],
    ) -> Result<StaticReport, AnalysisError> {
        self.do_static_analysis(
            StaticAnalysis::Nonlinear {
                max_iterations,
                tolerance: StaticTolerance::default(),
            },
            links,
        )
    }

    /// Solve the current deformed mesh with optional coincident XYZ nodes.
    /// Iteration exhaustion returns converged=false and the last valid
    /// state. Invalid input, factorization or element errors roll back.
    pub fn do_static_analysis(
        &mut self,
        analysis: StaticAnalysis,
        links: &[[usize; 2]],
    ) -> Result<StaticReport, AnalysisError> {
        if let StaticAnalysis::Nonlinear {
            max_iterations,
            tolerance,
        } = analysis
        {
            if max_iterations > 10_000 || !tolerance.valid() {
                return Err(LinearError::InvalidInput.into());
            }
        }
        self.validate_links(links)?;
        if !links.is_empty() {
            self.check_independent_links(links)?;
        }
        let (iterations, converged, reactions) = self.run_equilibrium(
            analysis,
            super::incremental::Finish::Retain,
            links,
            &[],
            &[],
            &mut [],
        )?;
        let positions = self
            .nodes
            .iter()
            .filter(|n| !n.fixed)
            .map(|n| n.position)
            .collect();
        Ok(StaticReport {
            iterations,
            converged,
            positions,
            reactions,
        })
    }
}
