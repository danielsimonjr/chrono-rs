//! ChStaticNonLinearRheonomicAnalysis with automatic or prescribed motion.
mod automatic;
use super::{
    equilibrium::Finish, AnalysisError, LinearError, Mesh, StaticAnalysis, StaticTolerance, Vec3,
};
pub use automatic::AutomaticReport;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RheonomicSettings {
    pub max_iterations: usize,
    pub tolerance: StaticTolerance,
}

impl Default for RheonomicSettings {
    fn default() -> Self {
        Self {
            max_iterations: 20,
            tolerance: StaticTolerance::default(),
        }
    }
}

/// Translational motion of one active XYZ node in world coordinates.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NodeMotion {
    pub velocity: Vec3,
    pub acceleration: Vec3,
}

#[derive(Clone, Debug, PartialEq)]
pub struct RheonomicReport {
    /// Number of solves. A successful residual check skips the solve.
    pub iterations: usize,
    pub calls: usize,
    pub converged: bool,
    pub positions: Vec<Vec3>,
    pub reactions: Vec<Vec3>,
    /// The final prescribed velocity and acceleration. Velocities also
    /// persist on the nodes. Accelerations belong to this analysis.
    pub motion: Vec<NodeMotion>,
}

impl Mesh {
    /// ChSystem convenience method with WRMS correction convergence.
    pub fn do_static_nonlinear_rheonomic(
        &mut self,
        max_iterations: usize,
        links: &[[usize; 2]],
        on_iteration: impl FnMut(usize, &[Vec3], &[Vec3]) -> Result<Vec<NodeMotion>, AnalysisError>,
    ) -> Result<RheonomicReport, AnalysisError> {
        self.do_rheonomic_static(
            RheonomicSettings {
                max_iterations,
                ..Default::default()
            },
            links,
            on_iteration,
        )
    }

    /// Prescribe motion at each Newton iteration. The callback receives a
    /// zero-based iteration, active positions in mesh order and the current
    /// reactions on the first node of each link. Return one motion per
    /// active node. Failure discards the entire trial mesh.
    pub fn do_rheonomic_static(
        &mut self,
        settings: RheonomicSettings,
        links: &[[usize; 2]],
        mut on_iteration: impl FnMut(usize, &[Vec3], &[Vec3]) -> Result<Vec<NodeMotion>, AnalysisError>,
    ) -> Result<RheonomicReport, AnalysisError> {
        let mut run = RheonomicRun::new(self, settings, links)?;
        while !run.complete() {
            let state = &run.report;
            let motion = on_iteration(state.calls, &state.positions, &state.reactions)?;
            run.advance(motion)?;
        }
        run.finish(self)
    }
}

pub(crate) struct RheonomicRun {
    trial: Mesh,
    settings: RheonomicSettings,
    links: Vec<[usize; 2]>,
    pub(crate) report: RheonomicReport,
}

impl RheonomicRun {
    pub(crate) fn new(
        mesh: &Mesh,
        settings: RheonomicSettings,
        links: &[[usize; 2]],
    ) -> Result<Self, AnalysisError> {
        if settings.max_iterations > 10_000
            || !settings.tolerance.valid()
            || mesh.nodes.is_empty()
            || links.len() > mesh.nodes.len()
        {
            return Err(LinearError::InvalidInput.into());
        }
        mesh.validate_links(links)?;
        if !links.is_empty() {
            mesh.check_independent_links(links)?;
        }
        let mut trial = mesh.clone();
        let mut positions = Vec::new();
        for node in trial.nodes.iter_mut().filter(|n| !n.fixed) {
            positions.push(node.position);
            node.velocity = Vec3::ZERO;
        }
        Ok(Self {
            trial,
            settings,
            links: links.to_vec(),
            report: RheonomicReport {
                calls: 0,
                iterations: 0,
                converged: false,
                motion: vec![NodeMotion::default(); positions.len()],
                positions,
                reactions: vec![Vec3::ZERO; links.len()],
            },
        })
    }

    fn complete(&self) -> bool {
        self.report.converged || self.report.calls >= self.settings.max_iterations
    }

    pub(crate) fn advance(&mut self, motion: Vec<NodeMotion>) -> Result<(), AnalysisError> {
        if self.complete()
            || motion.len() != self.report.positions.len()
            || !motion
                .iter()
                .all(|m| m.velocity.is_finite() && m.acceleration.is_finite())
        {
            return Err(LinearError::InvalidInput.into());
        }
        for (node, rates) in self
            .trial
            .nodes
            .iter_mut()
            .filter(|n| !n.fixed)
            .zip(&motion)
        {
            node.velocity = rates.velocity;
        }
        let tolerance = self.settings.tolerance;
        let (count, passed, reactions) = self.trial.run_equilibrium(
            StaticAnalysis::Nonlinear {
                max_iterations: 1,
                tolerance,
            },
            Finish::Rheonomic {
                initial: &self.report.reactions,
                motion: &motion,
            },
            &self.links,
            &[],
            &[],
            &mut [],
        )?;
        self.report.iterations += count;
        self.report.calls += 1;
        // The C++ correction test also requires a zero-based index > 3.
        self.report.converged =
            passed && (matches!(tolerance, StaticTolerance::Residual(_)) || self.report.calls >= 5);
        self.report.positions.clear();
        self.report.positions.extend(
            self.trial
                .nodes
                .iter()
                .filter(|n| !n.fixed)
                .map(|n| n.position),
        );
        self.report.reactions = reactions;
        self.report.motion = motion;
        Ok(())
    }

    pub(crate) fn finish(self, mesh: &mut Mesh) -> Result<RheonomicReport, AnalysisError> {
        if !self.complete() {
            return Err(LinearError::InvalidInput.into());
        }
        *mesh = self.trial;
        Ok(self.report)
    }
}
