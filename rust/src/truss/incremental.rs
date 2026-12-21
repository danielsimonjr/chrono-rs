//! ChStaticNonLinearAnalysisIncremental with user-defined nodal loads.
use super::{AnalysisError, Error, LinearError, Mesh, StaticAnalysis, StaticTolerance, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IncrementalSettings {
    pub incremental_steps: usize,
    pub max_iterations: usize,
    pub tolerance: StaticTolerance,
    pub damping: f64,
    /// Mirrors the stored C++ flag. ChStaticAnalysis.cpp unconditionally
    /// executes its line search, even after SetAdaptiveNewtonOFF.
    pub adaptive_newton: bool,
    /// Halving first becomes possible when the iteration exceeds this index.
    pub initial_delay: usize,
    pub growth_tolerance: f64,
}

impl Default for IncrementalSettings {
    fn default() -> Self {
        Self {
            incremental_steps: 6,
            max_iterations: 5,
            tolerance: StaticTolerance::default(),
            damping: 1.,
            adaptive_newton: true,
            initial_delay: 1,
            growth_tolerance: 1.,
        }
    }
}

impl IncrementalSettings {
    fn valid(self) -> bool {
        (1..=1000).contains(&self.incremental_steps)
            && self.max_iterations <= 10_000 / self.incremental_steps
            && self.initial_delay <= i32::MAX as usize
            && self.tolerance.valid()
            && self.damping.is_finite()
            && self.damping > 0.
            && self.growth_tolerance.is_finite()
            && self.growth_tolerance > 0.
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IncrementStatus {
    pub scale: f64,
    /// Correction solves. Each reduction also consumes an iteration.
    pub iterations: usize,
    pub reductions: usize,
    pub converged: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct IncrementalReport {
    pub increments: Vec<IncrementStatus>,
    pub positions: Vec<Vec3>,
    pub reactions: Vec<Vec3>,
}

impl Mesh {
    /// Apply the requested load increments, carrying both position and
    /// multipliers forward. The callback receives scale, zero-based index,
    /// active XYZ positions and current link reactions. Return sparse edits
    /// to absolute nodal loads. A failed callback or solve leaves the mesh
    /// untouched. Iteration exhaustion is reported per load increment.
    pub fn do_incremental_static(
        &mut self,
        settings: IncrementalSettings,
        links: &[[usize; 2]],
        mut on_load: impl FnMut(
            f64,
            usize,
            &[Vec3],
            &[Vec3],
        ) -> Result<Vec<(usize, Vec3)>, AnalysisError>,
    ) -> Result<IncrementalReport, AnalysisError> {
        let mut run = IncrementalRun::new(self, settings, links)?;
        for i in 0..settings.incremental_steps {
            let edits = on_load(run.scale(), i, &run.report.positions, &run.report.reactions)?;
            run.advance(&edits)?;
        }
        run.finish(self)
    }
}

pub(crate) struct IncrementalRun {
    trial: Mesh,
    settings: IncrementalSettings,
    links: Vec<[usize; 2]>,
    pub(crate) report: IncrementalReport,
}

impl IncrementalRun {
    pub(crate) fn new(
        mesh: &Mesh,
        settings: IncrementalSettings,
        links: &[[usize; 2]],
    ) -> Result<Self, AnalysisError> {
        if !settings.valid() || mesh.nodes.is_empty() || links.len() > mesh.nodes.len() {
            return Err(LinearError::InvalidInput.into());
        }
        mesh.validate_links(links)?;
        if !links.is_empty() {
            mesh.check_independent_links(links)?;
        }
        Ok(Self {
            trial: mesh.clone(),
            settings,
            links: links.to_vec(),
            report: IncrementalReport {
                increments: Vec::with_capacity(settings.incremental_steps),
                positions: mesh
                    .nodes
                    .iter()
                    .filter(|n| !n.fixed)
                    .map(|n| n.position)
                    .collect(),
                reactions: vec![Vec3::ZERO; links.len()],
            },
        })
    }

    pub(crate) fn scale(&self) -> f64 {
        (self.report.increments.len() + 1) as f64 / self.settings.incremental_steps as f64
    }

    pub(crate) fn advance(&mut self, edits: &[(usize, Vec3)]) -> Result<(), AnalysisError> {
        if self.report.increments.len() >= self.settings.incremental_steps
            || edits.len() > self.trial.nodes.len()
        {
            return Err(LinearError::InvalidInput.into());
        }
        let mut seen = vec![false; self.trial.nodes.len()];
        for &(id, load) in edits {
            if id >= seen.len() || seen[id] {
                return Err(Error::InvalidNode.into());
            }
            seen[id] = true;
            self.trial.set_load(id, load)?;
        }
        let mut search = LineSearch {
            settings: self.settings,
            factor: self.settings.damping,
            initial: &self.report.reactions,
            reductions: 0,
            norm: 0.,
            step: Vec::new(),
        };
        let analysis = StaticAnalysis::Nonlinear {
            max_iterations: self.settings.max_iterations,
            tolerance: self.settings.tolerance,
        };
        let (count, converged, reactions) = self.trial.run_equilibrium(
            analysis,
            Finish::Increment(&mut search),
            &self.links,
            &[],
            &[],
            &mut [],
        )?;
        self.report.increments.push(IncrementStatus {
            scale: self.scale(),
            iterations: count - search.reductions,
            reductions: search.reductions,
            converged,
        });
        self.report.positions.clear();
        self.report.positions.extend(
            self.trial
                .nodes
                .iter()
                .filter(|n| !n.fixed)
                .map(|n| n.position),
        );
        self.report.reactions = reactions;
        Ok(())
    }

    pub(crate) fn finish(self, mesh: &mut Mesh) -> Result<IncrementalReport, AnalysisError> {
        if self.report.increments.len() != self.settings.incremental_steps {
            return Err(LinearError::InvalidInput.into());
        }
        *mesh = self.trial;
        Ok(self.report)
    }
}

pub(super) enum Finish<'a, 'b> {
    Strict,
    Retain,
    Increment(&'a mut LineSearch<'b>),
}

pub(super) struct LineSearch<'a> {
    settings: IncrementalSettings,
    pub initial: &'a [Vec3],
    factor: f64,
    norm: f64,
    reductions: usize,
    step: Vec<f64>,
}

impl LineSearch<'_> {
    pub fn apply(&mut self, dx: &mut [f64]) {
        self.step.clear();
        self.step.extend_from_slice(dx);
        for v in dx {
            *v *= self.factor;
        }
    }

    /// The reference tests only force growth. Constraint gaps participate
    /// in the residual stopping test, independently of the line search.
    pub fn reduce(
        &mut self,
        count: usize,
        forces: &[f64],
        mesh: &mut Mesh,
        reactions: &mut [Vec3],
    ) -> bool {
        let norm = forces.iter().fold(0f64, |v, x| v.max(x.abs()));
        // The C++ implementation uses "if (true)" regardless of its
        // adaptive flag. The delay and growth threshold stay effective.
        if count > self.settings.initial_delay && norm > self.settings.growth_tolerance * self.norm
        {
            let old = self.factor;
            self.factor *= 0.5;
            self.reductions += 1;
            let mut step = self.step.as_chunks::<3>().0.iter();
            for node in mesh.nodes.iter_mut().filter(|n| !n.fixed) {
                let &[x, y, z] = step.next().unwrap();
                let dx = Vec3::new(x, y, z);
                node.position = (node.position - dx * old) + dx * self.factor;
            }
            // The linear system stores the negative multiplier delta.
            for (r, &[x, y, z]) in reactions.iter_mut().zip(step) {
                let dl = Vec3::new(x, y, z);
                *r = (*r + dl * old) - dl * self.factor;
            }
            true
        } else {
            self.norm = norm;
            self.factor = (self.factor * 2.).min(self.settings.damping);
            false
        }
    }
}
