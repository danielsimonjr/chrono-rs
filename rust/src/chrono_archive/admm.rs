//! Standalone ChSolverADMM archives. Field names and version tags follow
//! ChSolver, ChIterativeSolverVI and ChSolverADMM in Chrono (BSD-3-Clause).
use super::{Object, MAX_BYTES, MAX_ID};
use crate::solver::{Admm, AdmmOptions, AdmmStepPolicy, AdmmSteps};

const VERSIONS: [&str; 3] = [
    "_version_ChSolverADMM",
    "_version_N6chrono19ChIterativeSolverVIE",
    "_version_N6chrono8ChSolverE",
];

const POLICIES: [(AdmmStepPolicy, &str); 4] = [
    (AdmmStepPolicy::None, "NONE"),
    (AdmmStepPolicy::BalancedUnscaled, "BALANCED_UNSCALED"),
    (AdmmStepPolicy::BalancedFast, "BALANCED_FAST"),
    (AdmmStepPolicy::BalancedRange, "BALANCED_RANGE"),
];

/// Persisted solver settings for a standalone JSON record named `solver`.
/// Like a fresh Chrono load, this restores BASIC acceleration. The linear
/// solver backend, recording switch, histories and warm state are transient.
/// The inherited verbose, tolerance, omega and sharpness settings are retained
/// for round trips. ADMM convergence uses the separate primal and dual limits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AdmmArchive {
    /// Some for a shared pointer record, None for a by-value record.
    pub object_id: Option<u32>,
    pub verbose: bool,
    pub warm_start: bool,
    pub tolerance: f64,
    pub omega: f64,
    pub sharpness_lambda: f64,
    pub max_iterations: usize,
    pub precondition: bool,
    pub rho: f64,
    pub rho_bilaterals: f64,
    pub sigma: f64,
    pub primal_tolerance: f64,
    pub dual_tolerance: f64,
    pub steps: AdmmSteps,
}

impl Default for AdmmArchive {
    fn default() -> Self {
        let solver = Admm::default();
        let options = AdmmOptions::default();
        Self {
            object_id: None,
            verbose: false,
            warm_start: false,
            tolerance: 0.,
            omega: 1.,
            sharpness_lambda: 1.,
            max_iterations: solver.max_iterations,
            precondition: options.precondition,
            rho: solver.rho,
            rho_bilaterals: options.rho_bilaterals,
            sigma: solver.sigma,
            primal_tolerance: solver.primal_tolerance,
            dual_tolerance: solver.dual_tolerance,
            steps: AdmmSteps::default(),
        }
    }
}

impl AdmmArchive {
    fn checked_solver(&self) -> Option<Admm> {
        if self.object_id.is_some_and(|id| !(1..=MAX_ID).contains(&id))
            || self.max_iterations > i32::MAX as usize
            || !self.tolerance.is_finite()
            || self.tolerance < 0.
            || [self.omega, self.sharpness_lambda]
                .iter()
                .any(|&v| !v.is_finite() || v <= 0.)
        {
            return None;
        }
        let solver = Admm {
            max_iterations: self.max_iterations,
            rho: self.rho,
            sigma: self.sigma,
            primal_tolerance: self.primal_tolerance,
            dual_tolerance: self.dual_tolerance,
            adaptive: self.steps.policy != AdmmStepPolicy::None,
        };
        solver.validate_settings(self.rho_bilaterals).ok()?;
        self.steps.validate(&solver).ok()?;
        Some(solver)
    }

    /// Restore arguments for [Admm::solve_with_steps] or [Admm::solve_blocks_with_steps].
    /// Supply the previous velocity and set row impulses exactly when warm_start is true.
    pub fn configuration<'a>(
        &self,
        warm_velocity: Option<&'a [f64]>,
    ) -> Option<(Admm, AdmmOptions<'a>, AdmmSteps)> {
        if warm_velocity.is_some() != self.warm_start {
            return None;
        }
        let options = AdmmOptions {
            warm_velocity,
            rho_bilaterals: self.rho_bilaterals,
            precondition: self.precondition,
            ..AdmmOptions::default()
        };
        Some((self.checked_solver()?, options, self.steps))
    }

    /// Parse a version-zero solver. Reject unknown fields to prevent losing data on edits.
    pub fn from_json(text: &str) -> Option<Self> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let o = root.object("solver")?;
        if !root.only_keys(&["solver"])
            || o.string("solver_type")? != Admm::default().solver_type()
            || VERSIONS.iter().any(|tag| o.id(tag) != Some(0))
        {
            return None;
        }
        let object_id = if o.contains("_type") {
            if o.string("_type")? != "ChSolverADMM" {
                return None;
            }
            Some(o.id("_object_ID")?)
        } else {
            None
        };
        // All twenty required fields are individually decoded, plus two pointer tags.
        if o.keys().count() != if object_id.is_some() { 22 } else { 20 } {
            return None;
        }
        let name = o.string("stepadjust_type")?;
        let policy = POLICIES.iter().find(|(_, tag)| *tag == name)?.0;
        let archive = Self {
            object_id,
            verbose: o.boolean("verbose")?,
            warm_start: o.boolean("m_warm_start")?,
            tolerance: o.number("m_tolerance")?,
            omega: o.number("m_omega")?,
            sharpness_lambda: o.number("m_shlambda")?,
            max_iterations: o.id("m_max_iterations")? as usize,
            precondition: o.boolean("precond")?,
            rho: o.number("rho")?,
            rho_bilaterals: o.number("rho_b")?,
            sigma: o.number("sigma")?,
            primal_tolerance: o.number("tol_prim")?,
            dual_tolerance: o.number("tol_dual")?,
            steps: AdmmSteps {
                policy,
                each: o.id("stepadjust_each")? as usize,
                threshold: o.number("stepadjust_threshold")?,
                max_factor: o.number("stepadjust_maxfactor")?,
            },
        };
        archive.checked_solver()?;
        Some(archive)
    }

    /// Write the exact set of fields persisted by ChSolverADMM::ArchiveOut.
    pub fn to_json(&self) -> Option<String> {
        let solver = self.checked_solver()?;
        let mut o = Object::default();
        if let Some(id) = self.object_id {
            o.insert_text("_type", "ChSolverADMM");
            o.insert_integer("_object_ID", id);
        }
        for tag in VERSIONS {
            o.insert_integer(tag, 0);
        }
        o.insert_text("solver_type", solver.solver_type());
        o.insert_boolean("verbose", self.verbose);
        o.insert_boolean("m_warm_start", self.warm_start);
        o.insert_integer("m_max_iterations", self.max_iterations as u32);
        o.insert_number("m_tolerance", self.tolerance);
        o.insert_number("m_omega", self.omega);
        o.insert_number("m_shlambda", self.sharpness_lambda);
        o.insert_boolean("precond", self.precondition);
        o.insert_number("rho", self.rho);
        o.insert_number("rho_b", self.rho_bilaterals);
        o.insert_number("sigma", self.sigma);
        o.insert_number("tol_prim", self.primal_tolerance);
        o.insert_number("tol_dual", self.dual_tolerance);
        o.insert_integer("stepadjust_each", self.steps.each as u32);
        o.insert_number("stepadjust_threshold", self.steps.threshold);
        o.insert_number("stepadjust_maxfactor", self.steps.max_factor);
        let name = POLICIES
            .iter()
            .find(|(policy, _)| *policy == self.steps.policy)?
            .1;
        o.insert_text("stepadjust_type", name);
        let mut root = Object::default();
        root.insert_object("solver", o);
        root.to_archive()
    }
}
