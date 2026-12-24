//! Standalone ChSolverADMM archives. Field names and version tags follow
//! ChSolver, ChIterativeSolverVI and ChSolverADMM in Chrono (BSD-3-Clause).
use super::vi::{ViClass, ViSettings};
use crate::solver::{Admm, AdmmOptions, AdmmStepPolicy, AdmmSteps};

const CLASS: ViClass = ViClass {
    name: "ChSolverADMM",
    own_fields: Some(10),
};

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
    fn vi_settings(&self) -> ViSettings {
        ViSettings {
            object_id: self.object_id,
            verbose: self.verbose,
            warm_start: self.warm_start,
            tolerance: self.tolerance,
            omega: self.omega,
            sharpness_lambda: self.sharpness_lambda,
            max_iterations: self.max_iterations,
        }
    }

    fn checked_solver(&self) -> Option<Admm> {
        self.vi_settings().validate()?;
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
        let archive = ViSettings::read(text, CLASS, Admm::default().solver_type(), |vi, o| {
            let name = o.string("stepadjust_type")?;
            let policy = POLICIES.iter().find(|(_, tag)| *tag == name)?.0;
            Some(Self {
                object_id: vi.object_id,
                verbose: vi.verbose,
                warm_start: vi.warm_start,
                tolerance: vi.tolerance,
                omega: vi.omega,
                sharpness_lambda: vi.sharpness_lambda,
                max_iterations: vi.max_iterations,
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
            })
        })?;
        archive.checked_solver()?;
        Some(archive)
    }

    /// Write the exact set of fields persisted by ChSolverADMM::ArchiveOut.
    pub fn to_json(&self) -> Option<String> {
        let solver = self.checked_solver()?;
        let name = POLICIES
            .iter()
            .find(|(policy, _)| *policy == self.steps.policy)?
            .1;
        self.vi_settings().write(CLASS, solver.solver_type(), |o| {
            o.insert_boolean("precond", self.precondition);
            o.insert_number("rho", self.rho);
            o.insert_number("rho_b", self.rho_bilaterals);
            o.insert_number("sigma", self.sigma);
            o.insert_number("tol_prim", self.primal_tolerance);
            o.insert_number("tol_dual", self.dual_tolerance);
            o.insert_integer("stepadjust_each", self.steps.each as u32);
            o.insert_number("stepadjust_threshold", self.steps.threshold);
            o.insert_number("stepadjust_maxfactor", self.steps.max_factor);
            o.insert_text("stepadjust_type", name);
        })
    }
}
