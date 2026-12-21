//! Standalone ChSolverBB JSON archives. ChSolverBB stores Armijo controls
//! and diagonal preconditioning in addition to the inherited VI settings.
use super::vi::ViSettings;
use crate::solver::{Bb, BbOptions};

const CLASS: &str = "ChSolverBB";

/// Settings persisted by ChSolverBB, including inherited fields. Verbose,
/// omega and sharpness are retained for round trips. A newly loaded solver
/// has no histories or previous error and uses the descriptor for warm starts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BbArchive {
    /// Some for a shared pointer record, None for a by-value record.
    pub object_id: Option<u32>,
    pub verbose: bool,
    pub omega: f64,
    pub sharpness_lambda: f64,
    pub solver: Bb,
    pub armijo_window: usize,
    pub armijo_backtrace: usize,
}

impl Default for BbArchive {
    fn default() -> Self {
        let options = BbOptions::default();
        Self {
            object_id: None,
            verbose: false,
            omega: 1.,
            sharpness_lambda: 1.,
            solver: Bb::chrono_default(),
            armijo_window: options.armijo_window,
            armijo_backtrace: options.armijo_backtrace,
        }
    }
}

impl BbArchive {
    fn vi_settings(&self) -> ViSettings {
        ViSettings {
            object_id: self.object_id,
            verbose: self.verbose,
            warm_start: self.solver.warm_start,
            tolerance: self.solver.tolerance,
            omega: self.omega,
            sharpness_lambda: self.sharpness_lambda,
            max_iterations: self.solver.max_iterations,
        }
    }

    /// Validate edits and restore the solver and options for [Bb::solve_chrono].
    pub fn configuration(&self) -> Option<(Bb, BbOptions)> {
        self.vi_settings().validate()?;
        let options = BbOptions {
            armijo_window: self.armijo_window,
            armijo_backtrace: self.armijo_backtrace,
            record_violation: false,
        };
        self.solver.validate_settings(options).ok()?;
        Some((self.solver, options))
    }

    /// Load a standalone version-zero JSON archive named `solver`.
    pub fn from_json(text: &str) -> Option<Self> {
        let a = ViSettings::read(
            text,
            CLASS,
            Bb::chrono_default().solver_type(),
            3,
            |vi, o| {
                Some(Self {
                    object_id: vi.object_id,
                    verbose: vi.verbose,
                    omega: vi.omega,
                    sharpness_lambda: vi.sharpness_lambda,
                    solver: Bb {
                        max_iterations: vi.max_iterations,
                        warm_start: vi.warm_start,
                        tolerance: vi.tolerance,
                        precondition: o.boolean("m_use_precond")?,
                    },
                    armijo_window: o.id("n_armijo")? as usize,
                    armijo_backtrace: o.id("max_armijo_backtrace")? as usize,
                })
            },
        )?;
        a.configuration()?;
        Some(a)
    }

    /// Write exactly the fields persisted by ChSolverBB::ArchiveOut.
    pub fn to_json(&self) -> Option<String> {
        let (solver, options) = self.configuration()?;
        self.vi_settings().write(CLASS, solver.solver_type(), |o| {
            o.insert_boolean("m_use_precond", solver.precondition);
            o.insert_integer("n_armijo", options.armijo_window as u32);
            o.insert_integer("max_armijo_backtrace", options.armijo_backtrace as u32);
        })
    }
}
