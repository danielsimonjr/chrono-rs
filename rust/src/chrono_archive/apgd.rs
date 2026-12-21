//! ChSolverAPGD inherits ChIterativeSolverVI's JSON serialization.
use super::vi::{ViClass, ViSettings};
use crate::solver::Apgd;

const CLASS: ViClass = ViClass {
    name: "ChSolverAPGD",
    own_fields: None,
};

/// APGD settings in a standalone Chrono archive. Only the base classes
/// write version tags. Verbosity, omega and sharpness survive a round trip.
/// Neither the solver error, histories nor warm multipliers are persisted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ApgdArchive {
    /// Some for a shared pointer record, None for a by-value record.
    pub object_id: Option<u32>,
    pub verbose: bool,
    pub omega: f64,
    pub sharpness_lambda: f64,
    pub solver: Apgd,
}

impl Default for ApgdArchive {
    fn default() -> Self {
        Self {
            object_id: None,
            verbose: false,
            omega: 1.,
            sharpness_lambda: 1.,
            solver: Apgd::default(),
        }
    }
}

impl ApgdArchive {
    /// Read a version-zero standalone APGD record named `solver`.
    pub fn from_json(text: &str) -> Option<Self> {
        ViSettings::read(text, CLASS, Apgd::default().solver_type(), |vi, _| {
            Some(Self {
                object_id: vi.object_id,
                verbose: vi.verbose,
                omega: vi.omega,
                sharpness_lambda: vi.sharpness_lambda,
                solver: Apgd {
                    max_iterations: vi.max_iterations,
                    tolerance: vi.tolerance,
                    warm_start: vi.warm_start,
                },
            })
        })
    }

    /// Validate the settings and write the inherited archive fields.
    pub fn to_json(&self) -> Option<String> {
        ViSettings {
            object_id: self.object_id,
            verbose: self.verbose,
            warm_start: self.solver.warm_start,
            tolerance: self.solver.tolerance,
            omega: self.omega,
            sharpness_lambda: self.sharpness_lambda,
            max_iterations: self.solver.max_iterations,
        }
        .write(CLASS, self.solver.solver_type(), |_| {})
    }
}
