//! Standalone ChSolverPJacobi and ChSolverPSOR archives. Both algorithms
//! use omega and sharpness from ChIterativeSolverVI during each sweep.
use super::vi::{ViClass, ViSettings};
use crate::solver::ProjectedSweep;

pub type PJacobiArchive = ProjectedSweepArchive<false>;
pub type ChronoPsorArchive = ProjectedSweepArchive<true>;

/// Serialized VI settings for a projected sweep. The solver is ready to
/// use with a descriptor and any previous warm multipliers supplied separately.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProjectedSweepArchive<const SEQUENTIAL: bool> {
    /// Some for a shared pointer record, None for a by-value record.
    pub object_id: Option<u32>,
    pub verbose: bool,
    pub solver: ProjectedSweep<SEQUENTIAL>,
}

impl<const SEQUENTIAL: bool> ProjectedSweepArchive<SEQUENTIAL> {
    const CLASS: ViClass = ViClass {
        name: if SEQUENTIAL {
            "ChSolverPSOR"
        } else {
            "ChSolverPJacobi"
        },
        own_fields: None,
    };

    /// Read a standalone version-zero JSON record named `solver`. The
    /// settings must be valid for [ProjectedSweep] on the Rust and Wasm targets.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::read_as(
            text,
            Self::CLASS,
            ProjectedSweep::<SEQUENTIAL>::default().solver_type(),
        )
    }

    pub(super) fn read_as(text: &str, class: ViClass, kind: &str) -> Option<Self> {
        ViSettings::read(text, class, kind, |vi, _| {
            let solver = ProjectedSweep {
                max_iterations: vi.max_iterations,
                tolerance: vi.tolerance,
                warm_start: vi.warm_start,
                omega: vi.omega,
                sharpness: vi.sharpness_lambda,
            };
            solver.valid().then_some(Self {
                object_id: vi.object_id,
                verbose: vi.verbose,
                solver,
            })
        })
    }

    /// Write exactly the inherited archive fields. Warm multipliers and
    /// diagnostic histories belong to the current solve and are omitted.
    pub fn to_json(&self) -> Option<String> {
        self.write_as(Self::CLASS, self.solver.solver_type())
    }

    pub(super) fn write_as(&self, class: ViClass, kind: &str) -> Option<String> {
        if !self.solver.valid() {
            return None;
        }
        ViSettings {
            object_id: self.object_id,
            verbose: self.verbose,
            warm_start: self.solver.warm_start,
            tolerance: self.solver.tolerance,
            omega: self.solver.omega,
            sharpness_lambda: self.solver.sharpness,
            max_iterations: self.solver.max_iterations,
        }
        .write(class, kind, |_| {})
    }
}
