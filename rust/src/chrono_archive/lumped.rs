//! Both lumped solvers serialize as CUSTOM. Only the PSOR variant
//! inherits the VI controls. Neither persists the mass diagonal.
use super::vi::{SolverMetadata, ViClass};
use super::ChronoPsorArchive;
use crate::solver::{ChronoPsor, LumpedSolver};

/// The standalone ChSolverLumped archive. Supply the mass diagonal at solve time.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LumpedArchive {
    pub object_id: Option<u32>,
    pub verbose: bool,
}

impl LumpedArchive {
    const NAME: &'static str = "ChSolverLumped";

    /// By-value records have no class tag. The caller selects ChSolverLumped.
    pub fn from_json(text: &str) -> Option<Self> {
        SolverMetadata::read(
            text,
            Self::NAME,
            LumpedSolver::Explicit.solver_type(),
            0,
            |base, _| {
                Some(Self {
                    object_id: base.object_id,
                    verbose: base.verbose,
                })
            },
        )
    }

    pub fn to_json(&self) -> Option<String> {
        SolverMetadata {
            object_id: self.object_id,
            verbose: self.verbose,
        }
        .write(Self::NAME, LumpedSolver::Explicit.solver_type(), |_| {})
    }
}

/// The standalone ChSolverLumpedPSOR archive. Apply the restored settings
/// using [ChronoPsor::solve_lumped] or [ChronoPsor::solve_lumped_recorded].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LumpedPsorArchive {
    pub object_id: Option<u32>,
    pub verbose: bool,
    pub options: ChronoPsor,
}

impl LumpedPsorArchive {
    const CLASS: ViClass = ViClass {
        name: "ChSolverLumpedPSOR",
        own_fields: None,
    };

    pub fn from_json(text: &str) -> Option<Self> {
        let a = ChronoPsorArchive::read_as(text, Self::CLASS, LumpedSolver::Psor.solver_type())?;
        Some(Self {
            object_id: a.object_id,
            verbose: a.verbose,
            options: a.solver,
        })
    }

    pub fn to_json(&self) -> Option<String> {
        ChronoPsorArchive {
            object_id: self.object_id,
            verbose: self.verbose,
            solver: self.options,
        }
        .write_as(Self::CLASS, LumpedSolver::Psor.solver_type())
    }
}
