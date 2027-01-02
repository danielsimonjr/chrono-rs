//! The named cause of a step that returns [Error::ConstraintFailure](super::Error::ConstraintFailure).
use crate::solver::SolveError;

/// Why the last step could not satisfy its joints, loads and contacts. The state of the system is the one before the step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum StepFailure {
    /// This joint, by index, has no valid rows: an invalid mount, axis or law, or a pose without a defined direction.
    Joint(usize),
    /// This shaft coupling, by index, has no valid row or no finite reaction.
    Coupling(usize),
    /// The contact between these bodies has no valid rows.
    Contact([usize; 2]),
    /// This finite element mesh, by index, has no valid forces, matrices or links at its state, or no finite state at the
    /// end of the step.
    Mesh(usize),
    /// The system matrix with the implicit terms of the stiff loads is singular.
    SingularSystem,
    /// The linear system of the finite element meshes and the bodies has more entries than a step may store.
    StorageLimit,
    /// The requested sparse QR factorization of a stock-belt system exceeds the given storage limit.
    SparseQrStorageLimit(usize),
    /// The selected solver needs a symmetric matrix, and stiff loads act beside limits or contacts.
    UnsupportedSolver,
    /// The selected Krylov method requires a bilateral linearized rigid step.
    UnsupportedKrylov,
    /// The solver refused its input. A row index counts the rows that the solver received.
    Solver(SolveError),
    /// The contact solver used all its iterations and is above its tolerance.
    ContactNotConverged,
    /// The solver did not converge, and the direct refinement found no velocity that satisfies all rows.
    NoSolution,
    /// The solution holds a value that is not finite.
    NotFinite,
}

impl std::fmt::Display for StepFailure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Joint(id) => write!(f, "joint {id} has no valid constraint rows"),
            Self::Coupling(id) => write!(f, "shaft coupling {id} has no valid row or reaction"),
            Self::Contact([a, b]) => {
                write!(f, "the contact of bodies {a} and {b} has no valid rows")
            }
            Self::Mesh(id) => write!(f, "finite element mesh {id} has no valid step"),
            Self::SingularSystem => {
                f.write_str("the system matrix with the stiff loads is singular")
            }
            Self::StorageLimit => {
                f.write_str("the linear system of the meshes and bodies is too large")
            }
            Self::SparseQrStorageLimit(limit) => {
                write!(
                    f,
                    "sparse QR factorization exceeds its {limit}-entry storage limit"
                )
            }
            Self::UnsupportedKrylov => f.write_str(
                "Krylov joint solvers require bilateral rigid rows and linearized implicit Euler",
            ),
            Self::UnsupportedSolver => f.write_str(
                "the selected solver does not support limits or contacts beside stiff loads",
            ),
            Self::Solver(SolveError::InvalidSettings) => {
                f.write_str("the solver settings are not valid")
            }
            Self::Solver(SolveError::InvalidState) => {
                f.write_str("the solver received invalid masses or velocities")
            }
            Self::Solver(SolveError::InvalidConstraint(row)) => {
                write!(f, "solver row {row} is not valid")
            }
            Self::Solver(SolveError::SingularConstraint(row)) => {
                write!(f, "solver row {row} has no positive effective mass")
            }
            Self::Solver(SolveError::NumericalOverflow) => {
                f.write_str("the solver exceeded the range of numbers")
            }
            Self::ContactNotConverged => f.write_str("the contact solver did not converge"),
            Self::NoSolution => f.write_str("no velocity satisfies all joint rows"),
            Self::NotFinite => f.write_str("the solution is not finite"),
        }
    }
}

impl std::error::Error for StepFailure {}
