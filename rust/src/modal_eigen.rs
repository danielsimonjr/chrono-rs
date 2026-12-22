//! Modes of linear systems with constraints, as in Chrono's
//! `ChGeneralizedEigenSolver`, `ChKrylovSchurEig`, `ChModalProblem`,
//! `ChRigidBodyModes` and `ChModeSearch`.
//!
//! The matrices are sparse triplets in SI units: mass `M` (kg), stiffness
//! `K` (N/m) and constraint Jacobian `Cq`. Angular frequencies are in rad/s.
//! An undamped mode with angular frequency `w` has eigenvalue `-w²`, a damped
//! mode solves `(λ² M + λ R + K) u + Cqᵀ μ = 0` with `Cq u = 0`.

mod complex;
mod dense;
mod mt19937;
mod problem;
mod rigid;

pub use complex::{dotc, norm, C64};
pub use dense::{
    complex_schur, jacobi_svd, move_eigenvalue_up, orthonormalize, symmetric_eigen, CMat,
};
pub use mt19937::Mt19937;
pub use problem::{ModalProblem, SparseMatrix};
pub use rigid::RigidBodyModes;

/// Failure of an eigenvalue computation. The inputs stay unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ModalError {
    /// A dimension is wrong or an entry is not finite.
    InvalidInput,
    /// The shifted matrix with the constraints cannot be factorized, as at a natural frequency.
    Factorization,
    /// An iteration did not converge.
    NoConvergence,
    /// A returned mode does not satisfy the equations of the system.
    InaccurateMode,
}
