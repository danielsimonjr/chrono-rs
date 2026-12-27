//! Modes of linear systems with constraints, as in Chrono's
//! `ChGeneralizedEigenSolver`, `ChKrylovSchurEig`, `ChModalProblem`,
//! `ChRigidBodyModes` and `ChModeSearch`.
//!
//! The matrices are sparse triplets in SI units: mass `M` (kg), stiffness
//! `K` (N/m) and constraint Jacobian `Cq`. Angular frequencies are in rad/s.
//! An undamped mode with angular frequency `w` has eigenvalue `-w²`, a damped
//! mode solves `(λ² M + λ R + K) u + Cqᵀ μ = 0` with `Cq u = 0`.

// Tests such as `!(norm > limit)` are meant to fail for a NaN as well.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

mod analysis;
mod complex;
mod damped;
mod dense;
mod generic;
mod krylov_schur;
mod lanczos;
mod problem;
mod rigid;
mod search;

pub use analysis::{ModalAnalysis, ModalInput, ModalMatrices, SystemModes, MAX_FREQUENCY_SPANS};
pub use complex::{dotc, norm, C64};
pub use dense::{
    complex_schur, expm, inverse, jacobi_svd, mat_mul, move_eigenvalue_up, orthonormalize,
    symmetric_eigen, symmetric_svd, CMat, Triplets,
};
pub use krylov_schur::{
    ConstrainedShiftInvertOperator, ConstrainedSystem, KrylovSchur, KrylovSchurResult, Operator,
    QuadraticShiftInvertOperator,
};
pub use problem::{ModalProblem, SparseMatrix};
pub use rigid::RigidBodyModes;
pub use search::{KrylovSchurSolver, LanczosSolver, ModalSolution, ModeRequest};

use crate::distribution::Random;

/// `2.0 * generator() / generator.max() - 1`, a value in [-1, 1], as in the start vectors of
/// the C++ iterations.
pub(crate) fn uniform_signed(generator: &mut Random) -> f64 {
    2.0 * f64::from(generator.word()) / f64::from(u32::MAX) - 1.
}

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_generator_matches_the_standard_check_value() {
        let mut g = Random::new(5489);
        let last = (0..10000).map(|_| g.word()).last();
        assert_eq!(last, Some(4123659995));
        let v = uniform_signed(&mut g);
        assert!((-1. ..=1.).contains(&v));
    }
}
