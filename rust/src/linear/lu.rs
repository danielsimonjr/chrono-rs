//! Direct sparse solves with the factor/solve split of Chrono's
//! ChSolverSparseLU. Uses natural column order and partial row pivoting.
use super::{CsrMatrix, LinearError};

mod direct;
mod factor;
pub use direct::{DirectSolution, DirectSolver, FactorReport};
mod solve;

/// Reusable LU factors of a real square matrix. The original matrix may
/// be dropped once factorization succeeds.
#[derive(Clone, Debug)]
pub struct SparseLu {
    // Packed L (implicit unit diagonal) and U, with P A = L U.
    factors: CsrMatrix,
    permutation: Vec<usize>,
}

impl SparseLu {
    /// Number of equations.
    pub fn size(&self) -> usize {
        self.permutation.len()
    }

    /// Number of stored nonzeros, excluding the implicit unit diagonal of L.
    pub fn stored_entries(&self) -> usize {
        self.factors.values.len()
    }
}

impl CsrMatrix {
    /// Factor a nonempty square matrix using sparse Gaussian elimination.
    /// Use [Self::factor_lu_with_limit] when fill-in may exhaust memory.
    pub fn factor_lu(&self) -> Result<SparseLu, LinearError> {
        self.factor_lu_with_limit(usize::MAX)
    }

    /// Bound the number of matrix entries during elimination, including
    /// fill-in. Index structures and temporary workspace are separate.
    pub fn factor_lu_with_limit(&self, max_entries: usize) -> Result<SparseLu, LinearError> {
        if self.offsets.len() <= 1 {
            return Err(LinearError::InvalidInput);
        }
        factor::factor(self, max_entries)
    }
}
