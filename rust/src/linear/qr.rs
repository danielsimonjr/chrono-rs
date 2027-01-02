//! Sparse QR with the factor/solve split of ChSolverSparseQR. Orthogonal
//! transformations avoid forming the normal equations for least squares.
use super::{CsrMatrix, LinearError};
use std::collections::BTreeMap;

mod factor;
mod solve;

#[derive(Clone, Copy, Debug)]
struct Rotation {
    pivot: usize,
    row: usize,
    c: f64,
    s: f64,
}

/// Sparse Givens rotations and triangular factor for a full-column-rank
/// square or overdetermined real system.
#[derive(Clone, Debug)]
pub struct SparseQr {
    rows: usize,
    upper: CsrMatrix,
    pivots: Vec<usize>,
    rotations: Vec<Rotation>,
}

/// Solution minimizing the Euclidean norm of the residual.
#[derive(Clone, Debug)]
pub struct LeastSquares {
    pub x: Vec<f64>,
    /// Norm of the trailing components of the orthogonally transformed load.
    pub residual_norm: f64,
}

impl SparseQr {
    /// Assemble and factor a matrix from zero-based (row, column, value)
    /// triplets. Repeated coordinates add together. Requires rows ≥ columns > 0.
    pub fn from_triplets(
        rows: usize,
        columns: usize,
        entries: impl IntoIterator<Item = (usize, usize, f64)>,
    ) -> Result<Self, LinearError> {
        Self::from_triplets_with_limit(rows, columns, entries, usize::MAX)
    }

    /// Limit the combined number of matrix nonzeros and stored rotations
    /// during elimination. Temporary workspace and indices are separate.
    pub fn from_triplets_with_limit(
        rows: usize,
        columns: usize,
        entries: impl IntoIterator<Item = (usize, usize, f64)>,
        max_entries: usize,
    ) -> Result<Self, LinearError> {
        if columns == 0 || rows < columns {
            return Err(LinearError::InvalidInput);
        }
        let mut matrix = Vec::new();
        matrix
            .try_reserve_exact(rows)
            .map_err(|_| LinearError::StorageLimit)?;
        matrix.resize_with(rows, BTreeMap::new);
        for (i, j, value) in entries {
            if i >= rows || j >= columns || !value.is_finite() {
                return Err(LinearError::InvalidEntry);
            }
            let sum = matrix[i].entry(j).or_insert(0.);
            *sum += value;
            if !sum.is_finite() {
                return Err(LinearError::InvalidEntry);
            }
            if *sum == 0. {
                matrix[i].remove(&j);
            }
        }
        factor::factor(matrix, columns, max_entries)
    }

    /// Number of equations in the original system.
    pub fn rows(&self) -> usize {
        self.rows
    }

    /// Number of unknowns in the original system.
    pub fn columns(&self) -> usize {
        self.pivots.len()
    }

    /// Nonzeros in the final R factor plus one entry per Givens rotation.
    pub fn stored_entries(&self) -> usize {
        self.upper.values.len() + self.rotations.len()
    }
}

impl CsrMatrix {
    /// Compute sparse QR factors for an existing square matrix.
    pub fn factor_qr(&self) -> Result<SparseQr, LinearError> {
        self.factor_qr_with_limit(usize::MAX)
    }

    /// Apply the caller's fill bound to the matrix and stored Givens rotations.
    pub(crate) fn factor_qr_with_limit(&self, limit: usize) -> Result<SparseQr, LinearError> {
        if self.values.len() > limit {
            return Err(LinearError::StorageLimit);
        }
        let n = self.offsets.len() - 1;
        let entries = self.offsets.windows(2).enumerate().flat_map(|(i, span)| {
            (span[0]..span[1]).map(move |k| (i, self.columns[k], self.values[k]))
        });
        SparseQr::from_triplets_with_limit(n, n, entries, limit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn square_csr_qr_agrees_with_pivoted_lu() {
        let a = CsrMatrix::from_triplets(
            3,
            [
                (0, 2, 3.),
                (0, 1, 4.),
                (1, 0, 2.),
                (1, 2, 1.),
                (2, 2, 5.),
                (2, 0, -3.),
            ],
        )
        .unwrap();
        let qr = a.factor_qr().unwrap();
        let lu = a.factor_lu().unwrap();
        for rhs in [[1., -2., 4.], [3., 5., 1.]] {
            let fit = qr.solve(&rhs).unwrap();
            assert_eq!(fit.residual_norm, 0.);
            for (x, y) in fit.x.iter().zip(lu.solve(&rhs).unwrap()) {
                assert!((x - y).abs() < 1e-12);
            }
        }
    }
}
