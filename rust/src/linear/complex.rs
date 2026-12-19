//! Sparse complex direct solves using real, pivoted LU factors.
use super::{CsrMatrix, LinearError, SparseLu};
use std::collections::BTreeMap;

/// Reusable factorization of a square complex matrix. Each complex coordinate
/// is represented by two consecutive real coordinates (real, imaginary).
#[derive(Clone, Debug)]
pub struct ComplexLu {
    lu: SparseLu,
}

impl ComplexLu {
    /// Assemble and factor zero-based (row, column, real, imaginary) entries.
    /// Contributions to the same coordinate are added together.
    pub fn from_triplets(
        size: usize,
        entries: impl IntoIterator<Item = (usize, usize, f64, f64)>,
    ) -> Result<Self, LinearError> {
        Self::from_triplets_with_limit(size, entries, usize::MAX)
    }

    /// Limit the number of real nonzeros during LU factorization, including
    /// fill-in. Assembly and temporary indexing storage are separate.
    pub fn from_triplets_with_limit(
        size: usize,
        entries: impl IntoIterator<Item = (usize, usize, f64, f64)>,
        max_entries: usize,
    ) -> Result<Self, LinearError> {
        if size == 0 {
            return Err(LinearError::InvalidInput);
        }
        let n = size.checked_mul(2).ok_or(LinearError::InvalidInput)?;
        let mut rows = Vec::new();
        rows.try_reserve_exact(n)
            .map_err(|_| LinearError::StorageLimit)?;
        rows.resize_with(n, BTreeMap::new);
        for (i, j, real, imaginary) in entries {
            if i >= size || j >= size || !real.is_finite() || !imaginary.is_finite() {
                return Err(LinearError::InvalidEntry);
            }
            // Multiplication by a + ib acts as [[a, -b], [b, a]].
            let (r, c) = (2 * i, 2 * j);
            for (row, col, value) in [
                (r, c, real),
                (r, c + 1, -imaginary),
                (r + 1, c, imaginary),
                (r + 1, c + 1, real),
            ] {
                if value != 0. {
                    *rows[row].entry(col).or_insert(0.) += value;
                }
            }
        }
        let matrix = CsrMatrix::from_sorted_rows(rows)?;
        let lu = matrix.factor_lu_with_limit(max_entries)?;
        Ok(Self { lu })
    }

    /// Number of complex equations.
    pub fn size(&self) -> usize {
        self.lu.size() / 2
    }

    /// Stored real nonzeros in the packed LU factors.
    pub fn stored_entries(&self) -> usize {
        self.lu.stored_entries()
    }

    /// Solve `A x = b`. Supply and receive separate real and imaginary parts.
    pub fn solve(
        &self,
        real: &[f64],
        imaginary: &[f64],
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        self.apply(real, imaginary, false)
    }

    /// Solve `Aᴴ x = b` with the conjugate transpose of the original matrix.
    pub fn solve_adjoint(
        &self,
        real: &[f64],
        imaginary: &[f64],
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        self.apply(real, imaginary, true)
    }

    fn apply(
        &self,
        real: &[f64],
        imaginary: &[f64],
        adjoint: bool,
    ) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
        if real.len() != self.size() || imaginary.len() != self.size() {
            return Err(LinearError::InvalidInput);
        }
        let rhs: Vec<_> = real
            .iter()
            .zip(imaginary)
            .flat_map(|(&a, &b)| [a, b])
            .collect();
        // Transposing each real block conjugates the complex entry.
        let result = if adjoint {
            self.lu.solve_transpose(&rhs)?
        } else {
            self.lu.solve(&rhs)?
        };
        Ok(result
            .as_chunks::<2>()
            .0
            .iter()
            .map(|pair| (pair[0], pair[1]))
            .unzip())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nonsymmetric_factors_solve_original_and_conjugate_transpose() {
        // A = [[i, 2-i], [3+i, -1+2i]], x = [1+2i, -2+i].
        let lu = ComplexLu::from_triplets(
            2,
            [
                (0, 0, 1., 0.),
                (0, 0, -1., 1.),
                (0, 1, 2., -1.),
                (1, 0, 3., 1.),
                (1, 1, -1., 2.),
            ],
        )
        .unwrap();
        assert_eq!(lu.size(), 2);
        for (real, imaginary) in [
            lu.solve(&[-5., 1.], &[5., 2.]).unwrap(),
            lu.solve_adjoint(&[-3., 4.], &[4., 8.]).unwrap(),
        ] {
            for (actual, expected) in real.iter().chain(&imaginary).zip([1., -2., 2., 1.]) {
                assert!((actual - expected).abs() < 1e-13);
            }
        }
    }

    #[test]
    fn pure_imaginary_pivot_and_real_entry_budget() {
        let entries = [(0, 0, 0., 2.)];
        assert!(matches!(
            ComplexLu::from_triplets_with_limit(1, entries, 1),
            Err(LinearError::StorageLimit)
        ));
        let lu = ComplexLu::from_triplets_with_limit(1, entries, 2).unwrap();
        assert_eq!(lu.stored_entries(), 2);
        assert_eq!(lu.solve(&[4.], &[6.]).unwrap(), (vec![3.], vec![-2.]));
        assert_eq!(
            lu.solve_adjoint(&[4.], &[6.]).unwrap(),
            (vec![-3.], vec![2.])
        );
    }

    #[test]
    fn invalid_dimensions_entries_and_right_hand_sides_fail() {
        for n in [0, usize::MAX] {
            assert!(matches!(
                ComplexLu::from_triplets(n, []),
                Err(LinearError::InvalidInput)
            ));
        }
        for entry in [
            (usize::MAX, 0, 1., 0.),
            (0, 1, 0., 0.),
            (0, 0, 1., f64::NAN),
        ] {
            assert!(matches!(
                ComplexLu::from_triplets(1, [entry]),
                Err(LinearError::InvalidEntry)
            ));
        }
        assert!(matches!(
            ComplexLu::from_triplets(1, [(0, 0, 1., 1.), (0, 0, -1., -1.)]),
            Err(LinearError::NumericalBreakdown)
        ));
        let lu = ComplexLu::from_triplets(1, [(0, 0, 1., 0.)]).unwrap();
        assert_eq!(lu.solve(&[1.], &[]), Err(LinearError::InvalidInput));
        assert_eq!(
            lu.solve_adjoint(&[f64::INFINITY], &[0.]),
            Err(LinearError::InvalidInput)
        );
    }
}
