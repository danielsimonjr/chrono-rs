//! Triangular substitution using the packed factors P A = L U.
use super::SparseLu;
use crate::linear::LinearError;
use std::ops::Range;

impl SparseLu {
    fn validate_rhs(&self, rhs: &[f64]) -> Result<(), LinearError> {
        if rhs.len() != self.permutation.len() || rhs.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    // Strict lower entries belong to unit-diagonal L. The pivot and
    // everything to its right belong to U.
    fn split_row(&self, i: usize) -> Result<(Range<usize>, f64, Range<usize>), LinearError> {
        let f = &self.factors;
        let start = f.offsets[i];
        let end = f.offsets[i + 1];
        let k = start + f.columns[start..end].partition_point(|&j| j < i);
        if k == end || f.columns[k] != i || f.values[k] == 0. || !f.values[k].is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok((start..k, f.values[k], k + 1..end))
    }

    /// Solve `A x = rhs` with the existing pivoted factors.
    pub fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.validate_rhs(rhs)?;
        let f = &self.factors;
        let mut x = vec![0.; rhs.len()];
        // L y = P rhs.
        for (i, &row) in self.permutation.iter().enumerate() {
            let mut sum = rhs[row];
            let (lower, _, _) = self.split_row(i)?;
            for k in lower {
                sum -= f.values[k] * x[f.columns[k]];
            }
            if !sum.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            x[i] = sum;
        }
        // U x = y.
        for i in (0..x.len()).rev() {
            let mut sum = x[i];
            let (_, pivot, upper) = self.split_row(i)?;
            for k in upper {
                sum -= f.values[k] * x[f.columns[k]];
            }
            x[i] = sum / pivot;
            if !x[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        Ok(x)
    }

    /// Solve `Aᵀ x = rhs` by scattering row contributions directly into
    /// the remaining right-hand side. No transposed matrix is assembled.
    pub fn solve_transpose(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.validate_rhs(rhs)?;
        let f = &self.factors;
        let mut y = rhs.to_vec();
        // Uᵀ y = rhs.
        for i in 0..y.len() {
            let (_, pivot, upper) = self.split_row(i)?;
            y[i] /= pivot;
            if !y[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            for k in upper {
                y[f.columns[k]] -= f.values[k] * y[i];
            }
        }
        // Lᵀ z = y, then x = Pᵀ z.
        let mut x = vec![0.; rhs.len()];
        for i in (0..y.len()).rev() {
            let (lower, _, _) = self.split_row(i)?;
            if !y[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            x[self.permutation[i]] = y[i];
            for k in lower {
                y[f.columns[k]] -= f.values[k] * y[i];
            }
        }
        Ok(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::linear::CsrMatrix;

    fn cyclic() -> SparseLu {
        // A = [-0.5 -0.25 4; 2 1 0; 1 3.5 -2]. The permutation is
        // a three-cycle so exchanging P and Pᵀ changes both solutions.
        let factors = CsrMatrix::from_triplets(
            3,
            [
                (0, 0, 2.),
                (0, 1, 1.),
                (1, 0, 0.5),
                (1, 1, 3.),
                (1, 2, -2.),
                (2, 0, -0.25),
                (2, 2, 4.),
            ],
        )
        .unwrap();
        SparseLu {
            factors,
            permutation: vec![1, 2, 0],
        }
    }

    #[test]
    fn permutation_precedes_forward_solve_and_follows_transpose_solve() {
        let lu = cyclic();
        let x = [2., -1., 3.];
        assert_eq!(lu.solve(&[11.25, 3., -7.5]).unwrap(), x);
        assert_eq!(lu.solve_transpose(&[0., 9., 2.]).unwrap(), x);
        assert_eq!(lu.solve(&[0.; 3]).unwrap(), [0.; 3]);
    }

    #[test]
    fn reject_bad_rhs_and_overflow_in_both_directions() {
        let lu = cyclic();
        for rhs in [&[1., 2.][..], &[1., f64::NAN, 2.], &[f64::INFINITY, 1., 2.]] {
            assert_eq!(lu.solve(rhs), Err(LinearError::InvalidInput));
            assert_eq!(lu.solve_transpose(rhs), Err(LinearError::InvalidInput));
        }
        let tiny = SparseLu {
            factors: CsrMatrix::from_triplets(1, [(0, 0, f64::MIN_POSITIVE)]).unwrap(),
            permutation: vec![0],
        };
        assert_eq!(tiny.solve(&[10.]), Err(LinearError::NumericalBreakdown));
        assert_eq!(
            tiny.solve_transpose(&[10.]),
            Err(LinearError::NumericalBreakdown)
        );
    }
}
