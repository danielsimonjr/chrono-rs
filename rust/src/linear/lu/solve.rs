//! Triangular substitution with the factors P A = L U and the symmetric order.
use super::SparseLu;
use crate::linear::LinearError;

impl SparseLu {
    fn validate_rhs(&self, rhs: &[f64]) -> Result<(), LinearError> {
        if rhs.len() != self.permutation.len() || rhs.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    /// Solve `A x = rhs` with the existing pivoted factors.
    pub fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.validate_rhs(rhs)?;
        self.reordered(rhs, |inner| self.factors.solve(&self.permutation, inner))
    }

    /// Solve `Aᵀ x = rhs` with the existing pivoted factors. No transposed
    /// matrix is assembled.
    pub fn solve_transpose(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        self.validate_rhs(rhs)?;
        self.reordered(rhs, |inner| {
            self.factors.solve_transpose(&self.permutation, inner)
        })
    }

    // The symmetric order maps the input to the factored coordinates and
    // the result back; it holds for the transposed matrix as well.
    fn reordered(
        &self,
        rhs: &[f64],
        solve: impl Fn(&[f64]) -> Result<Vec<f64>, LinearError>,
    ) -> Result<Vec<f64>, LinearError> {
        if self.order.is_empty() {
            return solve(rhs);
        }
        let inner: Vec<f64> = self.order.iter().map(|&i| rhs[i]).collect();
        let result = solve(&inner)?;
        let mut x = vec![0.; rhs.len()];
        for (&i, value) in self.order.iter().zip(result) {
            x[i] = value;
        }
        Ok(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::linear::lu::left::{Columns, Compressed};

    fn compressed(columns: &[&[(usize, f64)]]) -> Compressed {
        let mut c = Compressed {
            offsets: vec![0],
            rows: Vec::new(),
            values: Vec::new(),
        };
        for column in columns {
            for &(i, v) in *column {
                c.rows.push(i);
                c.values.push(v);
            }
            c.offsets.push(c.rows.len());
        }
        c
    }

    fn cyclic() -> SparseLu {
        // A = [-0.5 -0.25 4; 2 1 0; 1 3.5 -2]. The permutation is
        // a three-cycle so exchanging P and Pᵀ changes both solutions.
        SparseLu {
            factors: Columns {
                lower: compressed(&[&[(1, 0.5), (2, -0.25)], &[], &[]]),
                upper: compressed(&[&[], &[(0, 1.)], &[(1, -2.)]]),
                diagonal: vec![2., 3., 4.],
            },
            permutation: vec![1, 2, 0],
            order: Vec::new(),
        }
    }

    #[test]
    fn permutation_precedes_forward_solve_and_follows_transpose_solve() {
        let lu = cyclic();
        let x = [2., -1., 3.];
        assert_eq!(lu.solve(&[11.25, 3., -7.5]).unwrap(), x);
        assert_eq!(lu.solve_transpose(&[0., 9., 2.]).unwrap(), x);
        assert_eq!(lu.solve(&[0.; 3]).unwrap(), [0.; 3]);
        // A symmetric order [2, 0, 1] of B = A(order, order) gives the same x of B in the original coordinates.
        let mut ordered = cyclic();
        ordered.order = vec![2, 0, 1];
        let b = ordered.solve(&[3., -7.5, 11.25]).unwrap();
        assert_eq!(b, [-1., 3., 2.]);
    }

    #[test]
    fn reject_bad_rhs_and_overflow_in_both_directions() {
        let lu = cyclic();
        for rhs in [&[1., 2.][..], &[1., f64::NAN, 2.], &[f64::INFINITY, 1., 2.]] {
            assert_eq!(lu.solve(rhs), Err(LinearError::InvalidInput));
            assert_eq!(lu.solve_transpose(rhs), Err(LinearError::InvalidInput));
        }
        let tiny = SparseLu {
            factors: Columns {
                lower: compressed(&[&[]]),
                upper: compressed(&[&[]]),
                diagonal: vec![f64::MIN_POSITIVE],
            },
            permutation: vec![0],
            order: Vec::new(),
        };
        assert_eq!(tiny.solve(&[10.]), Err(LinearError::NumericalBreakdown));
        assert_eq!(
            tiny.solve_transpose(&[10.]),
            Err(LinearError::NumericalBreakdown)
        );
    }
}
