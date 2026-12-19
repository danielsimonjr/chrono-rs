//! Least-squares solves from stored Givens rotations and an upper triangle.
use super::{LeastSquares, SparseQr};
use crate::linear::{norm, LinearError};

impl SparseQr {
    /// Minimize `||A x - rhs||₂` with the stored QR factorization.
    /// The residual norm comes from the unused rows of the rotated right-hand
    /// side. No dense orthogonal matrix is constructed.
    pub fn solve(&self, rhs: &[f64]) -> Result<LeastSquares, LinearError> {
        if rhs.len() != self.rows || rhs.iter().any(|v| !v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let mut y = rhs.to_vec();
        for g in &self.rotations {
            let a = y[g.pivot];
            let b = y[g.row];
            y[g.pivot] = g.c * a + g.s * b;
            y[g.row] = g.c * b - g.s * a;
            if !y[g.pivot].is_finite() || !y[g.row].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }

        // Pivots retain their original row indices. Clear each one as it
        // is consumed, leaving only residual coordinates in y.
        let r = &self.upper;
        let mut x = vec![0.; self.pivots.len()];
        for i in (0..x.len()).rev() {
            let mut sum = std::mem::take(&mut y[self.pivots[i]]);
            let start = r.offsets[i];
            let end = r.offsets[i + 1];
            if start == end
                || r.columns[start] != i
                || !r.values[start].is_finite()
                || r.values[start] == 0.
            {
                return Err(LinearError::NumericalBreakdown);
            }
            for k in start + 1..end {
                sum -= r.values[k] * x[r.columns[k]];
            }
            x[i] = sum / r.values[start];
            if !x[i].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
        }
        let residual_norm = norm(&y);
        if !residual_norm.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(LeastSquares { x, residual_norm })
    }
}

#[cfg(test)]
mod tests {
    use super::super::Rotation;
    use super::*;
    use crate::linear::CsrMatrix;

    fn factor() -> SparseQr {
        SparseQr {
            rows: 4,
            upper: CsrMatrix::from_triplets(2, [(0, 0, 2.), (0, 1, -1.), (1, 1, 3.)]).unwrap(),
            pivots: vec![2, 0],
            rotations: vec![
                Rotation {
                    pivot: 2,
                    row: 1,
                    c: 0.6,
                    s: 0.8,
                },
                Rotation {
                    pivot: 0,
                    row: 1,
                    c: 0.8,
                    s: 0.6,
                },
            ],
        }
    }

    #[test]
    fn apply_rotations_in_order_and_gather_noncontiguous_pivots() {
        let qr = factor();
        // The rotated RHS is [-3,4,5,3]. Rows 2 and 0 give R x = [5,-3].
        let solution = qr.solve(&[-4.8, 4.84, 1.88, 3.]).unwrap();
        assert!((solution.x[0] - 2.).abs() < 1e-14);
        assert!((solution.x[1] + 1.).abs() < 1e-14);
        assert!((solution.residual_norm - 5.).abs() < 1e-14);
        let exact = qr.solve(&[0., 1.6, 1.2, 0.]).unwrap();
        assert_eq!(exact.x, [1., 0.]);
        assert_eq!(exact.residual_norm, 0.);
    }

    #[test]
    fn residual_norm_handles_extreme_scales() {
        let mut qr = factor();
        qr.rotations.clear();
        for scale in [1e-250, 1e250] {
            let solution = qr.solve(&[3., 3. * scale, 1., 4. * scale]).unwrap();
            assert_eq!(solution.x, [1., 1.]);
            assert!((solution.residual_norm / scale - 5.).abs() < 1e-14);
        }
    }

    #[test]
    fn invalid_rhs_and_overflow_are_errors() {
        let mut qr = factor();
        for rhs in [&[0.; 3][..], &[0., f64::NAN, 0., 0.], &[0.; 5]] {
            assert!(matches!(qr.solve(rhs), Err(LinearError::InvalidInput)));
        }
        let overflow = Err(LinearError::NumericalBreakdown);
        assert_eq!(
            qr.solve(&[0., f64::MAX, f64::MAX, 0.]).map(|s| s.x),
            overflow
        );
        qr.rotations.clear();
        assert_eq!(
            qr.solve(&[0., f64::MAX, 0., f64::MAX]).map(|s| s.x),
            overflow
        );
        qr.upper.values[0] = f64::MIN_POSITIVE;
        assert_eq!(qr.solve(&[0., 0., 10., 0.]).map(|s| s.x), overflow);
    }
}
