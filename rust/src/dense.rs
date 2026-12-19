//! Shared small-system factorization for modal analysis and implicit dynamics.
use crate::linear::LinearError;

pub(crate) const MAX_DOF: usize = 256;

pub(crate) fn validate(matrix: &[f64]) -> Result<usize, LinearError> {
    validate_with_limit(matrix, MAX_DOF)
}

fn validate_with_limit(matrix: &[f64], limit: usize) -> Result<usize, LinearError> {
    let n = matrix.len().isqrt();
    if n == 0 || n > limit || n * n != matrix.len() || matrix.iter().any(|x| !x.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let scale = matrix.iter().fold(0_f64, |s, x| s.max(x.abs()));
    for i in 0..n {
        for j in 0..i {
            if (matrix[i * n + j] - matrix[j * n + i]).abs() > 1e-12 * scale {
                return Err(LinearError::NotSymmetric);
            }
        }
    }
    Ok(n)
}

#[derive(Clone, Debug)]
pub(crate) struct Cholesky {
    n: usize,
    l: Vec<f64>,
}

impl Cholesky {
    pub(crate) fn new(matrix: &[f64]) -> Result<Self, LinearError> {
        Self::with_limit(matrix, MAX_DOF)
    }

    pub(crate) fn with_limit(matrix: &[f64], limit: usize) -> Result<Self, LinearError> {
        let n = validate_with_limit(matrix, limit)?;
        let mut l = vec![0.; n * n];
        for i in 0..n {
            for j in 0..=i {
                let mut v = matrix[i * n + j];
                for k in 0..j {
                    v -= l[i * n + k] * l[j * n + k];
                }
                if !v.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                l[i * n + j] = if i == j {
                    if v <= 0. {
                        return Err(LinearError::NotPositiveDefinite);
                    }
                    v.sqrt()
                } else {
                    v / l[j * n + j]
                };
            }
        }
        Ok(Self { n, l })
    }
    pub(crate) fn lower(&self) -> &[f64] {
        &self.l
    }
    pub(crate) fn solve(&self, rhs: &[f64]) -> Result<Vec<f64>, LinearError> {
        let n = self.n;
        if rhs.len() != n || !rhs.iter().all(|x| x.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        let mut x = rhs.to_vec();
        for i in 0..n {
            for j in 0..i {
                x[i] -= self.l[i * n + j] * x[j]
            }
            x[i] /= self.l[i * n + i];
        }
        for i in (0..n).rev() {
            for j in i + 1..n {
                x[i] -= self.l[j * n + i] * x[j]
            }
            x[i] /= self.l[i * n + i];
        }
        if !x.iter().all(|x| x.is_finite()) {
            return Err(LinearError::NumericalBreakdown);
        }
        Ok(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn factor_and_solve() {
        let factor = Cholesky::new(&[4., 2., 2., 5.]).unwrap();
        assert_eq!(factor.lower(), [2., 0., 1., 2.]);
        assert_eq!(factor.solve(&[8., 12.]).unwrap(), [1., 2.]);
        assert!(factor.solve(&[0.]).is_err());
        assert!(Cholesky::new(&[1., 2., 2., 1.]).is_err());
        assert!(Cholesky::new(&[1., 0., 1., 1.]).is_err());
        assert!(validate(&[]).is_err());
    }
}
