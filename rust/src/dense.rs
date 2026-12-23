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

/// Solve `A x = b` for a symmetric positive semidefinite `A` by Cholesky factorization with complete (diagonal) pivoting,
/// as LAPACK `dpstrf` does. Elimination stops at the first pivot at or below `n ε` times the largest diagonal entry: the
/// pivots before it give the numerical rank. Of the solutions of the leading block, the one of least Euclidean norm is
/// returned, so the dependent unknowns share the load. A consistent singular system, such as a set of redundant joint rows,
/// then has a solution whose residual is at roundoff. The caller must check the
/// equations: an inconsistent right side leaves a residual. `limit` bounds the dimension. Returns the solution and the rank.
pub(crate) fn solve_semidefinite(
    matrix: &[f64],
    rhs: &[f64],
    limit: usize,
) -> Result<(Vec<f64>, usize), LinearError> {
    let n = validate_with_limit(matrix, limit)?;
    if rhs.len() != n || !rhs.iter().all(|x| x.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let mut a = matrix.to_vec();
    let mut order: Vec<usize> = (0..n).collect();
    let largest = (0..n).map(|i| a[i * n + i]).fold(0_f64, f64::max);
    let floor = n as f64 * f64::EPSILON * largest;
    let mut rank = 0;
    while rank < n {
        let k = rank;
        let p = (k..n)
            .max_by(|&i, &j| a[i * n + i].total_cmp(&a[j * n + j]))
            .unwrap_or(k);
        if a[p * n + p] <= floor || a[p * n + p].is_nan() {
            break;
        }
        if p != k {
            for j in 0..n {
                a.swap(k * n + j, p * n + j);
            }
            for i in 0..n {
                a.swap(i * n + k, i * n + p);
            }
            order.swap(k, p);
        }
        let pivot = a[k * n + k].sqrt();
        a[k * n + k] = pivot;
        for i in k + 1..n {
            a[i * n + k] /= pivot;
        }
        for j in k + 1..n {
            let ljk = a[j * n + k];
            for i in j..n {
                a[i * n + j] -= a[i * n + k] * ljk;
            }
            // Keep the trailing block symmetric for the next pivot search.
            for i in j + 1..n {
                a[j * n + i] = a[i * n + j];
            }
        }
        rank += 1;
    }
    let mut y: Vec<f64> = order[..rank].iter().map(|&i| rhs[i]).collect();
    for i in 0..rank {
        for j in 0..i {
            y[i] -= a[i * n + j] * y[j];
        }
        y[i] /= a[i * n + i];
    }
    for i in (0..rank).rev() {
        for j in i + 1..rank {
            y[i] -= a[j * n + i] * y[j];
        }
        y[i] /= a[i * n + i];
    }
    // The basic solution leaves the dependent unknowns at zero. Remove its part in the null space [-W; I] with
    // W = L11⁻ᵀ L21ᵀ, which gives the solution of least norm: duplicate rows share their impulse equally.
    let free = n - rank;
    if free > 0 && rank > 0 {
        let mut w = vec![0.; rank * free];
        for c in 0..free {
            let row = (rank + c) * n;
            for i in (0..rank).rev() {
                let mut v = a[row + i];
                for j in i + 1..rank {
                    v -= a[j * n + i] * w[j * free + c];
                }
                w[i * free + c] = v / a[i * n + i];
            }
        }
        let mut gram = vec![0.; free * free];
        for p in 0..free {
            for q in 0..=p {
                let dot: f64 = (0..rank).map(|i| w[i * free + p] * w[i * free + q]).sum();
                let value = dot + f64::from(u8::from(p == q));
                gram[p * free + q] = value;
                gram[q * free + p] = value;
            }
        }
        let t: Vec<f64> = (0..free)
            .map(|c| (0..rank).map(|i| w[i * free + c] * y[i]).sum())
            .collect();
        let s = Cholesky::with_limit(&gram, limit)?.solve(&t)?;
        for (i, yi) in y.iter_mut().enumerate() {
            *yi -= (0..free).map(|c| w[i * free + c] * s[c]).sum::<f64>();
        }
        y.extend(s);
    }
    let mut x = vec![0.; n];
    for (k, &i) in order[..y.len()].iter().enumerate() {
        x[i] = y[k];
    }
    if !x.iter().all(|v| v.is_finite()) {
        return Err(LinearError::NumericalBreakdown);
    }
    Ok((x, rank))
}

/// Solve `A X = B` for a square `A` without symmetry, by Gaussian elimination with row pivoting. `rhs` holds the rows of `B`. The
/// entries of `A` must be of the order of one. The unknown of a dependent column is zero, so redundant but consistent equations
/// have a solution. The caller must check the equations when `A` can be singular. Returns None for a value that is not finite.
pub(crate) fn solve_general(matrix: &[f64], rhs: &[f64], n: usize) -> Option<Vec<f64>> {
    if n == 0 || matrix.len() != n * n || !rhs.len().is_multiple_of(n) {
        return None;
    }
    let m = rhs.len() / n;
    let width = n + m;
    let mut a = Vec::with_capacity(n * width);
    for i in 0..n {
        a.extend_from_slice(&matrix[i * n..(i + 1) * n]);
        a.extend_from_slice(&rhs[i * m..(i + 1) * m]);
    }
    if !a.iter().all(|v| v.is_finite()) {
        return None;
    }
    let mut pivots = Vec::with_capacity(n);
    for column in 0..n {
        let k = pivots.len();
        let size = |i: usize| a[i * width + column].abs();
        let pivot = (k..n).max_by(|&i, &j| size(i).total_cmp(&size(j)))?;
        if size(pivot) <= 64. * n as f64 * f64::EPSILON {
            continue;
        }
        if pivot != k {
            for j in column..width {
                a.swap(k * width + j, pivot * width + j);
            }
        }
        let (head, tail) = a.split_at_mut((k + 1) * width);
        let row = &head[k * width + column..];
        for other in tail.chunks_exact_mut(width) {
            let factor = other[column] / row[0];
            if factor != 0. {
                for (v, r) in other[column..].iter_mut().zip(row) {
                    *v -= factor * r;
                }
            }
        }
        pivots.push(column);
        if pivots.len() == n {
            break;
        }
    }
    let mut x = vec![0.; n * m];
    for (k, &column) in pivots.iter().enumerate().rev() {
        let row = &a[k * width..(k + 1) * width];
        for r in 0..m {
            let sum: f64 = (column + 1..n).map(|j| row[j] * x[j * m + r]).sum();
            x[column * m + r] = (row[n + r] - sum) / row[column];
        }
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn general_solve_pivots_and_drops_dependent_columns() {
        let a = [0., 2., 1., 1., 0., -1., 3., 1., 0.];
        let x = solve_general(&a, &[7., 0., -2., 1., 5., 3.], 3).unwrap();
        for (v, e) in x.iter().zip([1., 1., 2., 0., 3., 0.]) {
            assert!((v - e).abs() < 1e-14, "{x:?}");
        }
        assert_eq!(
            solve_general(&[1., 2., 2., 4.], &[1., 2.], 2),
            Some(vec![1., 0.])
        );
        assert_eq!(
            solve_general(&[0., 1., 0., 2.], &[2., 4.], 2),
            Some(vec![0., 2.])
        );
        assert!(solve_general(&[1., 2.], &[1.], 1).is_none());
        assert!(solve_general(&[f64::NAN], &[1.], 1).is_none());
    }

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
