//! Shared small-system factorization for modal analysis and implicit dynamics.
use crate::linear::LinearError;

pub(crate) const MAX_DOF: usize = 256;

/// Dot product of two slices, summed from the first entry. The shorter slice sets the length. The one
/// implementation for the vector solvers, the descriptor, the FFRF body and the Lanczos iteration.
pub(crate) fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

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

/// Householder reflections of a QR factorization of a column-major `m × n` matrix, applied to `z` from the last to the
/// first (`z ← Q z`). `a` holds the vectors below the diagonal with an implicit unit head; `tau` their factors.
fn apply_q(a: &[f64], m: usize, tau: &[f64], z: &mut [f64]) {
    for (k, &t) in tau.iter().enumerate().rev() {
        let column = &a[k * m..(k + 1) * m];
        let dot = z[k] + (k + 1..m).map(|i| column[i] * z[i]).sum::<f64>();
        let factor = t * dot;
        z[k] -= factor;
        for i in k + 1..m {
            z[i] -= factor * column[i];
        }
    }
}

/// Reduce column `k` of a column-major `m × n` matrix to `[β, 0, ...]` from row `k` down by a Householder reflection and apply
/// it to the columns after `k`. Returns the factor τ (zero for a column that is already reduced).
fn householder_step(a: &mut [f64], m: usize, n: usize, k: usize) -> f64 {
    let column = &mut a[k * m..(k + 1) * m];
    let tail = (k + 1..m).fold(0_f64, |r, i| crate::math::hypot(r, column[i]));
    if tail == 0. {
        return 0.;
    }
    let alpha = column[k];
    let norm = crate::math::hypot(alpha, tail);
    let beta = if alpha >= 0. { -norm } else { norm };
    let tau = (beta - alpha) / beta;
    let scale = 1. / (alpha - beta);
    for v in &mut column[k + 1..] {
        *v *= scale;
    }
    column[k] = beta;
    let (head, rest) = a.split_at_mut((k + 1) * m);
    let v = &head[k * m..];
    for other in rest.chunks_exact_mut(m).take(n - k - 1) {
        let dot = other[k] + (k + 1..m).map(|i| v[i] * other[i]).sum::<f64>();
        let factor = tau * dot;
        other[k] -= factor;
        for i in k + 1..m {
            other[i] -= factor * v[i];
        }
    }
    tau
}

/// `colPivHouseholderQr().solve(b)` of Eigen 3.4 for the row-major `rows × cols` matrix `matrix`: Householder QR with column
/// pivoting by the largest updated column norm, and the basic solution, which is zero at the columns after the nonzero pivots
/// (a column whose squared norm falls below `(ε max norm)² (rows - k) / rows`). For a singular square matrix this is not the
/// solution of least norm. The norms are downdated as in Eigen and recomputed when they lose more than half their digits.
/// Refused when `rows · cols` exceeds `limit` entries or an entry is not finite.
pub(crate) fn col_piv_householder_solve(
    matrix: &[f64],
    rows: usize,
    cols: usize,
    rhs: &[f64],
    limit: usize,
) -> Result<Vec<f64>, LinearError> {
    if rows == 0
        || cols == 0
        || rows
            .checked_mul(cols)
            .is_none_or(|size| size > limit || size != matrix.len())
        || rhs.len() != rows
        || !matrix.iter().chain(rhs).all(|x| x.is_finite())
    {
        return Err(LinearError::InvalidInput);
    }
    let size = rows.min(cols);
    // Column-major copy.
    let mut a = vec![0.; rows * cols];
    for i in 0..rows {
        for j in 0..cols {
            a[j * rows + i] = matrix[i * cols + j];
        }
    }
    let squared = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>();
    let mut direct: Vec<f64> = (0..cols)
        .map(|j| squared(&a[j * rows..(j + 1) * rows]).sqrt())
        .collect();
    let mut updated = direct.clone();
    let largest = updated.iter().copied().fold(0., f64::max);
    let threshold = (largest * f64::EPSILON).powi(2) / rows as f64;
    let downdate = f64::EPSILON.sqrt();
    let mut order: Vec<usize> = (0..cols).collect();
    let mut tau = vec![0.; size];
    let mut nonzero = size;
    for k in 0..size {
        // maxCoeff gives the first of equal values.
        let mut biggest = k;
        for j in k + 1..cols {
            if updated[j] > updated[biggest] {
                biggest = j;
            }
        }
        if nonzero == size && updated[biggest] * updated[biggest] < threshold * (rows - k) as f64 {
            nonzero = k;
        }
        if biggest != k {
            for i in 0..rows {
                a.swap(k * rows + i, biggest * rows + i);
            }
            updated.swap(k, biggest);
            direct.swap(k, biggest);
            order.swap(k, biggest);
        }
        // makeHouseholderInPlace.
        let column = &mut a[k * rows..(k + 1) * rows];
        let tail = squared(&column[k + 1..]);
        let c0 = column[k];
        if tail <= f64::MIN_POSITIVE {
            tau[k] = 0.;
            column[k + 1..].iter_mut().for_each(|v| *v = 0.);
        } else {
            let beta = if c0 >= 0. {
                -(c0 * c0 + tail).sqrt()
            } else {
                (c0 * c0 + tail).sqrt()
            };
            let scale = c0 - beta;
            column[k + 1..].iter_mut().for_each(|v| *v /= scale);
            tau[k] = (beta - c0) / beta;
            column[k] = beta;
        }
        // applyHouseholderOnTheLeft of the columns after k.
        let (head, rest) = a.split_at_mut((k + 1) * rows);
        let v = &head[k * rows..];
        if tau[k] != 0. {
            for other in rest.chunks_exact_mut(rows) {
                let dot = other[k] + (k + 1..rows).map(|i| v[i] * other[i]).sum::<f64>();
                other[k] -= tau[k] * dot;
                for i in k + 1..rows {
                    other[i] -= tau[k] * v[i] * dot;
                }
            }
        }
        for j in k + 1..cols {
            if updated[j] != 0. {
                let ratio = a[j * rows + k].abs() / updated[j];
                let temp = ((1. + ratio) * (1. - ratio)).max(0.);
                let lost = temp * (updated[j] / direct[j]).powi(2);
                if lost <= downdate {
                    direct[j] = squared(&a[j * rows + k + 1..(j + 1) * rows]).sqrt();
                    updated[j] = direct[j];
                } else {
                    updated[j] *= temp.sqrt();
                }
            }
        }
    }
    let mut x = vec![0.; cols];
    if nonzero == 0 {
        return Ok(x);
    }
    let mut c = rhs.to_vec();
    for k in 0..nonzero {
        if tau[k] == 0. {
            continue;
        }
        let v = &a[k * rows..(k + 1) * rows];
        let dot = c[k] + (k + 1..rows).map(|i| v[i] * c[i]).sum::<f64>();
        c[k] -= tau[k] * dot;
        for i in k + 1..rows {
            c[i] -= tau[k] * v[i] * dot;
        }
    }
    for i in (0..nonzero).rev() {
        let sum: f64 = (i + 1..nonzero).map(|j| a[j * rows + i] * c[j]).sum();
        c[i] = (c[i] - sum) / a[i * rows + i];
    }
    for (i, &j) in order.iter().enumerate().take(nonzero) {
        x[j] = c[i];
    }
    if x.iter().all(|v| v.is_finite()) {
        Ok(x)
    } else {
        Err(LinearError::NumericalBreakdown)
    }
}

/// The least change `u` with `Aᵀ u = b` and its impulses `x` with `u = A x`, for the column-major `m × n` matrix `A` whose
/// columns are scaled constraint rows, by QR factorization with column pivoting (rank revealing). The columns after the
/// numerical rank (`max(m, n) ε |R₁₁|`) depend on the leading ones; the equations are met in the least-squares sense, so two
/// copies of a row whose targets differ share the difference. Of the impulses that give `u`, the ones of least norm are
/// returned: dependent rows share their impulse. `u` is formed from the orthogonal factor, so its rounding error is ε times
/// the size of `u`, also when the impulses are large and cancel. Refused when `m · n` exceeds `limit` entries.
pub(crate) fn constrained_correction(
    matrix: &[f64],
    m: usize,
    n: usize,
    rhs: &[f64],
    limit: usize,
) -> Result<(Vec<f64>, Vec<f64>), LinearError> {
    if n == 0
        || m == 0
        || m.checked_mul(n)
            .is_none_or(|size| size > limit || size != matrix.len())
        || rhs.len() != n
    {
        return Err(LinearError::InvalidInput);
    }
    if !matrix.iter().chain(rhs).all(|x| x.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let mut a = matrix.to_vec();
    let mut order: Vec<usize> = (0..n).collect();
    let mut tau = Vec::with_capacity(n.min(m));
    let column_norm = |a: &[f64], j: usize, k: usize| {
        (k..m).fold(0_f64, |r, i| crate::math::hypot(r, a[j * m + i]))
    };
    let mut floor = 0.;
    let mut rank = 0;
    while rank < n.min(m) {
        let k = rank;
        let norms: Vec<f64> = (k..n).map(|j| column_norm(&a, j, k)).collect();
        let (offset, &largest) = norms
            .iter()
            .enumerate()
            .max_by(|x, y| x.1.total_cmp(y.1))
            .unwrap_or((0, &0.));
        if k == 0 {
            floor = m.max(n) as f64 * f64::EPSILON * largest;
        }
        if largest <= floor || largest == 0. {
            break;
        }
        let p = k + offset;
        if p != k {
            for i in 0..m {
                a.swap(k * m + i, p * m + i);
            }
            order.swap(k, p);
        }
        tau.push(householder_step(&mut a, m, n, k));
        rank += 1;
    }
    if rank == 0 {
        return Ok((vec![0.; m], vec![0.; n]));
    }
    let r = rank;
    let at = |i: usize, j: usize| a[j * m + i];
    // T = [R11ᵀ; R12ᵀ] (n × r) has full column rank: solve T w = Pᵀ b in the least-squares sense by its own QR.
    let mut t = vec![0.; n * r];
    for j in 0..r {
        for i in 0..n {
            t[j * n + i] = if i >= j { at(j, i) } else { 0. };
        }
    }
    let mut y: Vec<f64> = order.iter().map(|&i| rhs[i]).collect();
    let mut t_tau = Vec::with_capacity(r);
    for k in 0..r {
        t_tau.push(householder_step(&mut t, n, r, k));
    }
    // y ← Q_Tᵀ y: the reflections in order.
    for (k, &h) in t_tau.iter().enumerate() {
        let v = &t[k * n..(k + 1) * n];
        let dot = y[k] + (k + 1..n).map(|i| v[i] * y[i]).sum::<f64>();
        let factor = h * dot;
        y[k] -= factor;
        for i in k + 1..n {
            y[i] -= factor * v[i];
        }
    }
    let mut w = vec![0.; r];
    for i in (0..r).rev() {
        let sum: f64 = (i + 1..r).map(|j| t[j * n + i] * w[j]).sum();
        w[i] = (y[i] - sum) / t[i * n + i];
    }
    // u = Q [w; 0].
    let mut u = vec![0.; m];
    u[..r].copy_from_slice(&w);
    apply_q(&a, m, &tau, &mut u);
    // Impulses: R11 x1 + R12 x2 = w, of least norm through W = R11⁻¹ R12.
    let back = |b: &mut [f64]| {
        for i in (0..r).rev() {
            let sum: f64 = (i + 1..r).map(|j| at(i, j) * b[j]).sum();
            b[i] = (b[i] - sum) / at(i, i);
        }
    };
    let mut x = w;
    back(&mut x);
    let free = n - r;
    if free > 0 {
        let mut columns = vec![0.; r * free];
        for c in 0..free {
            let mut b: Vec<f64> = (0..r).map(|i| at(i, r + c)).collect();
            back(&mut b);
            columns[c * r..(c + 1) * r].copy_from_slice(&b);
        }
        let mut gram = vec![0.; free * free];
        for p in 0..free {
            for q in 0..=p {
                let dot: f64 = (0..r)
                    .map(|i| columns[p * r + i] * columns[q * r + i])
                    .sum();
                let value = dot + f64::from(u8::from(p == q));
                gram[p * free + q] = value;
                gram[q * free + p] = value;
            }
        }
        let t: Vec<f64> = (0..free)
            .map(|c| (0..r).map(|i| columns[c * r + i] * x[i]).sum())
            .collect();
        let s = Cholesky::with_limit(&gram, n)?.solve(&t)?;
        for (i, xi) in x.iter_mut().enumerate() {
            *xi -= (0..free).map(|c| columns[c * r + i] * s[c]).sum::<f64>();
        }
        x.extend(s);
    }
    let mut impulses = vec![0.; n];
    for (k, &i) in order.iter().enumerate() {
        impulses[i] = x[k];
    }
    if !u.iter().chain(&impulses).all(|v| v.is_finite()) {
        return Err(LinearError::NumericalBreakdown);
    }
    Ok((u, impulses))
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
    fn dot_sums_products_over_the_shorter_slice() {
        assert_eq!(dot(&[1., -2., 3.], &[4., 5., -6.]), -24.);
        assert_eq!(dot(&[1., 2., 3.], &[2.]), 2.);
        assert_eq!(dot(&[], &[1.]), 0.);
        assert!(dot(&[f64::INFINITY], &[0.]).is_nan());
    }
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
