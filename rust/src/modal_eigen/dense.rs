//! Small dense kernels: complex Schur form, Householder QR, one-sided Jacobi
//! SVD and symmetric eigenvalues. They serve the projected problems of the
//! Krylov-Schur and Lanczos iterations, of at most a few hundred unknowns.
use super::{complex::C64, ModalError};

/// Dense complex matrix in row-major storage.
#[derive(Clone, Debug, PartialEq)]
pub struct CMat {
    pub rows: usize,
    pub cols: usize,
    pub data: Vec<C64>,
}

impl CMat {
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![C64::ZERO; rows * cols],
        }
    }

    pub fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        for i in 0..n {
            m.data[i * n + i] = C64::ONE;
        }
        m
    }

    pub fn get(&self, i: usize, j: usize) -> C64 {
        self.data[i * self.cols + j]
    }

    pub fn set(&mut self, i: usize, j: usize, v: C64) {
        self.data[i * self.cols + j] = v;
    }

    /// Product of two matrices.
    pub fn mul(&self, other: &CMat) -> CMat {
        let mut out = CMat::zeros(self.rows, other.cols);
        for i in 0..self.rows {
            for k in 0..self.cols {
                let a = self.get(i, k);
                if a == C64::ZERO {
                    continue;
                }
                for j in 0..other.cols {
                    out.data[i * other.cols + j] += a * other.get(k, j);
                }
            }
        }
        out
    }

    /// Conjugate transpose.
    pub fn adjoint(&self) -> CMat {
        let mut out = CMat::zeros(self.cols, self.rows);
        for i in 0..self.rows {
            for j in 0..self.cols {
                out.set(j, i, self.get(i, j).conj());
            }
        }
        out
    }

    /// Frobenius norm of the leading `rows` by `cols` block.
    pub fn block_norm(&self, rows: usize, cols: usize) -> f64 {
        let mut s = 0.;
        for i in 0..rows {
            for j in 0..cols {
                s += self.get(i, j).norm_sqr();
            }
        }
        s.sqrt()
    }
}

// Rotation G = [[c, s], [-conj(s), c]] with real c that maps (a, b) to (r, 0).
fn givens(a: C64, b: C64) -> (f64, C64) {
    let ab = b.abs();
    if ab == 0. {
        return (1., C64::ZERO);
    }
    let aa = a.abs();
    if aa == 0. {
        return (0., b.conj() / ab);
    }
    let norm = aa.hypot(ab);
    (aa / norm, (a / aa) * b.conj() / norm)
}

// Rows k and k+1 of `m` from column `first`: m <- G m.
fn rotate_rows(m: &mut CMat, k: usize, c: f64, s: C64, first: usize) {
    for j in first..m.cols {
        let (t1, t2) = (m.get(k, j), m.get(k + 1, j));
        m.set(k, j, t1.scale(c) + s * t2);
        m.set(k + 1, j, t2.scale(c) - s.conj() * t1);
    }
}

// Columns k and k+1 of `m` up to row `last` (exclusive): m <- m Gᴴ.
fn rotate_columns(m: &mut CMat, k: usize, c: f64, s: C64, last: usize) {
    for i in 0..last {
        let (h1, h2) = (m.get(i, k), m.get(i, k + 1));
        m.set(i, k, h1.scale(c) + h2 * s.conj());
        m.set(i, k + 1, h2.scale(c) - h1 * s);
    }
}

/// Schur form `A = U T Uᴴ` of a square complex matrix, with upper triangular
/// `T` and unitary `U` (Eigen `ComplexSchur`). The order of the eigenvalues on
/// the diagonal of `T` is unspecified.
pub fn complex_schur(a: &CMat) -> Result<(CMat, CMat), ModalError> {
    let n = a.rows;
    if a.cols != n || a.data.iter().any(|v| !v.is_finite()) {
        return Err(ModalError::InvalidInput);
    }
    let mut h = a.clone();
    let mut u = CMat::identity(n);
    // Householder reduction to upper Hessenberg form.
    for k in 0..n.saturating_sub(2) {
        let norm = (k + 1..n)
            .map(|i| h.get(i, k).norm_sqr())
            .sum::<f64>()
            .sqrt();
        let tail = (k + 2..n).map(|i| h.get(i, k).norm_sqr()).sum::<f64>();
        if norm == 0. || tail == 0. {
            continue;
        }
        let x0 = h.get(k + 1, k);
        let phase = if x0.abs() == 0. {
            C64::ONE
        } else {
            x0 / x0.abs()
        };
        let mut v: Vec<C64> = (k + 1..n).map(|i| h.get(i, k)).collect();
        v[0] += phase.scale(norm);
        let vn = v.iter().map(|z| z.norm_sqr()).sum::<f64>().sqrt();
        for z in &mut v {
            *z = *z / vn;
        }
        // H <- P H P with P = I - 2 v vᴴ on the rows and columns k+1...
        for j in 0..n {
            let mut w = C64::ZERO;
            for (t, vi) in v.iter().enumerate() {
                w += vi.conj() * h.get(k + 1 + t, j);
            }
            for (t, vi) in v.iter().enumerate() {
                let r = h.get(k + 1 + t, j) - (*vi * w).scale(2.);
                h.set(k + 1 + t, j, r);
            }
        }
        for mat in [&mut h, &mut u] {
            for i in 0..n {
                let mut w = C64::ZERO;
                for (t, vi) in v.iter().enumerate() {
                    w += mat.get(i, k + 1 + t) * *vi;
                }
                for (t, vi) in v.iter().enumerate() {
                    let r = mat.get(i, k + 1 + t) - (w * vi.conj()).scale(2.);
                    mat.set(i, k + 1 + t, r);
                }
            }
        }
        for i in k + 2..n {
            h.set(i, k, C64::ZERO);
        }
    }
    // Shifted QR iteration with Givens rotations.
    let scale = h.data.iter().fold(0., |m: f64, z| m.max(z.abs()));
    let eps = f64::EPSILON;
    let mut hi = n.saturating_sub(1);
    let mut iterations = 0usize;
    while hi > 0 {
        let mut l = 0;
        for k in (1..=hi).rev() {
            let small = h.get(k, k - 1).abs();
            let local = h.get(k - 1, k - 1).abs() + h.get(k, k).abs();
            let local = if local == 0. { scale } else { local };
            if small <= eps * local {
                h.set(k, k - 1, C64::ZERO);
                l = k;
                break;
            }
        }
        if l == hi {
            hi -= 1;
            iterations = 0;
            continue;
        }
        iterations += 1;
        if iterations > 60 * n.max(2) {
            return Err(ModalError::NoConvergence);
        }
        // Wilkinson shift, or an exceptional one when the iteration stalls.
        let (p, q, r, s) = (
            h.get(hi - 1, hi - 1),
            h.get(hi - 1, hi),
            h.get(hi, hi - 1),
            h.get(hi, hi),
        );
        let mu = if iterations % 11 == 10 {
            s + C64::new(r.abs() + h.get(hi - 1, hi.saturating_sub(2)).abs(), 0.)
        } else {
            // Eigenvalues of the trailing block are (p + s)/2 -+ sqrt(((p - s)/2)² + q r).
            let half = (p - s).scale(0.5);
            let disc = (half * half + q * r).sqrt();
            let mid = (p + s).scale(0.5);
            if (mid - disc - s).abs() <= (mid + disc - s).abs() {
                mid - disc
            } else {
                mid + disc
            }
        };
        let mut x = h.get(l, l) - mu;
        let mut y = h.get(l + 1, l);
        for k in l..hi {
            if k > l {
                x = h.get(k, k - 1);
                y = h.get(k + 1, k - 1);
            }
            let (c, sn) = givens(x, y);
            rotate_rows(&mut h, k, c, sn, k.saturating_sub(1));
            rotate_columns(&mut h, k, c, sn, (k + 3).min(hi + 1));
            rotate_columns(&mut u, k, c, sn, n);
            if k > l {
                h.set(k + 1, k - 1, C64::ZERO);
            }
        }
    }
    for i in 1..n {
        for j in 0..i {
            h.set(i, j, C64::ZERO);
        }
    }
    Ok((u, h))
}

/// Move the eigenvalue at position `i` of the Schur form `U T Uᴴ` up to
/// position `j < i` by swaps of adjacent diagonal entries.
pub fn move_eigenvalue_up(u: &mut CMat, t: &mut CMat, i: usize, j: usize) {
    let n = t.rows;
    for k in (j..i).rev() {
        let (a, b, c) = (t.get(k, k), t.get(k + 1, k + 1), t.get(k, k + 1));
        // Unitary G whose first column is the eigenvector of [[a, c], [0, b]] for b.
        let (x1, x2) = (c, b - a);
        let len = x1.abs().hypot(x2.abs());
        if len == 0. {
            continue;
        }
        let g = [[x1 / len, -x2.conj() / len], [x2 / len, x1.conj() / len]];
        // T <- Gᴴ T G on rows and columns k, k+1.
        for col in 0..n {
            let (t1, t2) = (t.get(k, col), t.get(k + 1, col));
            t.set(k, col, g[0][0].conj() * t1 + g[1][0].conj() * t2);
            t.set(k + 1, col, g[0][1].conj() * t1 + g[1][1].conj() * t2);
        }
        for row in 0..n {
            let (t1, t2) = (t.get(row, k), t.get(row, k + 1));
            t.set(row, k, t1 * g[0][0] + t2 * g[1][0]);
            t.set(row, k + 1, t1 * g[0][1] + t2 * g[1][1]);
        }
        for row in 0..u.rows {
            let (u1, u2) = (u.get(row, k), u.get(row, k + 1));
            u.set(row, k, u1 * g[0][0] + u2 * g[1][0]);
            u.set(row, k + 1, u1 * g[0][1] + u2 * g[1][1]);
        }
        t.set(k + 1, k, C64::ZERO);
    }
}

/// Orthonormal basis of the columns of `x` by Householder QR: the first
/// `x.len()` columns of `Q`, also for dependent columns (Eigen `householderQ`).
pub fn orthonormalize(x: &[Vec<C64>]) -> Vec<Vec<C64>> {
    let k = x.len();
    let n = x.first().map_or(0, Vec::len);
    let mut a: Vec<Vec<C64>> = x.to_vec();
    let mut reflectors: Vec<Option<Vec<C64>>> = Vec::with_capacity(k);
    for j in 0..k.min(n) {
        let norm = a[j][j..].iter().map(|z| z.norm_sqr()).sum::<f64>().sqrt();
        if norm == 0. {
            reflectors.push(None);
            continue;
        }
        let x0 = a[j][j];
        let phase = if x0.abs() == 0. {
            C64::ONE
        } else {
            x0 / x0.abs()
        };
        let mut v: Vec<C64> = a[j][j..].to_vec();
        v[0] += phase.scale(norm);
        let vn = v.iter().map(|z| z.norm_sqr()).sum::<f64>().sqrt();
        for z in &mut v {
            *z = *z / vn;
        }
        for col in a.iter_mut().skip(j) {
            let mut w = C64::ZERO;
            for (t, vi) in v.iter().enumerate() {
                w += vi.conj() * col[j + t];
            }
            for (t, vi) in v.iter().enumerate() {
                col[j + t] -= (*vi * w).scale(2.);
            }
        }
        reflectors.push(Some(v));
    }
    let mut q: Vec<Vec<C64>> = (0..k)
        .map(|c| {
            let mut e = vec![C64::ZERO; n];
            if c < n {
                e[c] = C64::ONE;
            }
            e
        })
        .collect();
    for (j, refl) in reflectors.iter().enumerate().rev() {
        let Some(v) = refl else { continue };
        for col in &mut q {
            let mut w = C64::ZERO;
            for (t, vi) in v.iter().enumerate() {
                w += vi.conj() * col[j + t];
            }
            for (t, vi) in v.iter().enumerate() {
                col[j + t] -= (*vi * w).scale(2.);
            }
        }
    }
    q
}

/// Singular values in descending order and right singular vectors (columns)
/// of the matrix whose columns are `a`, by one-sided Jacobi rotations.
pub fn jacobi_svd(a: &[Vec<f64>]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let q = a.len();
    let mut w: Vec<Vec<f64>> = a.to_vec();
    let mut v: Vec<Vec<f64>> = (0..q)
        .map(|i| (0..q).map(|j| f64::from(i == j)).collect())
        .collect();
    for _ in 0..60 {
        let mut rotated = false;
        for p in 0..q {
            for r in p + 1..q {
                let alpha: f64 = w[p].iter().map(|x| x * x).sum();
                let beta: f64 = w[r].iter().map(|x| x * x).sum();
                let gamma: f64 = w[p].iter().zip(&w[r]).map(|(x, y)| x * y).sum();
                if gamma == 0. || gamma.abs() <= f64::EPSILON * (alpha * beta).sqrt() {
                    continue;
                }
                rotated = true;
                let zeta = (beta - alpha) / (2. * gamma);
                let t = zeta.signum() / (zeta.abs() + (1. + zeta * zeta).sqrt());
                let t = if zeta == 0. { 1. } else { t };
                let c = 1. / (1. + t * t).sqrt();
                let s = c * t;
                for mat in [&mut w, &mut v] {
                    for i in 0..mat[p].len() {
                        let (x, y) = (mat[p][i], mat[r][i]);
                        mat[p][i] = c * x - s * y;
                        mat[r][i] = s * x + c * y;
                    }
                }
            }
        }
        if !rotated {
            break;
        }
    }
    let mut order: Vec<usize> = (0..q).collect();
    let sigma: Vec<f64> = w
        .iter()
        .map(|c| c.iter().fold(0., |s: f64, x| s.hypot(*x)))
        .collect();
    order.sort_by(|&i, &j| sigma[j].total_cmp(&sigma[i]));
    (
        order.iter().map(|&i| sigma[i]).collect(),
        order.iter().map(|&i| v[i].clone()).collect(),
    )
}

/// Eigenvalues in ascending order and orthonormal eigenvectors (columns) of a
/// symmetric matrix given by its columns, by cyclic Jacobi rotations.
#[allow(clippy::needless_range_loop)]
pub fn symmetric_eigen(a: &[Vec<f64>]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    let mut m: Vec<Vec<f64>> = a.to_vec();
    for i in 0..n {
        for j in 0..i {
            let avg = 0.5 * (m[i][j] + m[j][i]);
            m[i][j] = avg;
            m[j][i] = avg;
        }
    }
    // Columns of v are the eigenvectors; v[k][i] is entry i of vector k.
    let mut v: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| f64::from(i == j)).collect())
        .collect();
    for _ in 0..100 {
        let mut off = 0.;
        let mut diag = 0.;
        for i in 0..n {
            diag += m[i][i] * m[i][i];
            for j in 0..i {
                off += m[i][j] * m[i][j];
            }
        }
        if off <= 1e-34 * diag.max(f64::MIN_POSITIVE) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = m[p][q];
                if apq == 0. {
                    continue;
                }
                let delta = 0.5 * (m[q][q] - m[p][p]);
                let t = if delta == 0. {
                    1.
                } else {
                    delta.signum() / (delta.abs() + (delta * delta + apq * apq).sqrt()) * apq
                };
                let c = 1. / (1. + t * t).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (x, y) = (m[k][p], m[k][q]);
                    m[k][p] = c * x - s * y;
                    m[k][q] = s * x + c * y;
                }
                for k in 0..n {
                    let (x, y) = (m[p][k], m[q][k]);
                    m[p][k] = c * x - s * y;
                    m[q][k] = s * x + c * y;
                }
                for i in 0..n {
                    let (x, y) = (v[p][i], v[q][i]);
                    v[p][i] = c * x - s * y;
                    v[q][i] = s * x + c * y;
                }
            }
        }
    }
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&i, &j| m[i][i].total_cmp(&m[j][j]));
    (
        order.iter().map(|&i| m[i][i]).collect(),
        order.iter().map(|&i| v[i].clone()).collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lcg(seed: &mut u64) -> f64 {
        *seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((*seed >> 11) as f64 / (1u64 << 53) as f64) * 2. - 1.
    }

    #[test]
    fn schur_reconstructs_and_reorders() {
        let mut seed = 7;
        for n in [1usize, 2, 5, 12, 30] {
            let mut a = CMat::zeros(n, n);
            for z in &mut a.data {
                *z = C64::new(lcg(&mut seed), lcg(&mut seed));
            }
            let (mut u, mut t) = complex_schur(&a).unwrap();
            let back = u.mul(&t).mul(&u.adjoint());
            for (x, y) in back.data.iter().zip(&a.data) {
                assert!((*x - *y).abs() < 1e-12, "n={n}");
            }
            for i in 1..n {
                for j in 0..i {
                    assert_eq!(t.get(i, j), C64::ZERO);
                }
            }
            if n > 2 {
                let before: Vec<C64> = (0..n).map(|i| t.get(i, i)).collect();
                move_eigenvalue_up(&mut u, &mut t, n - 1, 0);
                assert!((t.get(0, 0) - before[n - 1]).abs() < 1e-12);
                let back = u.mul(&t).mul(&u.adjoint());
                for (x, y) in back.data.iter().zip(&a.data) {
                    assert!((*x - *y).abs() < 1e-11);
                }
            }
        }
    }

    #[test]
    fn qr_svd_and_symmetric() {
        let mut seed = 3;
        let x: Vec<Vec<C64>> = (0..4)
            .map(|_| {
                (0..9)
                    .map(|_| C64::new(lcg(&mut seed), lcg(&mut seed)))
                    .collect()
            })
            .collect();
        let q = orthonormalize(&x);
        for i in 0..4 {
            for j in 0..4 {
                let d = super::super::complex::dotc(&q[i], &q[j]);
                assert!((d - C64::real(f64::from(i == j))).abs() < 1e-14);
            }
        }
        // A dependent column still gives an orthonormal set.
        let dep = vec![x[0].clone(), x[0].clone()];
        let q = orthonormalize(&dep);
        assert!((super::super::complex::dotc(&q[1], &q[1]).re - 1.).abs() < 1e-14);
        let cols: Vec<Vec<f64>> = (0..3)
            .map(|_| (0..7).map(|_| lcg(&mut seed)).collect())
            .collect();
        let (sigma, v) = jacobi_svd(&cols);
        assert!(sigma[0] >= sigma[1] && sigma[1] >= sigma[2]);
        for k in 0..3 {
            let av: Vec<f64> = (0..7)
                .map(|i| (0..3).map(|j| cols[j][i] * v[k][j]).sum())
                .collect();
            let nrm = av.iter().map(|x| x * x).sum::<f64>().sqrt();
            assert!((nrm - sigma[k]).abs() < 1e-13);
        }
        let s = vec![vec![2., 1., 0.], vec![1., 2., 1.], vec![0., 1., 2.]];
        let (values, vectors) = symmetric_eigen(&s);
        let r2 = 2f64.sqrt();
        assert!((values[0] - (2. - r2)).abs() < 1e-14 && (values[2] - (2. + r2)).abs() < 1e-14);
        for (lam, vec) in values.iter().zip(&vectors) {
            for i in 0..3 {
                let av: f64 = (0..3).map(|j| s[j][i] * vec[j]).sum();
                assert!((av - lam * vec[i]).abs() < 1e-14);
            }
        }
    }
}
