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
    let norm = crate::math::hypot(aa, ab);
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
        let len = crate::math::hypot(x1.abs(), x2.abs());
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
        .map(|c| c.iter().fold(0., |s: f64, x| crate::math::hypot(s, *x)))
        .collect();
    order.sort_by(|&i, &j| sigma[j].total_cmp(&sigma[i]));
    (
        order.iter().map(|&i| sigma[i]).collect(),
        order.iter().map(|&i| v[i].clone()).collect(),
    )
}

/// Eigenvalues in ascending order and orthonormal eigenvectors (columns) of a
/// symmetric matrix given by its columns, by the cyclic Jacobi sweeps of [crate::modal].
pub fn symmetric_eigen(a: &[Vec<f64>]) -> Result<(Vec<f64>, Vec<Vec<f64>>), ModalError> {
    let n = a.len();
    let mut flat = vec![0.; n * n];
    for i in 0..n {
        for j in 0..n {
            flat[i * n + j] = 0.5 * (a[i][j] + a[j][i]);
        }
    }
    let (rows, order) =
        crate::modal::ascending_eigen(&mut flat, n).map_err(|_| ModalError::NoConvergence)?;
    Ok((
        order.iter().map(|&i| flat[i * n + i]).collect(),
        order
            .iter()
            .map(|&i| rows[i * n..(i + 1) * n].to_vec())
            .collect(),
    ))
}

// Real row-major dense kernels: the product, the inverse, the Padé matrix exponential and the
// leading eigenpairs of a large symmetric matrix by tridiagonal QL with inverse iteration
// (O(n³) once, against the O(n³) per sweep of [symmetric_eigen]), with the symmetric SVD built
// on them. The state-space radiation fits of `tdpf::state_space` use them on Hankel matrices
// of up to about 870 rows.

/// The product of the row-major `n × k` matrix `a` and the `k × m` matrix `b`.
pub fn mat_mul(a: &[f64], b: &[f64], n: usize, k: usize, m: usize) -> Vec<f64> {
    let mut out = vec![0.; n * m];
    for i in 0..n {
        for l in 0..k {
            let x = a[i * k + l];
            if x != 0. {
                for j in 0..m {
                    out[i * m + j] += x * b[l * m + j];
                }
            }
        }
    }
    out
}

/// Inverse of a square matrix by Gauss-Jordan elimination with partial pivoting.
pub fn inverse(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut m = a.to_vec();
    let mut inv: Vec<f64> = (0..n * n).map(|k| f64::from(k / n == k % n)).collect();
    for col in 0..n {
        let p = (col..n).max_by(|&x, &y| m[x * n + col].abs().total_cmp(&m[y * n + col].abs()))?;
        if m[p * n + col] == 0. {
            return None;
        }
        for j in 0..n {
            m.swap(col * n + j, p * n + j);
            inv.swap(col * n + j, p * n + j);
        }
        let d = m[col * n + col];
        for j in 0..n {
            m[col * n + j] /= d;
            inv[col * n + j] /= d;
        }
        for r in (0..n).filter(|&r| r != col) {
            let f = m[r * n + col];
            if f != 0. {
                for j in 0..n {
                    m[r * n + j] -= f * m[col * n + j];
                    inv[r * n + j] -= f * inv[col * n + j];
                }
            }
        }
    }
    inv.iter().all(|v| v.is_finite()).then_some(inv)
}

/// `exp(A)` by scaling and squaring with the Padé approximants of Eigen's
/// `MatrixExponential` (degrees 3 to 13 by the 1-norm).
pub fn expm(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let norm = (0..n)
        .map(|j| (0..n).map(|i| a[i * n + j].abs()).sum::<f64>())
        .fold(0., f64::max);
    let ident: Vec<f64> = (0..n * n).map(|k| f64::from(k / n == k % n)).collect();
    let pade = |a: &[f64], coeffs: &[f64]| -> (Vec<f64>, Vec<f64>) {
        // U = A Σ c_odd A^(2k), V = Σ c_even A^(2k).
        let a2 = mat_mul(a, a, n, n, n);
        let mut power = ident.clone();
        let (mut u, mut v) = (vec![0.; n * n], vec![0.; n * n]);
        for (k, pair) in coeffs.chunks(2).enumerate() {
            if k > 0 {
                power = mat_mul(&power, &a2, n, n, n);
            }
            for idx in 0..n * n {
                v[idx] += pair[0] * power[idx];
                if let Some(c) = pair.get(1) {
                    u[idx] += c * power[idx];
                }
            }
        }
        (mat_mul(a, &u, n, n, n), v)
    };
    const B3: [f64; 4] = [120., 60., 12., 1.];
    const B5: [f64; 6] = [30240., 15120., 3360., 420., 30., 1.];
    const B7: [f64; 8] = [
        17297280., 8648640., 1995840., 277200., 25200., 1512., 56., 1.,
    ];
    const B9: [f64; 10] = [
        17643225600.,
        8821612800.,
        2075673600.,
        302702400.,
        30270240.,
        2162160.,
        110880.,
        3960.,
        90.,
        1.,
    ];
    const B13: [f64; 14] = [
        64764752532480000.,
        32382376266240000.,
        7771770303897600.,
        1187353796428800.,
        129060195264000.,
        10559470521600.,
        670442572800.,
        33522128640.,
        1323241920.,
        40840800.,
        960960.,
        16380.,
        182.,
        1.,
    ];
    let (coeffs, squarings): (&[f64], i32) = if norm < 1.495585217958292e-2 {
        (&B3, 0)
    } else if norm < 2.53939833006323e-1 {
        (&B5, 0)
    } else if norm < 9.504178996162932e-1 {
        (&B7, 0)
    } else if norm < 2.097847961257068 {
        (&B9, 0)
    } else {
        let s = (norm / 5.371920351148152).log2().ceil().max(0.);
        if s.is_nan() || s > 1024. {
            return None;
        }
        (&B13, s as i32)
    };
    let scaled: Vec<f64> = a.iter().map(|v| v * 0.5f64.powi(squarings)).collect();
    let (u, v) = pade(&scaled, coeffs);
    let numer: Vec<f64> = u.iter().zip(&v).map(|(u, v)| u + v).collect();
    let denom: Vec<f64> = u.iter().zip(&v).map(|(u, v)| v - u).collect();
    let mut r = mat_mul(&inverse(&denom, n)?, &numer, n, n, n);
    for _ in 0..squarings {
        r = mat_mul(&r, &r, n, n, n);
    }
    r.iter().all(|x| x.is_finite()).then_some(r)
}

/// Householder reduction of a symmetric matrix to tridiagonal form (EISPACK `tred2`): the
/// diagonal, the subdiagonal (`e[0] = 0`) and the accumulated orthogonal transformation.
fn tridiagonalize(mut v: Vec<f64>, n: usize) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut d: Vec<f64> = (0..n).map(|j| v[(n - 1) * n + j]).collect();
    let mut e = vec![0.; n];
    for i in (1..n).rev() {
        let scale: f64 = d[..i].iter().map(|x| x.abs()).sum();
        let mut h = 0.;
        if scale == 0. {
            e[i] = d[i - 1];
            for j in 0..i {
                d[j] = v[(i - 1) * n + j];
                v[i * n + j] = 0.;
                v[j * n + i] = 0.;
            }
        } else {
            for x in &mut d[..i] {
                *x /= scale;
                h += *x * *x;
            }
            let f = d[i - 1];
            let g = if f > 0. { -h.sqrt() } else { h.sqrt() };
            e[i] = scale * g;
            h -= f * g;
            d[i - 1] = f - g;
            e[..i].fill(0.);
            for j in 0..i {
                let f = d[j];
                v[j * n + i] = f;
                let mut g = e[j] + v[j * n + j] * f;
                for k in j + 1..i {
                    g += v[k * n + j] * d[k];
                    e[k] += v[k * n + j] * f;
                }
                e[j] = g;
            }
            let mut f = 0.;
            for j in 0..i {
                e[j] /= h;
                f += e[j] * d[j];
            }
            let hh = f / (h + h);
            for j in 0..i {
                e[j] -= hh * d[j];
            }
            for j in 0..i {
                let (f, g) = (d[j], e[j]);
                for k in j..i {
                    v[k * n + j] -= f * e[k] + g * d[k];
                }
                d[j] = v[(i - 1) * n + j];
                v[i * n + j] = 0.;
            }
        }
        d[i] = h;
    }
    for i in 0..n.saturating_sub(1) {
        v[(n - 1) * n + i] = v[i * n + i];
        v[i * n + i] = 1.;
        let h = d[i + 1];
        if h != 0. {
            for k in 0..=i {
                d[k] = v[k * n + i + 1] / h;
            }
            for j in 0..=i {
                let g: f64 = (0..=i).map(|k| v[k * n + i + 1] * v[k * n + j]).sum();
                for k in 0..=i {
                    v[k * n + j] -= g * d[k];
                }
            }
        }
        for k in 0..=i {
            v[k * n + i + 1] = 0.;
        }
    }
    for j in 0..n {
        d[j] = v[(n - 1) * n + j];
        v[(n - 1) * n + j] = 0.;
    }
    if n > 0 {
        v[(n - 1) * n + n - 1] = 1.;
        e[0] = 0.;
    }
    (d, e, v)
}

/// Eigenvalues of the symmetric tridiagonal matrix with diagonal `d` and subdiagonal
/// `e[1..]`, by the implicit QL iteration of EISPACK `tql2` without the vectors.
fn tridiagonal_eigenvalues(mut d: Vec<f64>, e: &[f64]) -> Option<Vec<f64>> {
    let n = d.len();
    let mut e: Vec<f64> = (0..n)
        .map(|i| if i + 1 < n { e[i + 1] } else { 0. })
        .collect();
    let (mut f, mut tst1) = (0f64, 0f64);
    for l in 0..n {
        tst1 = tst1.max(d[l].abs() + e[l].abs());
        let mut m = l;
        while m < n && e[m].abs() > f64::EPSILON * tst1 {
            m += 1;
        }
        if m == n {
            return None;
        }
        if m > l {
            let mut iterations = 0;
            loop {
                iterations += 1;
                if iterations > 100 {
                    return None;
                }
                let g = d[l];
                let p = (d[l + 1] - g) / (2. * e[l]);
                let r = (p * p + 1.).sqrt();
                let r = if p < 0. { -r } else { r };
                d[l] = e[l] / (p + r);
                d[l + 1] = e[l] * (p + r);
                let dl1 = d[l + 1];
                let h = g - d[l];
                for x in &mut d[l + 2..] {
                    *x -= h;
                }
                f += h;
                let mut p = d[m];
                let (mut c, mut c2, mut c3) = (1f64, 1f64, 1f64);
                let el1 = e[l + 1];
                let (mut s, mut s2) = (0f64, 0f64);
                for i in (l..m).rev() {
                    c3 = c2;
                    c2 = c;
                    s2 = s;
                    let g = c * e[i];
                    let h = c * p;
                    let r = (p * p + e[i] * e[i]).sqrt();
                    e[i + 1] = s * r;
                    s = e[i] / r;
                    c = p / r;
                    p = c * d[i] - s * g;
                    d[i + 1] = h + s * (c * g + s * d[i]);
                }
                let p = -s * s2 * c3 * el1 * e[l] / dl1;
                e[l] = s * p;
                d[l] = c * p;
                if e[l].abs() <= f64::EPSILON * tst1 {
                    break;
                }
            }
        }
        d[l] += f;
        e[l] = 0.;
    }
    d.iter().all(|x| x.is_finite()).then_some(d)
}

/// Eigenvector of the tridiagonal matrix (`d`, `e[1..]`) for `lambda` by inverse iteration
/// with the LU factors of LAPACK `dgttrf`, orthogonalized against `previous` eigenvectors.
fn tridiagonal_vector(d: &[f64], e: &[f64], lambda: f64, previous: &[Vec<f64>]) -> Vec<f64> {
    let n = d.len();
    let norm = (0..n).fold(f64::MIN_POSITIVE, |m: f64, i| {
        m.max(d[i].abs() + e[i].abs() + if i + 1 < n { e[i + 1].abs() } else { 0. })
    });
    let tiny = f64::EPSILON * norm;
    let mut dd: Vec<f64> = d.iter().map(|v| v - lambda).collect();
    let mut dl: Vec<f64> = (0..n.saturating_sub(1)).map(|i| e[i + 1]).collect();
    let mut du = dl.clone();
    let mut du2 = vec![0.; n.saturating_sub(2)];
    let mut swapped = vec![false; n.saturating_sub(1)];
    for i in 0..n.saturating_sub(1) {
        if dd[i].abs() >= dl[i].abs() {
            if dd[i] == 0. {
                dd[i] = tiny;
            }
            let f = dl[i] / dd[i];
            dl[i] = f;
            dd[i + 1] -= f * du[i];
        } else {
            let f = dd[i] / dl[i];
            dd[i] = dl[i];
            dl[i] = f;
            let temp = du[i];
            du[i] = dd[i + 1];
            dd[i + 1] = temp - f * dd[i + 1];
            if i + 2 < n {
                du2[i] = du[i + 1];
                du[i + 1] *= -f;
            }
            swapped[i] = true;
        }
    }
    if n > 0 && dd[n - 1] == 0. {
        dd[n - 1] = tiny;
    }
    let mut x: Vec<f64> = (0..n)
        .map(|i| 1. + ((i * 7919) % 101) as f64 * 1e-3)
        .collect();
    for _ in 0..3 {
        for i in 0..n.saturating_sub(1) {
            if swapped[i] {
                let temp = x[i];
                x[i] = x[i + 1];
                x[i + 1] = temp - dl[i] * x[i];
            } else {
                x[i + 1] -= dl[i] * x[i];
            }
        }
        for i in (0..n).rev() {
            let mut v = x[i];
            if i + 1 < n {
                v -= du[i] * x[i + 1];
            }
            if i + 2 < n {
                v -= du2[i] * x[i + 2];
            }
            x[i] = v / dd[i];
        }
        for p in previous {
            let dot: f64 = p.iter().zip(&x).map(|(a, b)| a * b).sum();
            for (xi, pi) in x.iter_mut().zip(p) {
                *xi -= dot * pi;
            }
        }
        let len = x.iter().map(|v| v * v).sum::<f64>().sqrt();
        if !(len > 0. && len.is_finite()) {
            return vec![0.; n];
        }
        x.iter_mut().for_each(|v| *v /= len);
    }
    x
}

/// Singular values with their left and right vectors.
pub type Triplets = (Vec<f64>, Vec<Vec<f64>>, Vec<Vec<f64>>);

/// The `count` leading singular values and vectors of the symmetric matrix `h` (`n × n`):
/// eigenpairs by decreasing absolute eigenvalue, `u = q`, `v = sign(λ) q`.
pub fn symmetric_svd(h: Vec<f64>, n: usize, count: usize) -> Option<Triplets> {
    let (d, e, q) = tridiagonalize(h, n);
    let values = tridiagonal_eigenvalues(d.clone(), &e)?;
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&a, &b| values[b].abs().total_cmp(&values[a].abs()));
    let mut sigma = Vec::new();
    let (mut us, mut vs) = (Vec::new(), Vec::new());
    let mut tri: Vec<(f64, Vec<f64>)> = Vec::new();
    let scale = values.iter().fold(0., |m: f64, v| m.max(v.abs()));
    for &k in order.iter().take(count) {
        let lambda = values[k];
        let close: Vec<Vec<f64>> = tri
            .iter()
            .filter(|(l, _)| (l - lambda).abs() <= 1e-8 * scale)
            .map(|(_, y)| y.clone())
            .collect();
        let y = tridiagonal_vector(&d, &e, lambda, &close);
        let u: Vec<f64> = (0..n)
            .map(|i| (0..n).map(|j| q[i * n + j] * y[j]).sum())
            .collect();
        let sign = if lambda < 0. { -1. } else { 1. };
        vs.push(u.iter().map(|x| sign * x).collect());
        us.push(u);
        sigma.push(lambda.abs());
        tri.push((lambda, y));
    }
    Some((sigma, us, vs))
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
        let (values, vectors) = symmetric_eigen(&s).unwrap();
        let r2 = 2f64.sqrt();
        assert!((values[0] - (2. - r2)).abs() < 1e-14 && (values[2] - (2. + r2)).abs() < 1e-14);
        for (lam, vec) in values.iter().zip(&vectors) {
            for i in 0..3 {
                let av: f64 = (0..3).map(|j| s[j][i] * vec[j]).sum();
                assert!((av - lam * vec[i]).abs() < 1e-14);
            }
        }
    }

    #[test]
    fn real_kernels_invert_exponentiate_and_decompose() {
        // exp of a rotation generator is the rotation; the inverse undoes the product.
        let theta = 0.7;
        let e = expm(&[0., -theta, theta, 0.], 2).unwrap();
        let (c, s) = (theta.cos(), theta.sin());
        for (a, b) in e.iter().zip([c, -s, s, c]) {
            assert!((a - b).abs() < 1e-15, "{a} vs {b}");
        }
        // A large norm takes the squaring branch; exp(diag(5, -3)) is diagonal.
        let big = expm(&[5., 0., 0., -3.], 2).unwrap();
        assert!(
            (big[0] / 5f64.exp() - 1.).abs() < 1e-14 && (big[3] / (-3f64).exp() - 1.).abs() < 1e-14
        );
        assert!(big[1] == 0. && big[2] == 0.);
        let a = [4., 1., 2., 0., 3., 1., 1., 0., 2.];
        let inv = inverse(&a, 3).unwrap();
        let id = mat_mul(&a, &inv, 3, 3, 3);
        for (k, v) in id.iter().enumerate() {
            assert!((v - f64::from(k / 3 == k % 3)).abs() < 1e-15);
        }
        assert!(inverse(&[1., 2., 2., 4.], 2).is_none());
        assert!(expm(&[f64::NAN], 1).is_none());
        // The leading singular triplets of a symmetric indefinite matrix: |λ| descending,
        // u = q and v = sign(λ) q.
        let h = vec![2., 1., 0., 1., -3., 0., 0., 0., 0.5];
        let (sigma, u, v) = symmetric_svd(h.clone(), 3, 2).unwrap();
        assert_eq!(sigma.len(), 2);
        assert!(sigma[0] >= sigma[1]);
        for k in 0..2 {
            let hu = mat_mul(&h, &u[k], 3, 3, 1);
            for i in 0..3 {
                assert!((hu[i] - sigma[k] * v[k][i]).abs() < 1e-13);
            }
        }
        // The 2 × 2 block has λ = -0.5 ± √7.25; the larger magnitude is negative.
        assert!((sigma[0] - (0.5 + 7.25f64.sqrt())).abs() < 1e-13);
        assert!((sigma[1] - (7.25f64.sqrt() - 0.5)).abs() < 1e-13);
        assert!(u[0].iter().zip(&v[0]).all(|(a, b)| (a + b).abs() < 1e-15));
    }
}
