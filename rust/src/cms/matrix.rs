//! Dense row-major matrices of the reduction (the `ChMatrixDynamic` blocks of `ChCmsAssembly`).
use crate::linear::CsrMatrix;

/// Finite matrix stored by rows.
#[derive(Clone, Debug, PartialEq)]
pub struct Mat {
    rows: usize,
    cols: usize,
    data: Vec<f64>,
}

impl Mat {
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![0.; rows * cols],
        }
    }

    pub fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        (0..n).for_each(|i| m.set(i, i, 1.));
        m
    }

    /// Matrix from its entries by rows. None for a wrong length or a non-finite entry.
    pub fn from_rows(rows: usize, cols: usize, data: &[f64]) -> Option<Self> {
        (data.len() == rows.checked_mul(cols)? && data.iter().all(|v| v.is_finite())).then(|| {
            Self {
                rows,
                cols,
                data: data.to_vec(),
            }
        })
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    /// Entries by rows.
    pub fn data(&self) -> &[f64] {
        &self.data
    }

    pub fn get(&self, i: usize, j: usize) -> f64 {
        self.data[i * self.cols + j]
    }

    pub fn set(&mut self, i: usize, j: usize, v: f64) {
        self.data[i * self.cols + j] = v;
    }

    pub fn add_at(&mut self, i: usize, j: usize, v: f64) {
        self.data[i * self.cols + j] += v;
    }

    pub fn is_finite(&self) -> bool {
        self.data.iter().all(|v| v.is_finite())
    }

    pub fn transpose(&self) -> Self {
        let mut t = Self::zeros(self.cols, self.rows);
        for i in 0..self.rows {
            for j in 0..self.cols {
                t.set(j, i, self.get(i, j));
            }
        }
        t
    }

    pub fn mul(&self, b: &Mat) -> Self {
        let mut c = Self::zeros(self.rows, b.cols);
        for i in 0..self.rows {
            for k in 0..self.cols {
                let a = self.get(i, k);
                if a == 0. {
                    continue;
                }
                let row = &b.data[k * b.cols..(k + 1) * b.cols];
                let out = &mut c.data[i * b.cols..(i + 1) * b.cols];
                out.iter_mut().zip(row).for_each(|(o, r)| *o += a * r);
            }
        }
        c
    }

    /// `selfᵀ b` without forming the transpose.
    pub fn tr_mul(&self, b: &Mat) -> Self {
        let mut c = Self::zeros(self.cols, b.cols);
        for k in 0..self.rows {
            let row = &b.data[k * b.cols..(k + 1) * b.cols];
            for i in 0..self.cols {
                let a = self.get(k, i);
                if a == 0. {
                    continue;
                }
                let out = &mut c.data[i * b.cols..(i + 1) * b.cols];
                out.iter_mut().zip(row).for_each(|(o, r)| *o += a * r);
            }
        }
        c
    }

    pub fn mul_vec(&self, x: &[f64]) -> Vec<f64> {
        self.data
            .chunks_exact(self.cols.max(1))
            .take(self.rows)
            .map(|row| row.iter().zip(x).map(|(a, b)| a * b).sum())
            .collect()
    }

    pub fn tr_mul_vec(&self, x: &[f64]) -> Vec<f64> {
        let mut y = vec![0.; self.cols];
        for (i, &xi) in x.iter().enumerate().take(self.rows) {
            for (j, yj) in y.iter_mut().enumerate() {
                *yj += self.get(i, j) * xi;
            }
        }
        y
    }

    pub fn add(&self, b: &Mat) -> Self {
        self.zip(b, |x, y| x + y)
    }

    pub fn sub(&self, b: &Mat) -> Self {
        self.zip(b, |x, y| x - y)
    }

    fn zip(&self, b: &Mat, f: impl Fn(f64, f64) -> f64) -> Self {
        Self {
            rows: self.rows,
            cols: self.cols,
            data: self
                .data
                .iter()
                .zip(&b.data)
                .map(|(x, y)| f(*x, *y))
                .collect(),
        }
    }

    pub fn scale(&self, s: f64) -> Self {
        Self {
            rows: self.rows,
            cols: self.cols,
            data: self.data.iter().map(|x| x * s).collect(),
        }
    }

    pub fn block(&self, r0: usize, c0: usize, rows: usize, cols: usize) -> Self {
        let mut b = Self::zeros(rows, cols);
        for i in 0..rows {
            for j in 0..cols {
                b.set(i, j, self.get(r0 + i, c0 + j));
            }
        }
        b
    }

    pub fn set_block(&mut self, r0: usize, c0: usize, b: &Mat) {
        for i in 0..b.rows {
            for j in 0..b.cols {
                self.set(r0 + i, c0 + j, b.get(i, j));
            }
        }
    }

    pub fn col(&self, j: usize) -> Vec<f64> {
        (0..self.rows).map(|i| self.get(i, j)).collect()
    }

    pub fn set_col(&mut self, j: usize, v: &[f64]) {
        for (i, x) in v.iter().enumerate() {
            self.set(i, j, *x);
        }
    }

    pub fn diagonal_mean(&self) -> f64 {
        let n = self.rows.min(self.cols);
        if n == 0 {
            return f64::NAN;
        }
        (0..n).map(|i| self.get(i, i)).sum::<f64>() / n as f64
    }

    /// Frobenius norm.
    pub fn norm(&self) -> f64 {
        self.data.iter().map(|v| v * v).sum::<f64>().sqrt()
    }

    /// Solve `self X = b` by Gaussian elimination with partial pivoting. None if singular.
    pub fn solve(&self, b: &Mat) -> Option<Mat> {
        let n = self.rows;
        if self.cols != n || b.rows != n {
            return None;
        }
        let mut a = self.clone();
        let mut x = b.clone();
        for k in 0..n {
            let p = (k..n).max_by(|&i, &j| a.get(i, k).abs().total_cmp(&a.get(j, k).abs()))?;
            if a.get(p, k) == 0. {
                return None;
            }
            for c in 0..n {
                a.data.swap(k * n + c, p * n + c);
            }
            for c in 0..x.cols {
                x.data.swap(k * x.cols + c, p * x.cols + c);
            }
            for i in k + 1..n {
                let f = a.get(i, k) / a.get(k, k);
                for c in k..n {
                    a.add_at(i, c, -f * a.get(k, c));
                }
                for c in 0..x.cols {
                    x.add_at(i, c, -f * x.get(k, c));
                }
            }
        }
        for k in (0..n).rev() {
            for c in 0..x.cols {
                let mut s = x.get(k, c);
                for j in k + 1..n {
                    s -= a.get(k, j) * x.get(j, c);
                }
                x.set(k, c, s / a.get(k, k));
            }
        }
        x.is_finite().then_some(x)
    }

    /// Sparse QR factors of this square matrix.
    pub fn factor_qr(&self) -> Option<crate::linear::SparseQr> {
        let entries = (0..self.rows).flat_map(|i| {
            (0..self.cols)
                .filter(move |&j| self.get(i, j) != 0.)
                .map(move |j| (i, j, self.get(i, j)))
        });
        crate::linear::SparseQr::from_triplets(self.rows, self.cols, entries).ok()
    }

    /// Sparse LU factors of this square matrix.
    pub fn factor(&self) -> Option<crate::linear::SparseLu> {
        let entries = (0..self.rows).flat_map(|i| {
            (0..self.cols)
                .filter(move |&j| self.get(i, j) != 0.)
                .map(move |j| (i, j, self.get(i, j)))
        });
        CsrMatrix::from_triplets(self.rows, entries)
            .ok()?
            .factor_lu()
            .ok()
    }
}
