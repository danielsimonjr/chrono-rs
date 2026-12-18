//! Sparse linear solves for symmetric positive definite systems.
//!
//! Uses the matrix-vector and diagonal preconditioning approach of Chrono's
//! `ChIterativeSolverLS`. Here the matrix is assembled in compressed sparse
//! row (CSR) form and the iteration is preconditioned conjugate gradient.
//! This specialization is unsuitable for indefinite saddle-point systems.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinearError {
    InvalidEntry,
    InvalidInput,
    NotSymmetric,
    NotPositiveDefinite,
    NumericalBreakdown,
    NoConvergence,
}

#[derive(Debug, Clone)]
pub struct CsrMatrix {
    offsets: Vec<usize>,
    columns: Vec<usize>,
    values: Vec<f64>,
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

impl CsrMatrix {
    /// Assemble a square matrix from zero-based (row, column, value) entries.
    /// Repeated entries are added, as in element-wise stiffness assembly.
    /// Supply both triangles of a symmetric matrix.
    pub fn from_triplets(
        size: usize,
        entries: impl IntoIterator<Item = (usize, usize, f64)>,
    ) -> Result<Self, LinearError> {
        let mut entries: Vec<_> = entries.into_iter().collect();
        entries.sort_by_key(|&(row, col, _)| (row, col));
        let mut offsets = vec![0; size.checked_add(1).ok_or(LinearError::InvalidInput)?];
        let mut columns = Vec::new();
        let mut values = Vec::new();
        for group in entries.chunk_by(|a, b| (a.0, a.1) == (b.0, b.1)) {
            let (row, col, _) = group[0];
            let value: f64 = group.iter().map(|entry| entry.2).sum();
            if row >= size || col >= size || !value.is_finite() {
                return Err(LinearError::InvalidEntry);
            }
            if value != 0.0 {
                offsets[row + 1] += 1;
                columns.push(col);
                values.push(value);
            }
        }
        for i in 0..size {
            offsets[i + 1] += offsets[i];
        }
        Ok(Self {
            offsets,
            columns,
            values,
        })
    }

    fn entry(&self, row: usize, col: usize) -> f64 {
        let start = self.offsets[row];
        self.columns[start..self.offsets[row + 1]]
            .binary_search(&col)
            .map_or(0.0, |i| self.values[start + i])
    }

    fn multiply(&self, x: &[f64], out: &mut [f64]) {
        for (i, result) in out.iter_mut().enumerate() {
            *result = (self.offsets[i]..self.offsets[i + 1])
                .map(|k| self.values[k] * x[self.columns[k]])
                .sum();
        }
    }

    /// Solve Ax = rhs from zero with a Jacobi preconditioner. The stopping
    /// test is ||rhs - Ax||₂ ≤ tolerance × ||rhs||₂. The caller must ensure
    /// positive definiteness. Only breakdowns along visited directions are detected.
    pub fn solve(
        &self,
        rhs: &[f64],
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<Vec<f64>, LinearError> {
        let n = self.offsets.len() - 1;
        if rhs.len() != n
            || rhs.iter().any(|v| !v.is_finite())
            || !tolerance.is_finite()
            || tolerance <= 0.0
            || max_iterations == 0
        {
            return Err(LinearError::InvalidInput);
        }
        let mut diagonal = Vec::with_capacity(n);
        for i in 0..n {
            let d = self.entry(i, i);
            if d <= 0.0 {
                return Err(LinearError::NotPositiveDefinite);
            }
            diagonal.push(d);
            for k in self.offsets[i]..self.offsets[i + 1] {
                let a = self.values[k];
                let b = self.entry(self.columns[k], i);
                if (a - b).abs() > 1e-12 * a.abs().max(b.abs()) {
                    return Err(LinearError::NotSymmetric);
                }
            }
        }

        // Scale the load to keep squared residuals representable.
        let scale = rhs.iter().map(|v| v.abs()).fold(0.0, f64::max);
        let mut x = vec![0.0; n];
        if scale == 0.0 {
            return Ok(x);
        }
        let mut r: Vec<_> = rhs.iter().map(|v| v / scale).collect();
        let target = tolerance * dot(&r, &r).sqrt();
        let mut p = vec![0.0; n];
        let mut ap = vec![0.0; n];
        let mut previous = None;
        for _ in 0..max_iterations {
            let rho: f64 = r.iter().zip(&diagonal).map(|(v, d)| v * (v / d)).sum();
            if rho <= 0.0 || !rho.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            let beta = previous.map_or(0.0, |old: f64| rho / old);
            for i in 0..n {
                p[i] = r[i] / diagonal[i] + beta * p[i];
            }
            self.multiply(&p, &mut ap);
            let curvature = dot(&p, &ap);
            if !curvature.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            if curvature <= 0.0 {
                return Err(LinearError::NotPositiveDefinite);
            }
            let alpha = rho / curvature;
            for i in 0..n {
                x[i] += alpha * p[i];
                r[i] -= alpha * ap[i];
            }
            previous = Some(rho);

            if dot(&r, &r).sqrt() <= target {
                // Recursive residuals can drift. Verify against A and restart
                // from the corrected residual if the tolerance was missed.
                self.multiply(&x, &mut ap);
                for i in 0..n {
                    r[i] = rhs[i] / scale - ap[i];
                }
                if dot(&r, &r).sqrt() <= target {
                    for v in &mut x {
                        *v *= scale;
                        if !v.is_finite() {
                            return Err(LinearError::NumericalBreakdown);
                        }
                    }
                    return Ok(x);
                }
                previous = None;
            }
        }
        Err(LinearError::NoConvergence)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_axial_elements_in_series() {
        // Ground -- k=2 -- node 0 -- k=3 -- node 1, pulled with force 6.
        let matrix = CsrMatrix::from_triplets(
            2,
            [
                (1, 1, 3.0),
                (0, 1, -3.0),
                (0, 0, 2.0),
                (1, 0, -3.0),
                (0, 0, 3.0),
            ],
        )
        .unwrap();
        let rhs = [0.0, 6.0];
        assert_eq!(
            matrix.solve(&rhs, 1e-10, 1),
            Err(LinearError::NoConvergence)
        );
        let x = matrix.solve(&rhs, 1e-10, 2).unwrap();
        assert!((x[0] - 3.0).abs() < 1e-12 && (x[1] - 5.0).abs() < 1e-12);
        assert_eq!(matrix.solve(&[0.0; 2], 1e-10, 2).unwrap(), [0.0; 2]);
    }

    #[test]
    fn jacobi_solves_diagonal_system_in_one_step() {
        let matrix = CsrMatrix::from_triplets(2, [(0, 0, 1e-8), (1, 1, 1e8)]).unwrap();
        let x = matrix.solve(&[1.0, 1.0], 1e-10, 1).unwrap();
        assert_eq!(x, [1e8, 1e-8]);
    }

    #[test]
    fn rejects_invalid_entries_asymmetry_and_negative_curvature() {
        assert_eq!(
            CsrMatrix::from_triplets(1, [(0, 1, 1.0)]).unwrap_err(),
            LinearError::InvalidEntry
        );
        let mut entries = vec![(0, 0, 1.0), (1, 1, 1.0), (1, 0, 2.0)];
        let solve = |entries| {
            CsrMatrix::from_triplets(2, entries)
                .unwrap()
                .solve(&[1.0, -1.0], 1e-9, 10)
        };
        assert_eq!(solve(entries.clone()), Err(LinearError::NotSymmetric));
        entries.push((0, 1, 2.0));
        assert_eq!(solve(entries), Err(LinearError::NotPositiveDefinite));
    }
}
