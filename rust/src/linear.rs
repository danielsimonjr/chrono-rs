//! Sparse linear solves for symmetric and nonsymmetric systems.
//!
//! Uses the matrix-vector and diagonal preconditioning approach of Chrono's
//! `ChIterativeSolverLS` with compressed sparse row (CSR) storage. Use
//! [CsrMatrix::solve] for positive definite matrices and
//! [CsrMatrix::solve_minres] for symmetric indefinite systems such as constrained dynamics.
//! [CsrMatrix::solve_krylov] also accepts nonsymmetric matrices.
use crate::dense::dot;

mod complex;
mod iterative_ls;
mod krylov;
mod lu;
pub(crate) use lu::JOINED_PORTABLE_ENTRIES;
mod ordered;
mod qr;
pub use complex::ComplexLu;
pub use iterative_ls::{
    inverse_diagonal, IterativeLsMethod, IterativeLsOptions, IterativeLsReport, Operator,
    ITERATIVE_LS_MAX_BASIS, ITERATIVE_LS_MAX_ITERATIONS, ITERATIVE_LS_RESIDUAL_FLOOR,
};
pub use krylov::{KrylovMethod, KrylovOptions, KrylovSolution};
pub use lu::{
    minimum_degree_order, DirectSolution, DirectSolver, FactorReport, SparseLu, DEFERRED_DOMINANCE,
    ORDERED_PIVOT_THRESHOLD,
};
pub use ordered::{
    rank_revealing_qr, solve_ordered_qr, OrderedSolution, RankRevealingQr, ORDERED_QR_LIMIT,
    RANK_QR_COLUMNS,
};
pub use qr::{LeastSquares, SparseQr};

fn norm(values: &[f64]) -> f64 {
    values.iter().fold(0., |r, &v| crate::math::hypot(r, v))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinearError {
    InvalidEntry,
    InvalidInput,
    NotSymmetric,
    NotPositiveDefinite,
    NumericalBreakdown,
    NoConvergence,
    /// Sparse factorization would exceed its stored entry budget.
    StorageLimit,
    /// The columns are numerically dependent at working precision.
    RankDeficient,
}

#[derive(Debug, Clone)]
pub struct CsrMatrix {
    offsets: Vec<usize>,
    columns: Vec<usize>,
    values: Vec<f64>,
}

impl CsrMatrix {
    /// Consume preassembled, sorted rows without a second global triplet array.
    pub(crate) fn from_sorted_rows(
        rows: Vec<std::collections::BTreeMap<usize, f64>>,
    ) -> Result<Self, LinearError> {
        let size = rows.len();
        let mut offsets = Vec::with_capacity(size + 1);
        let mut columns = Vec::new();
        let mut values = Vec::new();
        offsets.push(0);
        for row in rows {
            for (column, value) in row {
                if column >= size || !value.is_finite() {
                    return Err(LinearError::InvalidEntry);
                }
                if value != 0. {
                    columns.push(column);
                    values.push(value);
                }
            }
            offsets.push(values.len());
        }
        Ok(Self {
            offsets,
            columns,
            values,
        })
    }

    /// The square matrix of `size` rows with each of `blocks` on its diagonal, from the row `first` on, and the triplets
    /// `border` outside the blocks. The blocks are in order and do not overlap, and the border columns of a block row are
    /// after all blocks. One allocation of the final length holds the result; zeros are left out. More than `limit` stored
    /// entries are refused before that allocation.
    pub(crate) fn bordered(
        size: usize,
        blocks: &[(usize, &Self)],
        border: Vec<(usize, usize, f64)>,
        limit: usize,
    ) -> Result<Self, LinearError> {
        let border = Self::from_triplets(size, border)?;
        let total = blocks
            .iter()
            .flat_map(|(_, m)| &m.values)
            .filter(|&&v| v != 0.)
            .count()
            .saturating_add(border.values.len());
        if total > limit {
            return Err(LinearError::StorageLimit);
        }
        let mut result = Self {
            offsets: Vec::with_capacity(size + 1),
            columns: Vec::with_capacity(total),
            values: Vec::with_capacity(total),
        };
        result.offsets.push(0);
        let mut blocks = blocks.iter().peekable();
        for row in 0..size {
            while blocks
                .next_if(|(first, m)| first + m.offsets.len() <= row + 1)
                .is_some()
            {}
            if let Some((first, m)) = blocks.peek().filter(|(first, _)| *first <= row) {
                for k in m.offsets[row - first]..m.offsets[row - first + 1] {
                    let (column, value) = (first + m.columns[k], m.values[k]);
                    if column >= size || !value.is_finite() {
                        return Err(LinearError::InvalidEntry);
                    }
                    if value != 0. {
                        result.columns.push(column);
                        result.values.push(value);
                    }
                }
            }
            for k in border.offsets[row]..border.offsets[row + 1] {
                if result.columns.len() > result.offsets[row]
                    && result.columns.last() >= Some(&border.columns[k])
                {
                    return Err(LinearError::InvalidInput);
                }
                result.columns.push(border.columns[k]);
                result.values.push(border.values[k]);
            }
            result.offsets.push(result.values.len());
        }
        Ok(result)
    }

    /// The diagonal entry of each of the first `n` rows, zero where none is stored.
    pub(crate) fn diagonal(&self, n: usize) -> Vec<f64> {
        (0..n).map(|i| self.entry(i, i)).collect()
    }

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

    /// Number of stored entries, explicit zeros of [Self::from_sorted_parts] included.
    pub fn stored_values(&self) -> usize {
        self.values.len()
    }

    fn entry(&self, row: usize, col: usize) -> f64 {
        let start = self.offsets[row];
        self.columns[start..self.offsets[row + 1]]
            .binary_search(&col)
            .map_or(0.0, |i| self.values[start + i])
    }

    /// `A x`; `x` and `out` have one value per row.
    pub(crate) fn multiply(&self, x: &[f64], out: &mut [f64]) {
        for (i, result) in out.iter_mut().enumerate() {
            *result = (self.offsets[i]..self.offsets[i + 1])
                .map(|k| self.values[k] * x[self.columns[k]])
                .sum();
        }
    }

    fn validate_input(
        &self,
        rhs: &[f64],
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<(), LinearError> {
        let n = self.offsets.len() - 1;
        if rhs.len() != n
            || rhs.iter().any(|v| !v.is_finite())
            || !tolerance.is_finite()
            || tolerance <= 0.0
            || max_iterations == 0
        {
            return Err(LinearError::InvalidInput);
        }
        Ok(())
    }

    fn validate(
        &self,
        rhs: &[f64],
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<(), LinearError> {
        self.validate_input(rhs, tolerance, max_iterations)?;
        for i in 0..rhs.len() {
            for k in self.offsets[i]..self.offsets[i + 1] {
                let a = self.values[k];
                let b = self.entry(self.columns[k], i);
                if (a - b).abs() > 1e-12 * a.abs().max(b.abs()) {
                    return Err(LinearError::NotSymmetric);
                }
            }
        }

        Ok(())
    }

    /// Minimum residual iteration for symmetric, possibly indefinite systems,
    /// following ChSolverMINRES in src/chrono/solver/ChIterativeSolverLS.cpp.
    /// Starts from zero and requires ||rhs - Ax||₂ ≤ tolerance × ||rhs||₂.
    /// The preconditioner uses absolute diagonal entries to remain positive
    /// definite even for negative pivots. Near-zero entries use unit scaling.
    pub fn solve_minres(
        &self,
        rhs: &[f64],
        tolerance: f64,
        max_iterations: usize,
    ) -> Result<Vec<f64>, LinearError> {
        self.validate(rhs, tolerance, max_iterations)?;
        let n = rhs.len();
        let mut x = vec![0.0; n];
        let scale = rhs.iter().map(|v| v.abs()).fold(0.0, f64::max);
        if scale == 0.0 {
            return Ok(x);
        }

        // Lanczos is applied to S A S, preserving symmetry. Store x in
        // original coordinates (apart from the common load scaling).
        let s: Vec<_> = (0..n)
            .map(|i| {
                let d = self.entry(i, i).abs();
                if d > 1e-9 {
                    1.0 / d.sqrt()
                } else {
                    1.0
                }
            })
            .collect();
        let b: Vec<_> = rhs.iter().map(|v| v / scale).collect();
        let target = tolerance * dot(&b, &b).sqrt();
        let mut v: Vec<_> = b.iter().zip(&s).map(|(b, s)| b * s).collect();
        let mut phi = dot(&v, &v).sqrt();
        for value in &mut v {
            *value /= phi;
        }

        let mut prev_v = vec![0.0; n];
        let mut av = vec![0.0; n];
        let mut work = vec![0.0; n];
        let mut w1 = vec![0.0; n];
        let mut w2 = vec![0.0; n];
        let mut beta = 0.0;
        let (mut cosine, mut sine) = (-1.0, 0.0);
        let (mut d, mut epsilon) = (0.0, 0.0);

        for _ in 0..max_iterations {
            for i in 0..n {
                work[i] = s[i] * v[i];
            }
            self.multiply(&work, &mut av);
            for i in 0..n {
                av[i] = s[i] * av[i] - beta * prev_v[i];
            }
            let alpha = dot(&v, &av);
            for i in 0..n {
                av[i] -= alpha * v[i];
            }
            beta = av
                .iter()
                .fold(0.0_f64, |norm, &a| crate::math::hypot(norm, a));

            // Apply the previous Givens rotation to the new tridiagonal
            // column and eliminate the subdiagonal with a fresh rotation.
            let delta = cosine * d + sine * alpha;
            let pivot = sine * d - cosine * alpha;
            let gamma = crate::math::hypot(pivot, beta);
            if gamma == 0.0 || !gamma.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            for i in 0..n {
                let direction = (v[i] - delta * w1[i] - epsilon * w2[i]) / gamma;
                w2[i] = w1[i];
                w1[i] = direction;
            }
            epsilon = sine * beta;
            d = -cosine * beta;
            cosine = pivot / gamma;
            sine = beta / gamma;
            let step = cosine * phi;
            phi *= sine;
            for i in 0..n {
                x[i] += s[i] * step * w1[i];
            }

            // Check the true residual because the projected residual phi
            // measures the scaled system, and may drift in finite precision.
            self.multiply(&x, &mut work);
            for i in 0..n {
                work[i] -= b[i];
            }
            if dot(&work, &work).sqrt() <= target {
                for value in &mut x {
                    *value *= scale;
                    if !value.is_finite() {
                        return Err(LinearError::NumericalBreakdown);
                    }
                }
                return Ok(x);
            }
            if beta == 0.0 {
                return Err(LinearError::NoConvergence);
            }
            std::mem::swap(&mut prev_v, &mut v);
            for i in 0..n {
                v[i] = av[i] / beta;
            }
        }
        Err(LinearError::NoConvergence)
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
        self.validate(rhs, tolerance, max_iterations)?;
        let n = rhs.len();
        let mut diagonal = Vec::with_capacity(n);
        for i in 0..n {
            let d = self.entry(i, i);
            if d <= 0.0 {
                return Err(LinearError::NotPositiveDefinite);
            }
            diagonal.push(d);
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

    #[test]
    fn minres_solves_mass_constraint_saddle_point() {
        // Two masses 2 and 3 constrained to equal velocity with an
        // unknown reaction. Momentum 5 gives a common velocity of 1.
        let matrix = CsrMatrix::from_triplets(
            3,
            [
                (0, 0, 2.0),
                (1, 1, 3.0),
                (0, 2, 1.0),
                (2, 0, 1.0),
                (1, 2, -1.0),
                (2, 1, -1.0),
            ],
        )
        .unwrap();
        let rhs = [5.0, 0.0, 0.0];
        assert_eq!(
            matrix.solve_minres(&rhs, 1e-12, 1),
            Err(LinearError::NoConvergence)
        );
        let x = matrix.solve_minres(&rhs, 1e-12, 3).unwrap();
        for (actual, expected) in x.iter().zip([1.0, 1.0, 3.0]) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn minres_accepts_zero_pivots_and_negative_diagonals() {
        let swap = CsrMatrix::from_triplets(2, [(0, 1, 1.0), (1, 0, 1.0)]).unwrap();
        assert_eq!(
            swap.solve_minres(&[1.0, 0.0], 1e-12, 2).unwrap(),
            [0.0, 1.0]
        );
        let matrix = CsrMatrix::from_triplets(2, [(0, 0, -4.0), (1, 1, -9.0)]).unwrap();
        let x = matrix.solve_minres(&[8.0, 9.0], 1e-12, 1).unwrap();
        assert!((x[0] + 2.0).abs() < 1e-12 && (x[1] + 1.0).abs() < 1e-12);
        assert_eq!(matrix.solve_minres(&[0.0; 2], 1e-12, 1).unwrap(), [0.0; 2]);
    }

    #[test]
    fn minres_rejects_nonsymmetric_and_inconsistent_systems() {
        let matrix = CsrMatrix::from_triplets(2, [(0, 1, 1.0)]).unwrap();
        assert_eq!(
            matrix.solve_minres(&[0.0, 1.0], 1e-9, 5),
            Err(LinearError::NotSymmetric)
        );
        let matrix = CsrMatrix::from_triplets(2, [(0, 0, 1.0)]).unwrap();
        assert_eq!(
            matrix.solve_minres(&[0.0, 1.0], 1e-9, 5),
            Err(LinearError::NumericalBreakdown)
        );
    }

    #[test]
    fn bordered_blocks_equal_their_triplets() {
        let a = CsrMatrix::from_triplets(2, [(0, 0, 2.), (0, 1, 1.), (1, 1, 3.)]).unwrap();
        let b = CsrMatrix::from_triplets(1, [(0, 0, 5.)]).unwrap();
        let border = vec![
            (0, 0, 7.),
            (4, 1, -1.),
            (1, 4, -1.),
            (4, 0, 2.),
            (0, 4, 2.),
            (4, 4, -0.5),
        ];
        let whole = [(1, 1, 2.), (1, 2, 1.), (2, 2, 3.), (3, 3, 5.)];
        let whole = CsrMatrix::from_triplets(5, whole.into_iter().chain(border.clone())).unwrap();
        let blocks = [(1, &a), (3, &b)];
        let joined = CsrMatrix::bordered(5, &blocks, border.clone(), 10).unwrap();
        assert_eq!(joined.offsets, whole.offsets);
        assert_eq!(joined.columns, whole.columns);
        assert_eq!(joined.values, whole.values);
        assert_eq!(joined.diagonal(5), [7., 2., 3., 5., -0.5]);
        let refused = CsrMatrix::bordered(5, &blocks, border, 9);
        assert_eq!(refused.unwrap_err(), LinearError::StorageLimit);
        // A border entry inside a block.
        assert!(CsrMatrix::bordered(5, &blocks, vec![(1, 1, 1.)], 10).is_err());
    }
}
