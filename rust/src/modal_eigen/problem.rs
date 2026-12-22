//! Scaled modal problem with constraints (Chrono `ChModalProblem`) and the
//! sparse matrix type of the eigenvalue solvers.
use super::{complex::C64, ModalError};
use crate::linear::{CsrMatrix, SparseLu};
use std::collections::BTreeMap;

/// Real sparse matrix with sorted rows. Zero entries are not stored.
#[derive(Clone, Debug, PartialEq)]
pub struct SparseMatrix {
    rows: usize,
    cols: usize,
    data: Vec<Vec<(usize, f64)>>,
}

impl SparseMatrix {
    /// Assemble zero-based (row, column, value) entries. Repeated entries are added.
    pub fn from_triplets(
        rows: usize,
        cols: usize,
        entries: impl IntoIterator<Item = (usize, usize, f64)>,
    ) -> Result<Self, ModalError> {
        let mut maps: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); rows];
        for (i, j, v) in entries {
            if i >= rows || j >= cols || !v.is_finite() {
                return Err(ModalError::InvalidInput);
            }
            *maps[i].entry(j).or_insert(0.) += v;
        }
        let data = maps
            .into_iter()
            .map(|m| m.into_iter().filter(|&(_, v)| v != 0.).collect())
            .collect();
        Ok(Self { rows, cols, data })
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    /// Entry (i, j), zero if it is not stored.
    pub fn get(&self, i: usize, j: usize) -> f64 {
        self.data[i]
            .binary_search_by_key(&j, |e| e.0)
            .map_or(0., |k| self.data[i][k].1)
    }

    /// Stored entries of row `i` as (column, value).
    pub fn row(&self, i: usize) -> &[(usize, f64)] {
        &self.data[i]
    }

    /// All stored entries as (row, column, value).
    pub fn entries(&self) -> impl Iterator<Item = (usize, usize, f64)> + '_ {
        self.data
            .iter()
            .enumerate()
            .flat_map(|(i, r)| r.iter().map(move |&(j, v)| (i, j, v)))
    }

    /// Product with a real vector.
    pub fn multiply(&self, x: &[f64]) -> Vec<f64> {
        self.data
            .iter()
            .map(|r| r.iter().map(|&(j, v)| v * x[j]).sum())
            .collect()
    }

    /// Product of the transpose with a real vector.
    pub fn multiply_transposed(&self, y: &[f64]) -> Vec<f64> {
        let mut out = vec![0.; self.cols];
        for (i, r) in self.data.iter().enumerate() {
            for &(j, v) in r {
                out[j] += v * y[i];
            }
        }
        out
    }

    /// Product with a complex vector.
    pub fn multiply_complex(&self, x: &[C64]) -> Vec<C64> {
        self.data
            .iter()
            .map(|r| r.iter().fold(C64::ZERO, |s, &(j, v)| s + x[j].scale(v)))
            .collect()
    }

    /// `diag(left) * self * diag(right)`.
    pub fn scaled(&self, left: &[f64], right: &[f64]) -> Self {
        let data = self
            .data
            .iter()
            .enumerate()
            .map(|(i, r)| {
                r.iter()
                    .map(|&(j, v)| (j, left[i] * v * right[j]))
                    .collect()
            })
            .collect();
        Self {
            rows: self.rows,
            cols: self.cols,
            data,
        }
    }

    /// Entrywise absolute value.
    pub fn abs(&self) -> Self {
        let mut out = self.clone();
        for r in &mut out.data {
            for e in r {
                e.1 = e.1.abs();
            }
        }
        out
    }

    /// Frobenius norm.
    pub fn norm(&self) -> f64 {
        self.entries().map(|e| e.2 * e.2).sum::<f64>().sqrt()
    }

    fn scale_row(&mut self, i: usize, factor: f64) {
        for e in &mut self.data[i] {
            e.1 *= factor;
        }
    }
}

struct Factorization {
    lu: SparseLu,
    shift: f64,
    constraint_size: f64,
}

/// Eigenvalue problem `(K - w²M) u + Cqᵀ μ = 0`, `Cq u = 0`, in coordinates
/// scaled to unit masses (those without mass by their stiffness) and
/// constraints scaled to rows of unit norm: `ChModalProblem`.
pub struct ModalProblem {
    mass: SparseMatrix,
    stiffness: SparseMatrix,
    jacobian: SparseMatrix,
    coordinate_scales: Vec<f64>,
    constraint_scales: Vec<f64>,
    num_masses: usize,
    mean_stiffness: f64,
    factorization: Option<Factorization>,
}

impl ModalProblem {
    /// Scale the mass matrix `m` (n x n), stiffness `k` (n x n) and Jacobian `cq`
    /// (constraints x n). Constraints are scaled only if `scale_constraints`.
    #[allow(clippy::needless_range_loop)]
    pub fn new(
        m: &SparseMatrix,
        k: &SparseMatrix,
        cq: &SparseMatrix,
        scale_constraints: bool,
    ) -> Result<Self, ModalError> {
        let n = m.rows();
        if m.cols() != n || k.rows() != n || k.cols() != n || cq.cols() != n {
            return Err(ModalError::InvalidInput);
        }
        let mut max_stiffness = 0f64;
        let mut mean_stiffness = 0.;
        let mut num_masses = 0usize;
        for i in 0..n {
            let mass = m.get(i, i);
            if mass > 0. {
                let stiffness = k.get(i, i).abs() / mass;
                max_stiffness = max_stiffness.max(stiffness);
                mean_stiffness += stiffness;
                num_masses += 1;
            }
        }
        mean_stiffness /= num_masses.max(1) as f64;
        let coordinate_scales: Vec<f64> = (0..n)
            .map(|i| {
                if m.get(i, i) > 0. {
                    1. / m.get(i, i).sqrt()
                } else if k.get(i, i) > 0. && max_stiffness > 0. {
                    (max_stiffness / k.get(i, i)).sqrt()
                } else {
                    1.
                }
            })
            .collect();
        let ones = vec![1.; cq.rows()];
        let mut jacobian = cq.scaled(&ones, &coordinate_scales);
        let mut constraint_scales = ones;
        if scale_constraints {
            for i in 0..jacobian.rows() {
                let norm = jacobian
                    .row(i)
                    .iter()
                    .map(|e| e.1 * e.1)
                    .sum::<f64>()
                    .sqrt();
                if norm > 0. {
                    constraint_scales[i] = 1. / norm;
                    jacobian.scale_row(i, constraint_scales[i]);
                }
            }
        }
        Ok(Self {
            mass: m.scaled(&coordinate_scales, &coordinate_scales),
            stiffness: k.scaled(&coordinate_scales, &coordinate_scales),
            jacobian,
            coordinate_scales,
            constraint_scales,
            num_masses,
            mean_stiffness,
            factorization: None,
        })
    }

    pub fn num_coordinates(&self) -> usize {
        self.mass.rows()
    }

    /// Number of coordinates with mass.
    pub fn num_masses(&self) -> usize {
        self.num_masses
    }

    pub fn num_constraints(&self) -> usize {
        self.jacobian.rows()
    }

    pub fn mass(&self) -> &SparseMatrix {
        &self.mass
    }

    pub fn stiffness(&self) -> &SparseMatrix {
        &self.stiffness
    }

    pub fn jacobian(&self) -> &SparseMatrix {
        &self.jacobian
    }

    pub fn coordinate_scales(&self) -> &[f64] {
        &self.coordinate_scales
    }

    pub fn constraint_scales(&self) -> &[f64] {
        &self.constraint_scales
    }

    /// Scale another matrix of the system, such as the damping matrix, as the mass matrix.
    pub fn scale(&self, r: &SparseMatrix) -> SparseMatrix {
        r.scaled(&self.coordinate_scales, &self.coordinate_scales)
    }

    /// Mean ratio of the diagonal entries of the stiffness and mass matrices.
    pub fn mean_stiffness(&self) -> f64 {
        self.mean_stiffness
    }

    /// Upper limit for the squares of the angular frequencies. Constraints and
    /// massless coordinates have infinite frequencies far above it.
    pub fn frequency_limit(&self) -> f64 {
        1e3 * self.num_coordinates() as f64 * self.mean_stiffness
    }

    /// Factorize `[K - w2 M, Cqᵀ; Cq, 0]`. Fails if `w2` is the square of a natural frequency.
    pub fn factorize(&mut self, w2: f64) -> Result<(), ModalError> {
        self.factorization = None;
        let n = self.num_coordinates();
        let m = self.num_constraints();
        if n == 0 {
            return Err(ModalError::InvalidInput);
        }
        let mut entries: Vec<(usize, usize, f64)> = Vec::new();
        let mut size = 0.;
        for i in 0..n {
            entries.extend(self.stiffness.row(i).iter().map(|&(j, v)| (i, j, v)));
            entries.extend(self.mass.row(i).iter().map(|&(j, v)| (i, j, -w2 * v)));
            size += (self.stiffness.get(i, i) - w2 * self.mass.get(i, i)).abs() / n as f64;
        }
        let constraint_size = if size > 0. { size } else { 1. };
        for i in 0..m {
            for &(j, v) in self.jacobian.row(i) {
                entries.push((n + i, j, constraint_size * v));
                entries.push((j, n + i, constraint_size * v));
            }
            entries.push((n + i, n + i, -1e-14 * constraint_size));
        }
        let matrix =
            CsrMatrix::from_triplets(n + m, entries).map_err(|_| ModalError::InvalidInput)?;
        let lu = matrix.factor_lu().map_err(|_| ModalError::Factorization)?;
        self.factorization = Some(Factorization {
            lu,
            shift: w2,
            constraint_size,
        });
        Ok(())
    }

    /// Delete the factorization.
    pub fn clear_factorization(&mut self) {
        self.factorization = None;
    }

    /// True if the current factorization is that of the shift `w2`.
    pub fn is_factorized(&self, w2: f64) -> bool {
        self.factorization.as_ref().is_some_and(|f| f.shift == w2)
    }

    /// Shift `w2` of the last factorization.
    pub fn shift(&self) -> f64 {
        self.factorization.as_ref().map_or(0., |f| f.shift)
    }

    /// Solve `[K - w2 M, Cqᵀ; Cq, 0] [u; μ] = [f; 0]` with the current factorization.
    /// Returns `u` followed by `μ`.
    pub fn solve(&self, f: &[f64]) -> Result<Vec<f64>, ModalError> {
        let fact = self
            .factorization
            .as_ref()
            .ok_or(ModalError::Factorization)?;
        let n = self.num_coordinates();
        let m = self.num_constraints();
        if f.len() != n {
            return Err(ModalError::InvalidInput);
        }
        let mut rhs = f.to_vec();
        rhs.resize(n + m, 0.);
        let mut x = fact.lu.solve(&rhs).map_err(|_| ModalError::Factorization)?;
        for v in &mut x[n..] {
            *v *= fact.constraint_size;
        }
        Ok(x)
    }

    /// Lagrange multipliers of a mode with eigenvalue `lambda = -w²` and positions `u`:
    /// `(K + lambda M) u + Cqᵀ μ = 0`. The factorization should have a shift close to `w²`.
    pub fn multipliers(&self, lambda: f64, u: &[f64]) -> Result<Vec<f64>, ModalError> {
        let shift = self
            .factorization
            .as_ref()
            .ok_or(ModalError::Factorization)?
            .shift;
        let f: Vec<f64> = self
            .mass
            .multiply(u)
            .into_iter()
            .map(|v| -(lambda + shift) * v)
            .collect();
        let n = self.num_coordinates();
        Ok(self.solve(&f)?[n..].to_vec())
    }
}
