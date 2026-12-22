//! Support shared by the replays of the modal solvers: the reader of a fixture row and the
//! comparison of the span of eigenvectors that belong to one cluster of eigenvalues.
#![allow(dead_code)]
use chrono_rs::modal_eigen::{dotc, norm, ModeRequest, SparseMatrix, C64};

/// One comma-separated row of a fixture, read value by value.
pub struct Row {
    v: Vec<f64>,
    at: usize,
}

impl Row {
    pub fn new(line: &str) -> Self {
        Self {
            v: line.split(',').map(|x| x.parse().unwrap()).collect(),
            at: 0,
        }
    }

    pub fn next(&mut self) -> f64 {
        self.at += 1;
        self.v[self.at - 1]
    }

    pub fn count(&mut self) -> usize {
        self.next() as usize
    }

    pub fn complex(&mut self) -> C64 {
        C64::new(self.next(), self.next())
    }

    /// Entry count, then (row, column, value) triplets.
    pub fn sparse(&mut self, rows: usize, cols: usize) -> SparseMatrix {
        let n = self.count();
        let entries: Vec<_> = (0..n)
            .map(|_| (self.count(), self.count(), self.next()))
            .collect();
        SparseMatrix::from_triplets(rows, cols, entries).unwrap()
    }

    /// Request count, then (count, frequency) pairs.
    pub fn requests(&mut self) -> Vec<ModeRequest> {
        let n = self.count();
        (0..n)
            .map(|_| ModeRequest {
                count: self.count(),
                frequency: self.next(),
            })
            .collect()
    }

    /// `count` vectors, each with its length and complex entries.
    pub fn vectors(&mut self, count: usize) -> Vec<Vec<C64>> {
        (0..count)
            .map(|_| {
                let len = self.count();
                (0..len).map(|_| self.complex()).collect()
            })
            .collect()
    }
}

/// Relative residual of the equations `(K + λ M) u + Cqᵀ μ = 0` of a vector `[u; μ]` and of
/// the constraints `Cq u = 0`, judged against the norms of the terms.
pub fn residual(
    m: &SparseMatrix,
    k: &SparseMatrix,
    cq: &SparseMatrix,
    lambda: C64,
    x: &[C64],
) -> (f64, f64) {
    let (u, mu) = x.split_at(m.rows());
    let ku = k.multiply_complex(u);
    let mu_u = m.multiply_complex(u);
    let forces = transposed_forces(cq, mu, u.len());
    let r: f64 = (0..u.len())
        .map(|i| (ku[i] + lambda * mu_u[i] + forces[i]).norm_sqr())
        .sum();
    let scale = (k.norm() + lambda.abs() * m.norm()) * norm(u) + cq.norm() * norm(mu);
    constraint_residual(cq, u, r.sqrt() / scale)
}

/// `Cqᵀ μ` for `n` coordinates.
pub fn transposed_forces(cq: &SparseMatrix, mu: &[C64], n: usize) -> Vec<C64> {
    let mut out = vec![C64::ZERO; n];
    for (i, j, v) in cq.entries() {
        out[j] += mu[i].scale(v);
    }
    out
}

/// The pair (equation residual, relative residual of the constraints of `u`).
pub fn constraint_residual(cq: &SparseMatrix, u: &[C64], equation: f64) -> (f64, f64) {
    let cu = cq.multiply_complex(u);
    (equation, norm(&cu) / (norm(u) * cq.norm()).max(1e-300))
}

/// Compare clusters of equal eigenvalues (those of `reference` within `1e-6 magnitude`) as
/// subspaces of the first `n` entries. Returns the largest fraction of a vector of `theirs`
/// outside the span of the vectors of `ours` of its cluster, with the cluster bounds.
pub fn worst_span(
    reference: &[C64],
    magnitude: f64,
    ours: &[Vec<C64>],
    theirs: &[Vec<C64>],
    n: usize,
) -> (f64, usize, usize) {
    let mut worst = (0., 0, 0);
    let mut start = 0;
    while start < reference.len() {
        let mut end = start + 1;
        while end < reference.len() && (reference[end] - reference[start]).abs() <= 1e-6 * magnitude
        {
            end += 1;
        }
        let mut basis: Vec<Vec<C64>> = Vec::new();
        for v in &ours[start..end] {
            let mut w = v[..n].to_vec();
            for _ in 0..2 {
                remove_span(&mut w, &basis);
            }
            let length = norm(&w);
            basis.push(w.into_iter().map(|z| z / length).collect());
        }
        for v in &theirs[start..end] {
            let mut w = v[..n].to_vec();
            let length = norm(&w);
            remove_span(&mut w, &basis);
            let left = norm(&w) / length;
            if left > worst.0 {
                worst = (left, start, end);
            }
        }
        start = end;
    }
    worst
}

fn remove_span(w: &mut [C64], basis: &[Vec<C64>]) {
    for b in basis {
        let d = dotc(b, w);
        w.iter_mut().zip(b).for_each(|(x, y)| *x -= d * *y);
    }
}
