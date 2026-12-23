//! Support shared by the replays of the modal solvers: the reader of a fixture row and the
//! comparison of the span of eigenvectors that belong to one cluster of eigenvalues.
#![allow(dead_code)]
use chrono_rs::modal_eigen::{
    dotc, norm, ModalError, ModalSolution, ModeRequest, SparseMatrix, C64,
};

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

    /// Request count, then (count, frequency) pairs. The fixtures hold the angular frequencies (rad/s) that the C++
    /// eigensolvers take; a [ModeRequest] takes Hz.
    pub fn requests(&mut self) -> Vec<ModeRequest> {
        let n = self.count();
        (0..n)
            .map(|_| ModeRequest {
                count: self.count(),
                frequency: self.next() / std::f64::consts::TAU,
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

/// Solver under test: iteration tolerance, M, K, Cq, requests, scale constraints, positions only.
pub type Solve<'a> = dyn Fn(
        f64,
        &SparseMatrix,
        &SparseMatrix,
        &SparseMatrix,
        &[ModeRequest],
        bool,
        bool,
    ) -> Result<ModalSolution, ModalError>
    + 'a;

fn residual_ok(
    m: &SparseMatrix,
    k: &SparseMatrix,
    cq: &SparseMatrix,
    lambda: C64,
    x: &[C64],
    bound: f64,
) {
    let (equation, constraint) = residual(m, k, cq, lambda, x);
    assert!(
        equation <= bound && constraint <= bound,
        "residuals {equation} and {constraint}"
    );
}

/// Replay the rows of an undamped fixture (case, system, scale constraints, positions only,
/// tolerance, requests, system, then the count, eigenvalues and eigenvectors of Chrono; a count
/// of -1 is a request that Chrono rejects). Declared tolerances, with `tol` the iteration tolerance
/// of the row: eigenvalues within `100 tol` of the largest magnitude found; the span of each cluster
/// of eigenvectors within `1e4 tol` plus 100 times the equation residual of Chrono's vectors; the
/// equations of the system with the multipliers within `1e3 tol` of the norms of the terms; a
/// rejected request must give `InaccurateMode`. Returns the largest eigenvalue and span
/// differences as fractions of these bounds.
pub fn replay_undamped(text: &str, rows: usize, solve: &Solve) -> (f64, f64) {
    assert_eq!(text.lines().count(), rows);
    let (mut worst_value, mut worst_vector) = (0f64, 0f64);
    for line in text.lines() {
        let mut row = Row::new(line);
        let id = row.count();
        let _system = row.count();
        let scale = row.next() != 0.;
        let positions_only = row.next() != 0.;
        let tol = row.next();
        let requests = row.requests();
        let (n, c) = (row.count(), row.count());
        let (m, _r, k, cq) = (
            row.sparse(n, n),
            row.sparse(n, n),
            row.sparse(n, n),
            row.sparse(c, n),
        );
        let count = row.next() as i64;
        let result = solve(tol, &m, &k, &cq, &requests, scale, positions_only);
        if count < 0 {
            assert_eq!(result.unwrap_err(), ModalError::InaccurateMode, "case {id}");
            continue;
        }
        let solution = result.unwrap_or_else(|e| panic!("case {id}: {e:?}"));
        let count = count as usize;
        assert_eq!(solution.eigenvalues.len(), count, "case {id}");
        let reference: Vec<C64> = (0..count).map(|_| row.complex()).collect();
        let vectors = row.vectors(count);
        let magnitude = reference.iter().fold(1e-300f64, |s, z| s.max(z.abs()));
        for (a, b) in solution.eigenvalues.iter().zip(&reference) {
            let d = (*a - *b).abs() / magnitude;
            worst_value = worst_value.max(d / (100. * tol));
            assert!(d <= 100. * tol, "case {id}: {a:?} vs {b:?}");
        }
        for v in &solution.eigenvectors {
            assert_eq!(v.len(), n + if positions_only { 0 } else { c });
        }
        // Chrono's own residual limits the comparison of vectors.
        let mut theirs = 0.;
        if !positions_only {
            for (lambda, v) in solution.eigenvalues.iter().zip(&solution.eigenvectors) {
                residual_ok(&m, &k, &cq, *lambda, v, 1e3 * tol);
            }
            theirs = reference
                .iter()
                .zip(&vectors)
                .map(|(l, v)| residual(&m, &k, &cq, *l, v).0)
                .fold(0., f64::max);
        }
        // Clusters of equal eigenvalues are compared as subspaces of the positions.
        let (left, start, end) =
            worst_span(&reference, magnitude, &solution.eigenvectors, &vectors, n);
        worst_vector = worst_vector.max(left / (1e4 * tol + 100. * theirs));
        assert!(
            left <= 1e4 * tol + 100. * theirs,
            "case {id}: cluster {start}..{end} left {left}"
        );
    }
    (worst_value, worst_vector)
}
