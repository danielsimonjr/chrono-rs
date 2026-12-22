//! Replay of `ChGeneralizedEigenSolverKrylovSchur::SolveUndamped` on 17 requests.
//!
//! Declared tolerances, with `tol` the iteration tolerance of the row (1e-10, one row 1e-6):
//! eigenvalues within `100 tol` of the largest magnitude found; the span of each cluster of
//! eigenvectors (eigenvalues within 1e-6 of the largest magnitude) within `1e4 tol` plus 100 times the
//! equation residual of Chrono's vectors (the copies of repeated eigenvalues reach only 6e-8) (sine of the
//! angle, positions only, insensitive to sign, phase and the basis of repeated eigenvalues);
//! the equations of the system, with the multipliers, within `1e3 tol` of the norms of the terms.
//! Iterates differ from Chrono's, so only these converged quantities are compared.
use chrono_rs::modal_eigen::{KrylovSchurSolver, ModalError, ModeRequest, SparseMatrix, C64};

struct Row {
    v: Vec<f64>,
    at: usize,
}

impl Row {
    fn next(&mut self) -> f64 {
        self.at += 1;
        self.v[self.at - 1]
    }
    fn count(&mut self) -> usize {
        self.next() as usize
    }
    fn sparse(&mut self, rows: usize, cols: usize) -> SparseMatrix {
        let n = self.count();
        let entries: Vec<_> = (0..n)
            .map(|_| (self.count(), self.count(), self.next()))
            .collect();
        SparseMatrix::from_triplets(rows, cols, entries).unwrap()
    }
    fn complex(&mut self) -> C64 {
        C64::new(self.next(), self.next())
    }
}

fn dot(a: &[C64], b: &[C64]) -> C64 {
    chrono_rs::modal_eigen::dotc(a, b)
}

fn nrm(a: &[C64]) -> f64 {
    chrono_rs::modal_eigen::norm(a)
}

// Relative residual of the equations of the mode (positions and multipliers), and of the constraints.
fn residual(
    m: &SparseMatrix,
    k: &SparseMatrix,
    cq: &SparseMatrix,
    lambda: C64,
    x: &[C64],
) -> (f64, f64) {
    let n = m.rows();
    let (u, mu) = x.split_at(n);
    let mu_t: Vec<C64> = {
        let mut out = vec![C64::ZERO; n];
        for (i, j, v) in cq.entries() {
            out[j] += mu[i].scale(v);
        }
        out
    };
    let ku = k.multiply_complex(u);
    let mu_u = m.multiply_complex(u);
    let mut r = 0.;
    for i in 0..n {
        r += (ku[i] + lambda * mu_u[i] + mu_t[i]).norm_sqr();
    }
    // Norms of the terms, so that a mode with vanishing forces (rigid body) is judged in absolute terms.
    let scale = (k.norm() + lambda.abs() * m.norm()) * nrm(u) + cq.norm() * nrm(mu);
    let cu = cq.multiply_complex(u);
    let cscale = nrm(u) * cq.norm();
    (r.sqrt() / scale, nrm(&cu) / cscale.max(1e-300))
}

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

#[test]
fn chrono_modes_converged_quantities() {
    let text = include_str!("modal-krylov.csv");
    assert_eq!(text.lines().count(), 17);
    let mut worst_value = 0f64;
    let mut worst_vector = 0f64;
    for line in text.lines() {
        let mut row = Row {
            v: line.split(',').map(|x| x.parse().unwrap()).collect(),
            at: 0,
        };
        let id = row.count();
        let _system = row.count();
        let scale = row.next() != 0.;
        let positions_only = row.next() != 0.;
        let tol = row.next();
        let nreq = row.count();
        let requests: Vec<ModeRequest> = (0..nreq)
            .map(|_| ModeRequest {
                count: row.count(),
                frequency: row.next(),
            })
            .collect();
        let (n, c) = (row.count(), row.count());
        let (m, _r, k, cq) = (
            row.sparse(n, n),
            row.sparse(n, n),
            row.sparse(n, n),
            row.sparse(c, n),
        );
        let count = row.next() as i64;
        let solver = KrylovSchurSolver {
            tolerance: tol,
            max_iterations: 500,
        };
        let result = solver.solve_undamped(&m, &k, &cq, &requests, scale, positions_only);
        if count < 0 {
            assert_eq!(result.unwrap_err(), ModalError::InaccurateMode, "case {id}");
            continue;
        }
        let solution = result.unwrap_or_else(|e| panic!("case {id}: {e:?}"));
        let count = count as usize;
        assert_eq!(solution.eigenvalues.len(), count, "case {id}");
        let reference: Vec<C64> = (0..count).map(|_| row.complex()).collect();
        let vectors: Vec<Vec<C64>> = (0..count)
            .map(|_| {
                let len = row.count();
                (0..len).map(|_| row.complex()).collect()
            })
            .collect();
        let magnitude = reference.iter().fold(1e-300f64, |s, z| s.max(z.abs()));
        for (a, b) in solution.eigenvalues.iter().zip(&reference) {
            let d = (*a - *b).abs() / magnitude;
            worst_value = worst_value.max(d / tol);
            assert!(d <= 100. * tol, "case {id}: {a:?} vs {b:?}");
        }
        for v in &solution.eigenvectors {
            assert_eq!(v.len(), n + if positions_only { 0 } else { c });
        }
        if !positions_only {
            for (lambda, v) in solution.eigenvalues.iter().zip(&solution.eigenvectors) {
                residual_ok(&m, &k, &cq, *lambda, v, 1e3 * tol);
            }
        }
        // Chrono's own residual limits the comparison: the error of a vector is about its residual
        // over the relative gap to the next eigenvalue, at least 1e-2 in these systems.
        let mut theirs = 0.;
        if !positions_only {
            theirs = reference
                .iter()
                .zip(&vectors)
                .map(|(l, v)| residual(&m, &k, &cq, *l, v).0)
                .fold(0., f64::max);
            let ours = solution
                .eigenvalues
                .iter()
                .zip(&solution.eigenvectors)
                .map(|(l, v)| residual(&m, &k, &cq, *l, v).0)
                .fold(0., f64::max);
            eprintln!("case {id}: equation residual of Chrono {theirs:.2e}, of Rust {ours:.2e}");
        }
        // Clusters of equal eigenvalues are compared as subspaces of the positions.
        let mut start = 0;
        while start < count {
            let mut end = start + 1;
            while end < count && (reference[end] - reference[start]).abs() <= 1e-6 * magnitude {
                end += 1;
            }
            let mut basis: Vec<Vec<C64>> = Vec::new();
            for v in &solution.eigenvectors[start..end] {
                let mut w = v[..n].to_vec();
                for _ in 0..2 {
                    for b in &basis {
                        let d = dot(b, &w);
                        w.iter_mut().zip(b).for_each(|(x, y)| *x -= d * *y);
                    }
                }
                let norm = nrm(&w);
                basis.push(w.into_iter().map(|z| z / norm).collect());
            }
            for v in &vectors[start..end] {
                let mut w = v[..n].to_vec();
                let norm = nrm(&w);
                for b in &basis {
                    let d = dot(b, &w);
                    w.iter_mut().zip(b).for_each(|(x, y)| *x -= d * *y);
                }
                let left = nrm(&w) / norm;
                worst_vector = worst_vector.max(left / tol);
                assert!(
                    left <= 1e4 * tol + 100. * theirs,
                    "case {id}: cluster {start}..{end} left {left}"
                );
            }
            start = end;
        }
    }
    eprintln!("worst eigenvalue difference {worst_value:.3e} tol, worst subspace difference {worst_vector:.3e} tol");
}

#[test]
fn invalid_requests_are_rejected() {
    let one = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 1.)]).unwrap();
    let k = SparseMatrix::from_triplets(2, 2, [(0, 0, 2.), (0, 1, -1.), (1, 0, -1.), (1, 1, 2.)])
        .unwrap();
    let none = SparseMatrix::from_triplets(0, 2, []).unwrap();
    let solver = KrylovSchurSolver::default();
    let request = [ModeRequest {
        count: 1,
        frequency: 1.,
    }];
    assert!(solver
        .solve_undamped(&one, &k, &none, &request, true, true)
        .is_ok());
    let nan = [ModeRequest {
        count: 1,
        frequency: f64::NAN,
    }];
    assert_eq!(
        solver
            .solve_undamped(&one, &k, &none, &nan, true, true)
            .unwrap_err(),
        ModalError::InvalidInput
    );
    let bad = KrylovSchurSolver {
        tolerance: 0.,
        max_iterations: 10,
    };
    assert!(bad
        .solve_undamped(&one, &k, &none, &request, true, true)
        .is_err());
    let wrong = SparseMatrix::from_triplets(3, 3, []).unwrap();
    assert!(solver
        .solve_undamped(&one, &wrong, &none, &request, true, true)
        .is_err());
    // A coordinate without mass and stiffness has no finite frequency and cannot be searched.
    let zero = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.)]).unwrap();
    assert!(solver
        .solve_undamped(&zero, &zero, &none, &request, true, true)
        .is_err());
    // No requests: no modes.
    let solution = solver
        .solve_undamped(&one, &k, &none, &[], true, true)
        .unwrap();
    assert!(solution.eigenvalues.is_empty());
}
