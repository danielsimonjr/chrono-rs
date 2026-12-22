//! Replay of `ChGeneralizedEigenSolverKrylovSchur::SolveQuadratic` on 16 requests, with the
//! natural frequencies, damped frequencies and damping ratios of `ChGeneralizedEigenSolver`.
//!
//! Declared tolerances, with `tol` the iteration tolerance of the row (1e-10, one row 1e-6):
//! eigenvalues within `1e3 tol` of the largest magnitude found (the operator is not normal);
//! the helper functions of the frequencies 1e-14 relative, applied to Chrono's eigenvalues;
//! the span of each cluster of eigenvectors within `1e4 tol` plus 100 times the residual of
//! Chrono's vectors (sine of the angle on the positions, insensitive to phase and to the basis
//! of repeated eigenvalues); the equations of the system with the multipliers within `1e3 tol`.
use chrono_rs::modal_eigen::{norm, KrylovSchurSolver, ModalError, ModeRequest, SparseMatrix, C64};

#[path = "common/modal.rs"]
mod modal_support;
use modal_support::{constraint_residual, transposed_forces, worst_span, Row};

struct System {
    m: SparseMatrix,
    r: SparseMatrix,
    k: SparseMatrix,
    cq: SparseMatrix,
}

// Relative residual of the quadratic equations with the multipliers, and of the constraints.
fn residual(s: &System, lambda: C64, x: &[C64]) -> (f64, f64) {
    let n = s.m.rows();
    let (u, mu) = (&x[..n], &x[2 * n..]);
    let forces = transposed_forces(&s.cq, mu, n);
    let (mu_u, ru, ku) = (
        s.m.multiply_complex(u),
        s.r.multiply_complex(u),
        s.k.multiply_complex(u),
    );
    let r: f64 = (0..n)
        .map(|i| (lambda * lambda * mu_u[i] + lambda * ru[i] + ku[i] + forces[i]).norm_sqr())
        .sum();
    let scale = (lambda.abs().powi(2) * s.m.norm() + lambda.abs() * s.r.norm() + s.k.norm())
        * norm(u)
        + s.cq.norm() * norm(mu);
    constraint_residual(&s.cq, u, r.sqrt() / scale)
}

#[test]
fn chrono_damped_modes_converged_quantities() {
    let text = include_str!("modal-damped.csv");
    assert_eq!(text.lines().count(), 16);
    let (mut worst_value, mut worst_span_value, mut worst_residual) = (0f64, 0f64, 0f64);
    for line in text.lines() {
        let mut row = Row::new(line);
        let id = row.count();
        let _system = row.count();
        let scale = row.next() != 0.;
        let positions_only = row.next() != 0.;
        let tol = row.next();
        let requests = row.requests();
        let (n, c) = (row.count(), row.count());
        let sys = System {
            m: row.sparse(n, n),
            r: row.sparse(n, n),
            k: row.sparse(n, n),
            cq: row.sparse(c, n),
        };
        let count = row.next() as i64;
        let solver = KrylovSchurSolver {
            tolerance: tol,
            max_iterations: 500,
        };
        let result = solver.solve_quadratic(
            &sys.m,
            &sys.r,
            &sys.k,
            &sys.cq,
            &requests,
            scale,
            positions_only,
        );
        if count < 0 {
            assert_eq!(result.unwrap_err(), ModalError::InaccurateMode, "case {id}");
            continue;
        }
        let solution = result.unwrap_or_else(|e| panic!("case {id}: {e:?}"));
        let count = count as usize;
        assert_eq!(solution.eigenvalues.len(), count, "case {id}");
        let reference: Vec<C64> = (0..count).map(|_| row.complex()).collect();
        let helpers: Vec<[f64; 3]> = (0..count)
            .map(|_| [row.next(), row.next(), row.next()])
            .collect();
        let vectors = row.vectors(count);
        let magnitude = reference.iter().fold(1e-300f64, |s, z| s.max(z.abs()));
        for (a, b) in solution.eigenvalues.iter().zip(&reference) {
            let difference = (*a - *b).abs() / (tol * magnitude);
            worst_value = worst_value.max(difference);
            assert!(difference <= 1e3, "case {id}: {a:?} vs {b:?}");
        }
        let natural = KrylovSchurSolver::natural_frequencies(&reference);
        let damped = KrylovSchurSolver::damped_frequencies(&reference);
        let ratios = KrylovSchurSolver::damping_ratios(&reference);
        for (i, h) in helpers.iter().enumerate() {
            for (a, b) in [natural[i], damped[i], ratios[i]].iter().zip(h) {
                assert!(
                    (a - b).abs() <= 1e-14 * b.abs().max(1.),
                    "case {id}: {a} vs {b}"
                );
            }
        }
        let expected = if positions_only { n } else { 2 * n + c };
        let mut theirs = 0.;
        if !positions_only {
            for (l, v) in reference.iter().zip(&vectors) {
                theirs = f64::max(theirs, residual(&sys, *l, v).0);
            }
            for (l, v) in solution.eigenvalues.iter().zip(&solution.eigenvectors) {
                assert_eq!(v.len(), expected);
                let (equation, constraint) = residual(&sys, *l, v);
                worst_residual = worst_residual.max(equation).max(constraint);
                assert!(
                    equation <= 1e3 * tol && constraint <= 1e3 * tol,
                    "case {id}: {equation} {constraint}"
                );
                // The state holds lambda times the positions.
                let drift = (0..n)
                    .map(|i| (v[n + i] - *l * v[i]).norm_sqr())
                    .sum::<f64>()
                    .sqrt();
                assert!(drift <= 1e-12 * norm(v), "case {id}: state drift {drift}");
            }
        }
        let (left, start, end) =
            worst_span(&reference, magnitude, &solution.eigenvectors, &vectors, n);
        worst_span_value = worst_span_value.max(left / tol);
        assert!(
            left <= 1e4 * tol + 100. * theirs,
            "case {id}: cluster {start}..{end} left {left}"
        );
    }
    eprintln!(
        "worst eigenvalue difference {worst_value:.3e} tol, subspace {worst_span_value:.3e} tol, residual {worst_residual:.3e}"
    );
}

#[test]
fn zero_eigenvalue_and_invalid_requests() {
    assert_eq!(
        KrylovSchurSolver::damping_ratios(&[C64::ZERO, C64::new(-1., 2.)])[0],
        0.
    );
    let r = KrylovSchurSolver::damping_ratios(&[C64::new(-3., 4.)]);
    assert!((r[0] - 0.6).abs() < 1e-15);
    let f = KrylovSchurSolver::natural_frequencies(&[C64::new(-3., 4.)]);
    assert!((f[0] - 5. / std::f64::consts::TAU).abs() < 1e-15);
    let one = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 1.)]).unwrap();
    let k = SparseMatrix::from_triplets(2, 2, [(0, 0, 2.), (0, 1, -1.), (1, 0, -1.), (1, 1, 2.)])
        .unwrap();
    let none = SparseMatrix::from_triplets(0, 2, []).unwrap();
    let wrong = SparseMatrix::from_triplets(3, 3, []).unwrap();
    let solver = KrylovSchurSolver::default();
    let request = [ModeRequest {
        count: 1,
        frequency: 1.,
    }];
    assert!(solver
        .solve_quadratic(&one, &one, &k, &none, &request, true, true)
        .is_ok());
    assert!(solver
        .solve_quadratic(&one, &wrong, &k, &none, &request, true, true)
        .is_err());
    // A damping coefficient that makes the mode overdamped still gives a real negative eigenvalue.
    let heavy = SparseMatrix::from_triplets(2, 2, [(0, 0, 10.), (1, 1, 10.)]).unwrap();
    let solution = solver
        .solve_quadratic(&one, &heavy, &k, &none, &request, true, true)
        .unwrap();
    assert!(solution.eigenvalues.iter().all(|z| z.re < 0.));
}
