//! Replay of `ChGeneralizedEigenSolverKrylovSchur::SolveUndamped` on 17 requests, with the
//! declared tolerances of [modal_support::replay_undamped]: iterates differ from Chrono's, so only
//! converged quantities are compared (eigenvalues, the span of each cluster of eigenvectors and the
//! residuals of the equations). The copies of a repeated eigenvalue reach only 6e-8 in Chrono's
//! residual, which the declared span bound includes.
use chrono_rs::modal_eigen::{KrylovSchurSolver, ModalError, ModeRequest, SparseMatrix};

#[path = "common/modal.rs"]
mod modal_support;

#[test]
fn chrono_modes_converged_quantities() {
    let (value, vector) = modal_support::replay_undamped(
        include_str!("modal-krylov.csv"),
        17,
        &|tolerance, m, k, cq, requests, scale, positions_only| {
            KrylovSchurSolver {
                tolerance,
                max_iterations: 500,
            }
            .solve_undamped(m, k, cq, requests, scale, positions_only)
        },
    );
    eprintln!(
        "worst eigenvalue difference {value:.3e} tol, worst subspace difference {vector:.3e} tol"
    );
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
