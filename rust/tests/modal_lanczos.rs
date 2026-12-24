//! Replay of `ChGeneralizedEigenSolverLanczos::SolveUndamped` on 17 requests with the same systems as the
//! Krylov-Schur replay and the declared tolerances of [modal_support::replay_undamped]. The Lanczos
//! method replaces Spectra's implicitly restarted iteration, so only converged quantities are compared.
use chrono_rs::modal_eigen::{LanczosSolver, ModalError, ModeRequest, SparseMatrix, C64};

#[path = "common/modal.rs"]
mod modal_support;

#[test]
fn chrono_modes_converged_quantities() {
    let (value, vector) = modal_support::replay_undamped(
        include_str!("modal-lanczos.csv"),
        17,
        &|tolerance, m, k, cq, requests, scale, positions_only| {
            LanczosSolver {
                tolerance,
                max_iterations: 500,
            }
            .solve_undamped(m, k, cq, requests, scale, positions_only)
        },
    );
    eprintln!(
        "worst eigenvalue difference {value:.3e} of its bound, worst subspace difference {vector:.3e} of its bound"
    );
}

#[test]
fn invalid_requests_are_rejected() {
    let one = SparseMatrix::from_triplets(2, 2, [(0, 0, 1.), (1, 1, 1.)]).unwrap();
    let k = SparseMatrix::from_triplets(2, 2, [(0, 0, 2.), (0, 1, -1.), (1, 0, -1.), (1, 1, 2.)])
        .unwrap();
    let none = SparseMatrix::from_triplets(0, 2, []).unwrap();
    let solver = LanczosSolver::default();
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
    let bad = LanczosSolver {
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

#[test]
fn natural_frequency_is_the_root_of_the_eigenvalue() {
    let tau = std::f64::consts::TAU;
    let f = LanczosSolver::natural_frequencies(&[C64::real(-tau * tau), C64::ZERO, C64::real(-4.)]);
    assert!((f[0] - 1.).abs() < 1e-15 && f[1] == 0. && (f[2] - 2. / tau).abs() < 1e-15);
}
