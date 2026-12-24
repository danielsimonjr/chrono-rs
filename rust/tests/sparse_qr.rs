//! Rectangular sparse QR least squares, tested without forming normal equations.
use chrono_rs::linear::{CsrMatrix, LinearError, SparseQr};

fn near(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-11 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

#[test]
fn line_fit_reuses_factors_for_exact_and_noisy_data() {
    // Rows [1,t] for t = 0,1,2,3. The t=2 entry is split across two
    // contributions and the zero at t=0 is assembled by cancellation.
    let qr = SparseQr::from_triplets(
        4,
        2,
        [
            (2, 1, 0.5),
            (0, 1, -1.),
            (3, 1, 3.),
            (2, 0, 1.),
            (1, 1, 1.),
            (0, 0, 1.),
            (3, 0, 1.),
            (1, 0, 1.),
            (2, 1, 1.5),
            (0, 1, 1.),
        ],
    )
    .unwrap();
    assert_eq!((qr.rows(), qr.columns()), (4, 2));
    let storage = qr.stored_entries();
    for (intercept, slope, noise) in [(2., -3., 1.), (-4., 0.5, 0.), (1., 2., -0.25), (0., 0., 0.)]
    {
        // [1,-2,1,0] is orthogonal to both columns, so only the residual
        // changes when this pattern is added to a perfect line.
        let rhs = std::array::from_fn::<_, 4, _>(|i| {
            intercept + slope * i as f64 + noise * [1., -2., 1., 0.][i]
        });
        let result = qr.solve(&rhs).unwrap();
        assert_eq!(result.x.len(), 2);
        near(result.x[0], intercept);
        near(result.x[1], slope);
        near(result.residual_norm, 6_f64.sqrt() * noise.abs());
        let measured = rhs
            .iter()
            .enumerate()
            .map(|(i, b)| b - result.x[0] - result.x[1] * i as f64)
            .fold(0., f64::hypot);
        near(result.residual_norm, measured);
    }
    assert_eq!(qr.stored_entries(), storage);
}

#[test]
fn missing_diagonal_pivots_and_empty_rows_preserve_residual() {
    // No diagonal entries. Each column has a pivot in a later row.
    let qr = SparseQr::from_triplets(5, 3, [(1, 0, 2.), (2, 1, -3.), (4, 2, 0.5)]).unwrap();
    let result = qr.solve(&[3., 6., 12., -4., 2.5]).unwrap();
    assert_eq!(result.x, [3., -4., 5.]);
    near(result.residual_norm, 5.);
}

#[test]
fn resolves_independent_columns_that_are_nearly_parallel() {
    let delta = 1e-8;
    let qr = SparseQr::from_triplets(
        3,
        2,
        [
            (0, 0, 1.),
            (0, 1, 1.),
            (1, 0, 1.),
            (1, 1, 1. + delta),
            (2, 0, 1.),
            (2, 1, 1. - delta),
        ],
    )
    .unwrap();
    let result = qr.solve(&[1., 1. - delta, 1. + delta]).unwrap();
    assert!((result.x[0] - 2.).abs() < 1e-7);
    assert!((result.x[1] + 1.).abs() < 1e-7);
    near(result.residual_norm, 0.);
}

#[test]
fn exact_rank_loss_including_duplicate_cancellation_is_reported() {
    for entries in [
        vec![
            (0, 0, 1.),
            (0, 1, 2.),
            (1, 0, 3.),
            (1, 1, 6.),
            (2, 0, -1.),
            (2, 1, -2.),
        ],
        vec![(0, 1, 2.), (1, 1, 3.)],
        vec![(0, 0, 1.), (1, 1, -3.), (1, 1, 3.)],
        vec![],
    ] {
        assert!(matches!(
            SparseQr::from_triplets(3, 2, entries),
            Err(LinearError::RankDeficient)
        ));
    }
}

#[test]
fn dimensions_triplets_and_rhs_are_validated() {
    for (m, n) in [(0, 0), (1, 0), (0, 1), (2, 3)] {
        assert!(matches!(
            SparseQr::from_triplets(m, n, []),
            Err(LinearError::InvalidInput)
        ));
    }
    for entry in [
        (2, 0, 1.),
        (0, 1, 1.),
        (0, 0, f64::NAN),
        (1, 0, f64::INFINITY),
    ] {
        assert!(matches!(
            SparseQr::from_triplets(2, 1, [entry]),
            Err(LinearError::InvalidEntry)
        ));
    }
    let qr = SparseQr::from_triplets(2, 1, [(0, 0, 3.), (1, 0, 4.)]).unwrap();
    for rhs in [
        &[1.][..],
        &[1., 2., 3.],
        &[f64::NAN, 0.],
        &[0., f64::INFINITY],
    ] {
        assert!(matches!(qr.solve(rhs), Err(LinearError::InvalidInput)));
    }
    near(qr.solve(&[6., 8.]).unwrap().x[0], 2.);
}

#[test]
fn budget_includes_givens_rotations_and_fill_in_r() {
    let entries = [(0, 0, 1.), (1, 1, 1.), (2, 0, 1.), (2, 1, 1.)];
    // One rotation per entry below the diagonal, plus three nonzeros
    // in R after the first rotation creates the missing upper entry.
    for budget in [3, 4] {
        assert!(matches!(
            SparseQr::from_triplets_with_limit(3, 2, entries, budget),
            Err(LinearError::StorageLimit)
        ));
    }
    let qr = SparseQr::from_triplets_with_limit(3, 2, entries, 5).unwrap();
    assert_eq!(qr.stored_entries(), 5);
    let result = qr.solve(&[2., 3., 5.]).unwrap();
    near(result.x[0], 2.);
    near(result.x[1], 3.);
    near(result.residual_norm, 0.);
}

#[test]
fn tall_block_diagonal_system_has_linear_factor_storage() {
    // [3I;4I] requires a diagonal R and one rotation per column. The
    // equivalent dense matrix would require 6.4 GB before factorization.
    const N: usize = 20_000;
    let entries = (0..N).flat_map(|i| [(i, i, 3.), (i + N, i, 4.)]);
    let qr = SparseQr::from_triplets_with_limit(2 * N, N, entries, 2 * N).unwrap();
    assert_eq!(qr.stored_entries(), 2 * N);
    let x: Vec<_> = (0..N).map(|i| (i % 17) as f64 - 8.).collect();
    // Every column sees residual [4,-3], orthogonal to [3,4].
    let rhs: Vec<_> = x
        .iter()
        .map(|v| 3. * v + 4.)
        .chain(x.iter().map(|v| 4. * v - 3.))
        .collect();
    let result = qr.solve(&rhs).unwrap();
    assert_eq!(result.x.len(), N);
    for (actual, expected) in result.x.into_iter().zip(x) {
        near(actual, expected);
    }
    near(result.residual_norm, 5. * (N as f64).sqrt());
}

#[test]
fn square_csr_with_nonsymmetric_sparsity_uses_the_same_solver() {
    let qr = CsrMatrix::from_triplets(
        3,
        [
            (0, 1, 2.),
            (0, 2, 1.),
            (1, 0, 4.),
            (1, 1, 1.),
            (2, 0, 1.),
            (2, 2, -3.),
        ],
    )
    .unwrap()
    .factor_qr()
    .unwrap();
    assert_eq!((qr.rows(), qr.columns()), (3, 3));
    let result = qr.solve(&[-1., 2., -8.]).unwrap();
    for (value, expected) in result.x.into_iter().zip([1., -2., 3.]) {
        near(value, expected);
    }
    near(result.residual_norm, 0.);
}
