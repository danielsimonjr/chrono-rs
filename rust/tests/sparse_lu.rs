//! Native sparse LU tests using independently constructed right-hand sides.
use chrono_rs::linear::{CsrMatrix, LinearError};

fn near(actual: &[f64], expected: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (i, (x, y)) in actual.iter().zip(expected).enumerate() {
        assert!(
            (x - y).abs() < 1e-11 * y.abs().max(1.),
            "entry {i}: {x} vs {y}"
        );
    }
}

#[test]
fn repeated_normal_and_transpose_solves_after_two_pivot_swaps() {
    // Moving row 1 to the top, then row 2 to the middle, gives a cyclic
    // permutation. The second pivot also moves a previously computed L entry.
    let matrix = CsrMatrix::from_triplets(
        3,
        [
            (0, 2, 2.),
            (1, 0, 5.),
            (1, 1, 1.),
            (1, 2, 3.),
            (2, 0, 1.),
            (2, 1, 4.),
        ],
    )
    .unwrap();
    let lu = matrix.factor_lu().unwrap();
    for x @ [a, b, c] in [[1., -2., 3.], [0.; 3], [4., 0., -5.], [0.25, 3., 11.]] {
        let rhs = [2. * c, 5. * a + b + 3. * c, a + 4. * b];
        let transposed = [5. * b + c, b + 4. * c, 2. * a + 3. * b];
        near(&lu.solve(&rhs).unwrap(), &x);
        near(&lu.solve_transpose(&transposed).unwrap(), &x);
    }
}

#[test]
fn tiny_nonzero_leading_pivot_does_not_destroy_accuracy() {
    // Unpivoted elimination loses the unit term in the second row.
    let matrix =
        CsrMatrix::from_triplets(2, [(0, 0, 1e-25), (0, 1, 1.), (1, 0, 1.), (1, 1, 1.)]).unwrap();
    let lu = matrix.factor_lu().unwrap();
    near(&lu.solve(&[1., 2.]).unwrap(), &[1., 1.]);
}

#[test]
fn arrowhead_fill_counts_both_factors_and_respects_budget() {
    // The first elimination fills every off-diagonal of the trailing block.
    let entries = [
        (0, 0, 8.),
        (0, 1, 1.),
        (0, 2, 1.),
        (0, 3, 1.),
        (1, 0, 1.),
        (1, 1, 4.),
        (2, 0, 2.),
        (2, 2, 5.),
        (3, 0, 3.),
        (3, 3, 6.),
    ];
    let matrix = CsrMatrix::from_triplets(4, entries).unwrap();
    for budget in [entries.len() - 1, entries.len(), 15] {
        assert!(matches!(
            matrix.factor_lu_with_limit(budget),
            Err(LinearError::StorageLimit)
        ));
    }
    let lu = matrix.factor_lu_with_limit(16).unwrap();
    assert_eq!(lu.stored_entries(), 16);
    let x = [1., 2., 3., 4.];
    near(&lu.solve(&[17., 9., 17., 27.]).unwrap(), &x);
    near(&lu.solve_transpose(&[28., 9., 16., 25.]).unwrap(), &x);
    assert_eq!(lu.stored_entries(), 16);
}

#[test]
fn invalid_inputs_and_singular_systems_are_distinguished() {
    let empty = CsrMatrix::from_triplets(0, []).unwrap();
    assert!(matches!(empty.factor_lu(), Err(LinearError::InvalidInput)));
    // A structural zero column and a dependent row after elimination.
    for singular in [
        CsrMatrix::from_triplets(2, [(0, 1, 1.), (1, 1, -1.)]).unwrap(),
        CsrMatrix::from_triplets(2, [(0, 0, 1.), (0, 1, 3.), (1, 0, 2.), (1, 1, 6.)]).unwrap(),
    ] {
        assert!(matches!(
            singular.factor_lu(),
            Err(LinearError::NumericalBreakdown)
        ));
    }
    let diagonal = CsrMatrix::from_triplets(2, [(0, 0, -2.), (1, 1, 0.5)]).unwrap();
    let lu = diagonal.factor_lu_with_limit(2).unwrap();
    assert_eq!(lu.stored_entries(), 2);
    for rhs in [
        &[1.][..],
        &[1., 2., 3.],
        &[f64::NAN, 0.],
        &[0., f64::INFINITY],
    ] {
        assert!(matches!(lu.solve(rhs), Err(LinearError::InvalidInput)));
        assert!(matches!(
            lu.solve_transpose(rhs),
            Err(LinearError::InvalidInput)
        ));
    }
    // Errors must not invalidate factors retained by the caller.
    near(&lu.solve(&[6., 1.]).unwrap(), &[-3., 2.]);
}

#[test]
fn large_tridiagonal_operator_needs_only_linear_storage() {
    // A dense f64 matrix of this order would require 3.2 GB.
    const N: usize = 20_000;
    let mut entries = Vec::with_capacity(3 * N - 2);
    let x: Vec<_> = (0..N).map(|i| (i % 9) as f64 - 4.).collect();
    let mut rhs = Vec::with_capacity(N);
    let mut transposed = Vec::with_capacity(N);
    for i in 0..N {
        entries.push((i, i, 4.));
        if i + 1 < N {
            entries.push((i, i + 1, 0.5));
            entries.push((i + 1, i, -1.));
        }
        let left = if i == 0 { 0. } else { x[i - 1] };
        let right = x.get(i + 1).copied().unwrap_or_default();
        rhs.push(4. * x[i] - left + 0.5 * right);
        transposed.push(4. * x[i] + 0.5 * left - right);
    }
    let matrix = CsrMatrix::from_triplets(N, entries).unwrap();
    let lu = matrix.factor_lu_with_limit(3 * N - 2).unwrap();
    assert_eq!(lu.stored_entries(), 3 * N - 2);
    near(&lu.solve(&rhs).unwrap(), &x);
    near(&lu.solve_transpose(&transposed).unwrap(), &x);
}
