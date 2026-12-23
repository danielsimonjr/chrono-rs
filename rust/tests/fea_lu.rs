//! Replay LU_factor and LU_solve of ChUtilsFEA.h from fea-lu.csv (src/tests/rust/fea-lu.sh).
use chrono_rs::fea::lu::{lu_factor, lu_factor_with, LuFactor};

/// The same operations in the same order as the C++ loops: bitwise equal.
const TOLERANCE: f64 = 0.;

fn matrix<const N: usize>(values: &[f64]) -> [[f64; N]; N] {
    std::array::from_fn(|i| std::array::from_fn(|j| values[N * i + j]))
}

/// The input matrices of the generator, by case.
fn input(case: usize) -> Vec<f64> {
    match case {
        0 => vec![0., 2., 1., 1., 1., 0., 3., 0., 1.],
        1 => vec![1., 0., 2., 1., 0., 3., -1., 0., 1.],
        2 => vec![1., 2., 3., 0., 0., 0., 4., 5., 6.],
        3 => vec![
            10., 1., -2., 0.5, 1., 12., 3., -1., -2., 3., 15., 2., 0.5, -1., 2., 9.,
        ],
        4 => vec![
            1e-8, 3., -2., 1., 2e3, -1., 0.5, 4., -0.25, 7., 1e-3, -6., 5., 5., 5., 5.0000001,
        ],
        5 => (0..36)
            .map(|k| (1.3 * k as f64 + 0.7).sin() * 10f64.powi(k % 5 - 2))
            .collect(),
        6 => vec![1., 1., 1., 1. + 1e-16],
        7 => vec![1., 1., 1., 1. + 1e-12],
        _ => vec![1e10, 2e10, -1e10, 3e-10, 1e-10, 2e-10, 1., 0., 4.],
    }
}

fn check<const N: usize>(row: &[f64], worst: &mut f64) {
    let case = row[0] as usize;
    let factor: Option<LuFactor<N>> = lu_factor_with(&matrix::<N>(&input(case)), true);
    // Case 1 has a zero column and the second pivot of case 6 cancels to exactly zero: the documented default
    // rejects both; the others factorize either way.
    assert_eq!(
        lu_factor(&matrix::<N>(&input(case))).is_some(),
        row[2] == 1. && case != 1 && case != 6,
        "case {case}"
    );
    assert_eq!(factor.is_some(), row[2] == 1., "case {case}");
    let Some(f) = factor else {
        assert_eq!(row.len(), 4);
        return;
    };
    let rhs: [f64; N] = std::array::from_fn(|i| row[4 + N * N + N + i]);
    let x = f.solve(&rhs).unwrap();
    let mut actual = vec![f64::from(u8::from(f.pivoting))];
    actual.extend(f.lu.iter().flatten());
    actual.extend(f.pivots.iter().map(|&p| p as f64));
    actual.extend(rhs);
    actual.extend(x);
    for (k, (x, e)) in actual.iter().zip(&row[3..]).enumerate() {
        let error = (x - e).abs();
        *worst = worst.max(error);
        assert!(
            error <= TOLERANCE,
            "case {case} column {}: {x} vs {e}",
            k + 3
        );
    }
    assert_eq!(actual.len(), row.len() - 3);
}

#[test]
fn replays_compiled_lu() {
    let mut worst = 0f64;
    let mut rows = 0;
    for line in include_str!("fea-lu.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        match row[1] as usize {
            2 => check::<2>(&row, &mut worst),
            3 => check::<3>(&row, &mut worst),
            4 => check::<4>(&row, &mut worst),
            6 => check::<6>(&row, &mut worst),
            n => panic!("order {n}"),
        }
        rows += 1;
    }
    assert_eq!(rows, 26);
    eprintln!("largest error {worst:e}");
}

#[test]
fn solves_almost_singular_and_badly_scaled_matrices() {
    // A pivot of 1e-12 stays: the default accepts the matrix and solves it as compiled.
    let near = lu_factor(&[[1., 1.], [1., 1. + 1e-12]]).unwrap();
    let x = near.solve(&[2., 2. + 1e-12]).unwrap();
    assert!((x[0] - 1.).abs() < 1e-3 && (x[1] - 1.).abs() < 1e-3);
    // Rows scaled by 1e10 and 1e-10: the implicit row scaling keeps the relative residual of each row at rounding level.
    let a = [[1e10, 2e10, -1e10], [3e-10, 1e-10, 2e-10], [1., 0., 4.]];
    let f = lu_factor(&a).unwrap();
    let b = [3., 2., 4.];
    let x = f.solve(&b).unwrap();
    for (row, b) in a.iter().zip(b) {
        let scale: f64 = row.iter().zip(&x).map(|(p, q)| (p * q).abs()).sum();
        let r: f64 = row.iter().zip(&x).map(|(p, q)| p * q).sum();
        assert!((r - b).abs() <= 1e-14 * scale, "{r} vs {b}");
    }
    // An exact zero pivot after cancellation: rejected by default, 1e-20 with the compiled quirk.
    let singular = [[1., 1.], [1., 1. + 1e-16]];
    assert!(lu_factor(&singular).is_none());
    let q = lu_factor_with(&singular, true).unwrap();
    assert_eq!(q.lu[1][1], 1e-20);
    assert_eq!(q.solve(&[1., 0.]).unwrap(), [-1e20, 1e20]);
}
