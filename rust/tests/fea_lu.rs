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
        _ => (0..36)
            .map(|k| (1.3 * k as f64 + 0.7).sin() * 10f64.powi(k % 5 - 2))
            .collect(),
    }
}

fn check<const N: usize>(row: &[f64], worst: &mut f64) {
    let case = row[0] as usize;
    let factor: Option<LuFactor<N>> = lu_factor_with(&matrix::<N>(&input(case)), true);
    // Case 1 has a zero column: the documented default rejects it; the others factorize either way.
    assert_eq!(
        lu_factor(&matrix::<N>(&input(case))).is_some(),
        row[2] == 1. && case != 1,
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
            3 => check::<3>(&row, &mut worst),
            4 => check::<4>(&row, &mut worst),
            6 => check::<6>(&row, &mut worst),
            n => panic!("order {n}"),
        }
        rows += 1;
    }
    assert_eq!(rows, 18);
    eprintln!("largest error {worst:e}");
}
