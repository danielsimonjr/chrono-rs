//! Scalar and AVX Mat33 reference results from multicore-matrix.sh.
use chrono_rs::multicore_math::Operation;

fn samples() -> Vec<Vec<f64>> {
    let rows: Vec<Vec<_>> = include_str!("multicore-matrix.csv")
        .lines()
        .map(|line| line.split(',').map(|x| x.parse::<f64>().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 13);
    assert!(rows.iter().all(|r| r.len() == 187));
    rows
}

#[test]
fn original_chrono_products_norms_and_inverses() {
    use Operation::*;
    let rows = samples();
    let packed = |start: usize, width: usize| -> Vec<f64> {
        rows.iter()
            .flat_map(|row| row[start..start + width].iter().copied())
            .collect()
    };
    let mut col = 25;
    for op in Operation::ALL {
        if matches!(op, Svd | Polar) {
            continue; // Separate multicore-svd.csv fixture.
        }
        let (a, b, c) = op.widths();
        let (x, y) = match op {
            MultiplyVector => (0, 18),
            OuterProduct => (18, 21),
            SkewSymmetric | SkewSymmetricAlt => (18, 0),
            Scale => (0, 24),
            DiagonalMultiply => (18, 0),
            _ => (0, 9),
        };
        let (left, right) = (packed(x, a), packed(y, b));
        let result = op.apply(&left, &right).unwrap();
        assert_eq!(result.len(), c * rows.len());
        for (i, (actual, expected)) in result.iter().zip(packed(col, c)).enumerate() {
            let error = (actual - expected).abs();
            assert!(
                error <= 1e-13 * expected.abs().max(1.),
                "{op:?} at {i}: {actual} vs {expected}"
            );
        }
        assert!(op.apply(&[], &[]).unwrap().is_empty());
        assert!(op.apply(&left[1..], &right).is_none());
        assert!(op.apply(&left, &[0.]).is_none());
        col += c;
    }
    assert_eq!(col, 187);
}

#[test]
fn odd_large_batches_match_serial_including_tail() {
    let rows = samples();
    let packed = |start: usize, width: usize| -> Vec<f64> {
        rows.iter()
            .cycle()
            .take(8195)
            .flat_map(|row| row[start..start + width].iter().copied())
            .collect()
    };
    let a = packed(0, 9);
    for op in [
        Operation::Multiply,
        Operation::TransposeMultiply,
        Operation::MultiplyTranspose,
        Operation::MultiplyVector,
        Operation::NormalEquations,
        Operation::DoubleDot,
        Operation::Scale,
    ] {
        let b = packed(9, op.widths().1);
        let result = op.apply(&a, &b).unwrap();
        assert_eq!(result, op.apply_serial(&a, &b).unwrap());
        assert_eq!(result.len(), 8195 * op.widths().2);
    }
}

#[test]
fn singular_and_reversed_determinant_convention_and_finite_checks() {
    let reversed = [-1., 0., 0., 0., 1., 0., 0., 0., 1.];
    for op in [Operation::Inverse, Operation::InverseTranspose] {
        assert_eq!(op.apply(&reversed, &[]).unwrap(), [0.; 9]);
        assert_eq!(op.apply(&[0.; 9], &[]).unwrap(), [0.; 9]);
        assert!(op.apply(&[f64::MAX; 9], &[]).is_none());
    }
    assert!(Operation::LargestColumnNormalized
        .apply(&[0.; 9], &[])
        .is_none());
    assert!(Operation::MultiplyVector
        .apply(&reversed, &[f64::NAN; 3])
        .is_none());
    assert!(Operation::Scale.apply(&[f64::MAX; 9], &[2.]).is_none());
}
