//! The C++ products of multicore-rectangular.csv and the CPU batches on a GPU.
mod common;
use chrono_gpu::{matrix::rectangular, Error};
use chrono_rs::multicore_math::Rectangular;

// Contraction and reassociation of f32 products, scaled by max(1, |exact|).
// multicore_rectangular.mjs allows the same difference on WebGPU.
const TOLERANCE: f32 = 4e-6;

#[test]
fn original_single_precision_products() {
    let Some(gpu) = common::gpu() else { return };
    let rows: Vec<Vec<f32>> = include_str!("../../tests/multicore-rectangular.csv")
        .lines()
        .filter(|line| line.starts_with("32"))
        .map(|line| line.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 14);
    // 70 records need a second workgroup with idle invocations.
    let batch = |at: usize, n: usize| -> Vec<f32> {
        (0..5)
            .flat_map(|_| &rows)
            .flat_map(|row| &row[at..at + n])
            .copied()
            .collect()
    };
    let mut peak = 0f32;
    let mut column = 21;
    for (op, (left, right)) in Rectangular::ALL
        .into_iter()
        .zip([(1, 19), (13, 1), (1, 7), (1, 13)])
    {
        let (a, b, c) = op.widths();
        let expected = batch(column, c);
        let actual = rectangular(&gpu, op, &batch(left, a), &batch(right, b)).unwrap();
        assert_eq!(actual.len(), expected.len());
        for (x, y) in actual.iter().zip(&expected) {
            let error = (x - y).abs() / y.abs().max(1.);
            assert!(error <= TOLERANCE, "{op:?}: {x} vs {y}");
            peak = peak.max(error);
        }
        column += c;
    }
    println!("largest scaled error {peak:e}");
}

#[test]
fn dyadic_products_are_exact() {
    let Some(gpu) = common::gpu() else { return };
    // The inputs of webgpu.cjs. Fused operations round these products to the
    // same values.
    let packed = |width: usize, stride: usize| -> Vec<f32> {
        (0..67 * width)
            .map(|i| ((i * stride % 23) as f32 - 11.) / 8.)
            .collect()
    };
    let (a, b, s, v) = (packed(6, 5), packed(6, 7), packed(6, 3), packed(2, 13));
    for (op, left, right) in [
        (Rectangular::MultiplyVector, &a, &v),
        (Rectangular::SymmetricMultiply, &s, &a),
        (Rectangular::TransposeProduct, &a, &b),
        (Rectangular::Conjugate, &a, &s),
    ] {
        assert_eq!(
            rectangular(&gpu, op, left, right).ok(),
            op.apply_f32(left, right)
        );
    }
}

#[test]
fn invalid_batches_are_rejected() {
    let Some(gpu) = common::gpu() else { return };
    for op in Rectangular::ALL {
        let (a, b, _) = op.widths();
        let run = |left: &[f32], right: &[f32]| rectangular(&gpu, op, left, right);
        assert_eq!(run(&[], &[]), Ok(vec![]));
        let (left, right) = (vec![1.; 2 * a], vec![1.; 2 * b]);
        for (x, y) in [
            (&left[1..], &right[..]),
            (&left[..], &right[1..]),
            (&[f32::NAN; 6][..], &right[..b]),
            (&left[..a], &[f32::INFINITY; 6][..b]),
        ] {
            assert!(matches!(run(x, y), Err(Error::InvalidInput(_))));
        }
        assert_eq!(run(&vec![3e38; a], &vec![2.; b]), Err(Error::NonFinite));
        assert!(run(&left, &right).is_ok());
    }
}
