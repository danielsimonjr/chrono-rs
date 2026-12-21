//! ChFunction motion laws from src/tests/rust/core-scalar.sh.
use chrono_rs::functions::{self as f, Interpolator};

const POLY: [f64; 7] = [2., -3., 1.5, 0.2, 0., -0.0625, 0.03125];
const CANCELLATION: [f64; 4] = [0., 0., 1e12, 1.];

#[test]
fn values_and_derivatives_match_chrono_and_analytic_polynomial_jerk() {
    let points = vec![(0.5, -3.), (-1.5, 1.), (2., 1.5), (-0.25, 2.5)];
    let tables = [
        Interpolator::new(points.clone(), false).unwrap(),
        Interpolator::new(points, true).unwrap(),
        Interpolator::new(vec![], false).unwrap(),
        Interpolator::new(vec![(0.25, -3.75)], true).unwrap(),
        Interpolator::new(vec![(1e11 - 1., 0.), (1e11, 3.), (1e11 + 1., 1.)], false).unwrap(),
    ];
    let mut counts = [0; 14];
    for line in include_str!("core-scalar.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), 6);
        let id = row[0] as usize;
        let x = row[1];
        counts[id] += 1;
        let actual = match id {
            0 => f::constant(-3.25),
            1 => f::ramp(x, 1.125, -2.25),
            2 => f::sine(x, -1.5, 1.75, 0.375, -0.25),
            3 => f::polynomial(x, &POLY),
            4 => f::polynomial(x, &CANCELLATION),
            5 => f::poly23(x, -1.75, -0.5, 1.25),
            6 => f::poly345(x, 2.75, 1.75),
            7 => f::cycloidal(x, -1.25, 1.75),
            8 => f::sine_step(x, -0.5, 2.25, 1.25, -0.875),
            _ => tables[id - 9].sample(x),
        };
        let mut expected = [row[2], row[3], row[4], row[5]];
        if matches!(id, 3 | 4) {
            let coefficients: &[f64] = if id == 3 { &POLY } else { &CANCELLATION };
            let chrono = f::chrono_polynomial(x, coefficients);
            for i in 0..4 {
                let tolerance = if i == 3 && id == 3 { 1e-8 } else { 5e-13 };
                assert!(
                    (chrono[i] - expected[i]).abs()
                        < tolerance + 8. * f64::EPSILON * expected[i].abs()
                );
            }
        }
        // ChFunctionPoly inherits a finite difference of GetDer2. The Rust
        // polynomial differentiates Horner's recurrence analytically.
        if id == 3 {
            expected[3] = 1.2 + 3.75 * x * x * (x - 1.);
            assert!((row[5] - expected[3]).abs() < 1e-8);
        } else if id == 4 {
            // All three stencil ordinates round to the same double.
            assert_eq!(row[5], 0.);
            assert_eq!(f::forward_derivative(|t| 2e12 + 6. * t, x), row[5]);
            expected[3] = 6.;
        }
        for (i, (&a, b)) in actual.iter().zip(expected).enumerate() {
            assert!(
                (a - b).abs() < 5e-13 + 8. * f64::EPSILON * b.abs(),
                "{line}: order {i}, {a} vs {b}"
            );
        }
    }
    assert_eq!(counts, [8, 8, 8, 8, 8, 12, 12, 12, 12, 25, 25, 3, 3, 5]);
}

#[test]
fn invalid_scalar_inputs() {
    for sample in [
        f::constant(f64::NAN),
        f::ramp(f64::INFINITY, 2., 3.),
        f::sine(0., 1., 1., 0., f64::NEG_INFINITY),
        f::polynomial(1., &[]),
        f::polynomial(1., &[0., f64::NAN]),
        f::poly23(0., 1., 2., 2.),
        f::poly345(0., 1., -1.),
        f::cycloidal(0., 1., 0.),
        f::sine_step(0., 2., 1., 0., 1.),
        Interpolator::new(vec![(0., 2.)], true)
            .unwrap()
            .sample(f64::NAN),
    ] {
        assert!(sample.into_iter().all(f64::is_nan));
    }
    assert!(Interpolator::new(vec![(1., 2.), (0., 3.), (1., -1.)], false).is_none());
    assert!(Interpolator::new(vec![(0., f64::INFINITY)], true).is_none());
}
