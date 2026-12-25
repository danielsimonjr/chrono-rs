//! Nonsymmetric sparse solves checked against a manufactured solution.
use chrono_rs::linear::{
    CsrMatrix,
    KrylovMethod::{Bicgstab, Gmres},
    KrylovOptions, LinearError,
};

const N: usize = 24;
const EXACT: [f64; N] = [
    1., -2., 3., 4., 0., 2., -1., 3., -2., 1., 4., 0., 2., 3., 1., -2., 4., 1., 3., -2., 0., 2.,
    -1., 4.,
];

// Unequal off-diagonal entries model a directional coupling.
fn operator(scale: f64) -> CsrMatrix {
    let mut entries = Vec::new();
    for i in 0..N {
        entries.push((i, i, (4. + (i % 3) as f64) * scale));
        if i + 1 < N {
            entries.push((i, i + 1, 0.5 * scale));
            entries.push((i + 1, i, -1.25 * scale));
        }
    }
    CsrMatrix::from_triplets(N, entries).unwrap()
}

// Independent stencil and stable Euclidean norms: squaring the components
// directly would overflow or underflow in the scaling tests.
fn apply(x: &[f64]) -> [f64; N] {
    std::array::from_fn(|i| {
        let left = if i == 0 { 0. } else { x[i - 1] };
        let right = x.get(i + 1).copied().unwrap_or_default();
        -1.25 * left + (4. + (i % 3) as f64) * x[i] + 0.5 * right
    })
}

fn norm(values: impl IntoIterator<Item = f64>) -> f64 {
    values.into_iter().fold(0., f64::hypot)
}

fn check_solution(matrix_scale: f64, solution_scale: f64, options: KrylovOptions) -> usize {
    let a = operator(matrix_scale);
    let rhs = apply(&EXACT).map(|v| v * matrix_scale * solution_scale);
    let tolerance = options.tolerance;
    let limit = options.max_iterations;
    let result = a.solve_krylov(&rhs, None, options).unwrap();
    assert_eq!(result.x.len(), N);
    assert!((1..=limit).contains(&result.iterations));
    let error = norm(
        result
            .x
            .iter()
            .zip(EXACT)
            .map(|(x, e)| x / solution_scale - e),
    );
    assert!(
        error < 5. * tolerance * norm(EXACT),
        "solution error {error}"
    );
    let residual = norm(
        apply(&result.x)
            .into_iter()
            .zip(rhs)
            .map(|(value, b)| value * matrix_scale - b),
    ) / norm(rhs);
    assert!(
        residual <= tolerance + 1e-14,
        "relative residual {residual}"
    );
    assert!(result.relative_residual >= 0. && result.relative_residual <= tolerance);
    assert!(
        (residual - result.relative_residual).abs() < 1e-14,
        "reported {}, measured {residual}",
        result.relative_residual
    );
    // The absolute residual ||b - A x|| of GetResidual (SphLinearSolver.h:67).
    let absolute = residual * norm(rhs);
    assert!(
        (result.residual - absolute).abs() <= 1e-14 * norm(rhs),
        "reported absolute {}, measured {absolute}",
        result.residual
    );
    result.iterations
}

#[test]
fn both_methods_recover_nonsymmetric_solution_with_and_without_preconditioning() {
    for precondition in [false, true] {
        for method in [Gmres { restart: 30 }, Bicgstab] {
            check_solution(
                1.,
                1.,
                KrylovOptions {
                    method,
                    precondition,
                    ..Default::default()
                },
            );
        }
    }
}

#[test]
fn gmres_restarts_and_counts_iterations_across_cycles() {
    let iterations = check_solution(
        1.,
        1.,
        KrylovOptions {
            method: Gmres { restart: 2 },
            ..Default::default()
        },
    );
    assert!(iterations > 2);
    let options = KrylovOptions {
        method: Gmres { restart: 2 },
        max_iterations: 3,
        ..Default::default()
    };
    assert!(matches!(
        operator(1.).solve_krylov(&apply(&EXACT), None, options),
        Err(LinearError::NoConvergence)
    ));
}

#[test]
fn exact_initial_state_and_zero_rhs_take_no_iterations() {
    let a = operator(1.);
    for method in [Gmres { restart: 3 }, Bicgstab] {
        let options = KrylovOptions {
            method,
            ..Default::default()
        };
        let exact = a
            .solve_krylov(&apply(&EXACT), Some(&EXACT), options)
            .unwrap();
        assert_eq!(exact.iterations, 0);
        assert_eq!(exact.x, EXACT);
        assert_eq!(exact.relative_residual, 0.);
        assert_eq!(exact.residual, 0.);
        let zero = a.solve_krylov(&[0.; N], Some(&EXACT), options).unwrap();
        assert_eq!(zero.iterations, 0);
        assert_eq!(zero.x, [0.; N]);
        assert_eq!(zero.relative_residual, 0.);
    }
}

#[test]
fn nonzero_guess_is_corrected_in_one_iteration_along_an_eigenvector() {
    // The initial error is confined to the first column. Starting from
    // zero requires more than one iteration for this right-hand side.
    let a = CsrMatrix::from_triplets(
        3,
        [(0, 0, 2.), (0, 1, 1.), (1, 1, 3.), (1, 2, 2.), (2, 2, 4.)],
    )
    .unwrap();
    let rhs = [4., 12., 12.];
    for method in [Gmres { restart: 1 }, Bicgstab] {
        let options = KrylovOptions {
            method,
            precondition: false,
            max_iterations: 1,
            ..Default::default()
        };
        assert!(matches!(
            a.solve_krylov(&rhs, None, options),
            Err(LinearError::NoConvergence)
        ));
        let result = a.solve_krylov(&rhs, Some(&[0., 2., 3.]), options).unwrap();
        assert_eq!(result.iterations, 1);
        assert_eq!(result.x, [1., 2., 3.]);
    }
}

#[test]
fn relative_accuracy_survives_extreme_rhs_scales() {
    for scale in [1e-180, 1e180] {
        for method in [Gmres { restart: 5 }, Bicgstab] {
            check_solution(
                1.,
                scale,
                KrylovOptions {
                    method,
                    ..Default::default()
                },
            );
        }
    }
}

#[test]
fn diagonal_preconditioning_handles_uniform_operator_rescaling() {
    for scale in [1e-180, 1e180] {
        for method in [Gmres { restart: 5 }, Bicgstab] {
            check_solution(
                scale,
                1.,
                KrylovOptions {
                    method,
                    ..Default::default()
                },
            );
        }
    }
}

#[test]
fn bad_dimensions_nonfinite_vectors_and_invalid_options_are_rejected() {
    let a = operator(1.);
    let rhs = apply(&EXACT);
    let defaults = KrylovOptions::default();
    let invalid = |b: &[f64], guess: Option<&[f64]>, options| {
        assert!(matches!(
            a.solve_krylov(b, guess, options),
            Err(LinearError::InvalidInput)
        ));
    };
    invalid(&rhs[..N - 1], None, defaults);
    invalid(&rhs, Some(&[]), defaults);
    invalid(&[f64::INFINITY; N], None, defaults);
    invalid(&rhs, Some(&[f64::NAN; N]), defaults);
    invalid(
        &rhs,
        None,
        KrylovOptions {
            method: Gmres { restart: 0 },
            ..defaults
        },
    );
    invalid(
        &rhs,
        None,
        KrylovOptions {
            max_iterations: 0,
            ..defaults
        },
    );
    for tolerance in [0., -1., f64::NAN, f64::INFINITY] {
        invalid(
            &rhs,
            None,
            KrylovOptions {
                tolerance,
                ..defaults
            },
        );
    }
}

#[test]
fn inconsistent_zero_operator_does_not_report_convergence() {
    let a = CsrMatrix::from_triplets(2, []).unwrap();
    for method in [Gmres { restart: 2 }, Bicgstab] {
        let options = KrylovOptions {
            method,
            precondition: false,
            ..Default::default()
        };
        assert!(matches!(
            a.solve_krylov(&[1., 2.], None, options),
            Err(LinearError::NumericalBreakdown)
        ));
    }
}

#[test]
fn diagonal_preconditioning_resolves_mixed_sign_pivots_in_one_iteration() {
    let a = CsrMatrix::from_triplets(3, [(0, 0, -0.125), (1, 1, 2.), (2, 2, 4096.)]).unwrap();
    let rhs = [-0.125, 4., -12288.];
    for method in [Gmres { restart: 1 }, Bicgstab] {
        let options = KrylovOptions {
            method,
            max_iterations: 1,
            ..Default::default()
        };
        let result = a.solve_krylov(&rhs, None, options).unwrap();
        assert_eq!(result.iterations, 1);
        for (value, expected) in result.x.iter().zip([1., 2., -3.]) {
            assert!((value - expected).abs() < 1e-12);
        }
        let unscaled = KrylovOptions {
            precondition: false,
            ..options
        };
        assert!(matches!(
            a.solve_krylov(&rhs, None, unscaled),
            Err(LinearError::NoConvergence)
        ));
    }
}

/// `SetAbsRes` of SphLinearSolver (SphLinearSolver.h:79): the solve stops once `||b - A x||`
/// is below the absolute tolerance even when the relative one is far from met
/// (`nrmr < rel_res * nrmr0 || nrmr < abs_res`, SphLinearSolverBiCGStab.cpp:297). The default 0
/// leaves only the relative test.
#[test]
fn an_absolute_tolerance_stops_the_solve_early() {
    let a = operator(1.);
    let rhs = apply(&EXACT);
    let b = norm(rhs);
    for method in [Gmres { restart: 30 }, Bicgstab] {
        let strict = KrylovOptions {
            method,
            tolerance: 1e-14,
            ..Default::default()
        };
        assert_eq!(strict.absolute_tolerance, 0.);
        let full = a.solve_krylov(&rhs, None, strict).unwrap();
        let loose = KrylovOptions {
            absolute_tolerance: 1e-3 * b,
            ..strict
        };
        let early = a.solve_krylov(&rhs, None, loose).unwrap();
        assert!(early.residual <= 1e-3 * b, "{} {b}", early.residual);
        assert!(early.relative_residual > 1e-14);
        assert!(
            early.iterations < full.iterations,
            "{} {}",
            early.iterations,
            full.iterations
        );
        // A negative or non-finite absolute tolerance is refused.
        for bad in [-1., f64::NAN, f64::INFINITY] {
            let options = KrylovOptions {
                absolute_tolerance: bad,
                ..strict
            };
            assert!(matches!(
                a.solve_krylov(&rhs, None, options),
                Err(LinearError::InvalidInput)
            ));
        }
    }
}

/// `Iterations=%d\t ||b-A*x||=%.4e\n` of SphLinearSolverBiCGStab.cpp:347, here with the values of printf.
#[test]
fn verbose_line_has_the_printf_format() {
    let line = |iterations, residual| {
        chrono_rs::linear::KrylovSolution {
            x: Vec::new(),
            iterations,
            relative_residual: 0.,
            residual,
        }
        .verbose_line()
    };
    assert_eq!(
        line(12, 0.000123456),
        "Iterations=12\t ||b-A*x||=1.2346e-04\n"
    );
    assert_eq!(line(0, 0.), "Iterations=0\t ||b-A*x||=0.0000e+00\n");
    assert_eq!(line(7, 2.5e100), "Iterations=7\t ||b-A*x||=2.5000e+100\n");
}
