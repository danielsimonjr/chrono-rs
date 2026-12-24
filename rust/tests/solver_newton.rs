//! Replays solver-newton.sh: ChNonlinearSolver on polynomial systems. Tolerance 1e-12 relative to the larger of 1 and the
//! reference, also for the iterates of a difference Jacobian: a rounding error of 1e-15 in the residuals would be divided by
//! the step of 1e-7, but the corrections solve as Eigen's colPivHouseholderQr, so the iterates agree to the last digit.
use chrono_rs::linear::LinearError;
use chrono_rs::solver::{
    newton_raphson, numerical_jacobian, NewtonIteration, NewtonRequest, NewtonSettings,
};

type Function<'a> = dyn FnMut(&[f64]) -> Vec<f64> + 'a;

const SIZES: [usize; 3] = [2, 3, 6];

fn residuals(p: usize, x: &[f64]) -> Vec<f64> {
    match p {
        0 => vec![x[0] * x[0] + x[1] * x[1] - 4., x[0] * x[1] - 1.],
        1 => vec![
            x[0] * x[0] * x[0] + x[1] - 3.,
            x[1] * x[1] * x[1] + x[2] - 5.,
            x[2] * x[2] * x[2] + x[0] - 7. + 0.5 * x[0] * x[1] * x[2],
        ],
        _ => (0..6)
            .map(|i| {
                let at = |j: usize| x.get(j).copied().unwrap_or(0.);
                (3. - 2. * x[i]) * x[i] - at(i.wrapping_sub(1)) - 2. * at(i + 1) + 1.
            })
            .collect(),
    }
}

fn jacobian(p: usize, x: &[f64]) -> Vec<f64> {
    match p {
        0 => vec![2. * x[0], 2. * x[1], x[1], x[0]],
        1 => vec![
            3. * x[0] * x[0],
            1.,
            0.,
            0.,
            3. * x[1] * x[1],
            1.,
            1. + 0.5 * x[1] * x[2],
            0.5 * x[0] * x[2],
            3. * x[2] * x[2] + 0.5 * x[0] * x[1],
        ],
        _ => (0..36)
            .map(|k| match (k / 6, k % 6) {
                (i, j) if i == j => 3. - 4. * x[i],
                (i, j) if i == j + 1 => -1.,
                (i, j) if i + 1 == j => -2.,
                _ => 0.,
            })
            .collect(),
    }
}

fn close(got: &[f64], expected: &[f64], tolerance: f64) -> f64 {
    assert_eq!(got.len(), expected.len());
    let errors = got
        .iter()
        .zip(expected)
        .map(|(a, b)| (a - b).abs() / b.abs().max(1.));
    let worst = errors.fold(0., f64::max);
    assert!(worst <= tolerance, "{got:?} {expected:?}");
    worst
}

#[test]
fn iterations_match_compiled_chrono() {
    let (mut worst, mut differences) = (0_f64, 0_f64);
    let mut count = 0;
    for line in include_str!("solver-newton.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let p = v[1] as usize;
        let n = SIZES[p];
        if v[0] == 0. {
            let x = &v[3..3 + n];
            let got = numerical_jacobian(|x| residuals(p, x), x, &residuals(p, x), v[2]).unwrap();
            worst = worst.max(close(&got, &v[3 + n..], 1e-12));
            count += n * n;
            continue;
        }
        let settings = NewtonSettings {
            max_iterations: v[3] as usize,
            tolerance: v[4],
            compiled_quirks: true,
        };
        let mut analytic = |x: &[f64]| jacobian(p, x);
        let mut x = v[5..5 + n].to_vec();
        let option: Option<&mut Function> = if v[2] == 1. {
            Some(&mut analytic)
        } else {
            None
        };
        let report = newton_raphson(|x| residuals(p, x), option, &mut x, settings).unwrap();
        let tolerance = 1e-12;
        let error = close(&x, &v[6 + n..], tolerance).max(close(
            &[report.residual],
            &v[5 + n..6 + n],
            tolerance,
        ));
        if v[2] == 1. {
            worst = worst.max(error);
        } else {
            differences = differences.max(error);
        }
        count += n + 1;
        // Without the quirk the residual belongs to the returned unknowns.
        let mut again = v[5..5 + n].to_vec();
        let settings = NewtonSettings {
            compiled_quirks: false,
            ..settings
        };
        let mut analytic = |x: &[f64]| jacobian(p, x);
        let option: Option<&mut Function> = if v[2] == 1. {
            Some(&mut analytic)
        } else {
            None
        };
        let documented = newton_raphson(|x| residuals(p, x), option, &mut again, settings).unwrap();
        assert_eq!(again, x);
        let size = residuals(p, &x).iter().fold(0_f64, |m, r| m.max(r.abs()));
        assert_eq!(documented.residual, size);
        assert_eq!(documented.converged, size <= settings.tolerance);
        assert_eq!(documented.iterations, report.iterations);
    }
    println!("{count} values, largest relative error {worst:e}, with difference Jacobians {differences:e}");
}

#[test]
fn refused_inputs_keep_the_unknowns() {
    let s = NewtonSettings::default();
    let mut x = [1., 2.];
    assert_eq!(
        newton_raphson(|_| vec![1.], None, &mut x, s),
        Err(LinearError::InvalidInput)
    );
    assert_eq!(
        newton_raphson(|_| vec![f64::NAN; 2], None, &mut x, s),
        Err(LinearError::NumericalBreakdown)
    );
    let mut wrong = |_: &[f64]| vec![1.; 3];
    assert!(newton_raphson(|x| residuals(0, x), Some(&mut wrong), &mut x, s).is_err());
    assert_eq!(x, [1., 2.]);
    assert!(newton_raphson(|x| x.to_vec(), None, &mut [], s).is_err());
    assert!(newton_raphson(|x| x.to_vec(), None, &mut [f64::INFINITY], s).is_err());
    assert!(newton_raphson(
        |x| x.to_vec(),
        None,
        &mut x,
        NewtonSettings {
            tolerance: -1.,
            ..s
        }
    )
    .is_err());
    assert!(numerical_jacobian(|_| vec![0.], &[1.], &[0., 0.], 1e-6).is_err());
    // A singular Jacobian gives the basic solution of colPivHouseholderQr, as the compiled C++: x + y = 2 from the origin.
    let mut x = [0., 0.];
    newton_raphson(|x| vec![x[0] + x[1] - 2.; 2], None, &mut x, s).unwrap();
    assert!((x[0] - 2.).abs() < 1e-7 && x[1] == 0.);
    // The end repeats.
    let mut iteration = NewtonIteration::new(&[0.], true, s).unwrap();
    assert_eq!(
        iteration.advance(&[]),
        Ok(NewtonRequest::Residual(vec![0.]))
    );
    let done = iteration.advance(&[0.]);
    assert!(matches!(done, Ok(NewtonRequest::Done(r)) if r.converged && r.iterations == 0));
    assert_eq!(iteration.advance(&[]), done);
}

#[test]
fn newton_raphson_on_a_singular_jacobian_takes_the_basic_solution_of_chrono() {
    // ChNonlinearSolver::NewtonRaphson solves with colPivHouseholderQr: the unknowns of dependent columns are zero, not the
    // correction of least norm. Values printed by the compiled C++ (ChNlsolver.cpp:83) from x = 0 (and x2 = 1).
    let f0 = |x: &[f64]| vec![x[0] + x[1] - 2., 2. * x[0] + 2. * x[1] - 4.];
    let mut j0 = |_: &[f64]| vec![1., 1., 2., 2.];
    let f1 = |x: &[f64]| {
        vec![
            x[0] + 2. * x[1] + 3. * x[2] - 1.,
            2. * x[0] + 4. * x[1] + 6. * x[2] - 2.,
            x[0] - x[1] + x[2] * x[2] - 0.5,
        ]
    };
    let mut j1 = |x: &[f64]| vec![1., 2., 3., 2., 4., 6., 1., -1., 2. * x[2]];
    let settings = |max_iterations| NewtonSettings {
        max_iterations,
        tolerance: 1e-12,
        compiled_quirks: true,
    };
    let cases: [(usize, usize, f64, &[f64]); 4] = [
        (0, 1, 4., &[2., 0.]),
        (0, 6, 0., &[2., 0.]),
        (
            1,
            1,
            4.,
            &[0., -0.3571428571428571, 0.571_428_571_428_571_3],
        ),
        (1, 6, 0., &[0., -0.25, 0.5]),
    ];
    for (p, iterations, residual, expected) in cases {
        let mut x = if p == 0 {
            vec![0.; 2]
        } else {
            vec![0., 0., 1.]
        };
        let report = if p == 0 {
            newton_raphson(f0, Some(&mut j0), &mut x, settings(iterations))
        } else {
            newton_raphson(f1, Some(&mut j1), &mut x, settings(iterations))
        }
        .unwrap();
        close(&x, expected, 1e-14);
        close(&[report.residual], &[residual], 1e-14);
    }
}
