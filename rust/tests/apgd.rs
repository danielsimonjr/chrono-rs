//! ChSolverAPGD reference solves from src/tests/rust/apgd.sh.
use chrono_rs::solver::{Apgd, ApgdSolution, Constraint, SolveError};

const INV: [f64; 3] = [1., 0.5, 0.25];
const FREE: [f64; 3] = [-2., 0.5, 1.];

fn scalar_rows() -> [Constraint; 3] {
    let pair = |i, j| vec![(i, 1.), (j, -1.)];
    let mut rows = [
        Constraint::bilateral(pair(0, 1), 0.25),
        Constraint::unilateral(pair(0, 2), 2.5),
        Constraint::unilateral(pair(1, 2), -0.75),
    ];
    for (row, (compliance, seed)) in
        rows.iter_mut()
            .zip([(0.125, -0.25), (0.25, 0.125), (0.125, 0.5)])
    {
        row.compliance = compliance;
        row.lambda = seed;
    }
    rows
}

fn contact_rows(cohesion: f64, bias: f64) -> [Constraint; 4] {
    let mut rows = [
        Constraint::bilateral(vec![(0, 1.), (4, 1.)], 0.25),
        Constraint::bounded(vec![(0, 1.), (3, -1.)], bias, -cohesion, f64::INFINITY),
        Constraint::bilateral(vec![(1, 1.), (4, -1.)], 0.),
        Constraint::bilateral(vec![(2, 1.), (5, -1.)], 0.),
    ];
    for (row, (compliance, seed)) in rows.iter_mut().zip([
        (0.125, -0.25),
        (0.125, 0.5),
        (0.25, -0.125),
        (0.0625, 0.0625),
    ]) {
        row.compliance = compliance;
        row.lambda = seed;
    }
    rows
}

fn fixtures(csv: &str, count: usize, width: usize) -> impl Iterator<Item = (Apgd, Vec<f64>)> + '_ {
    assert_eq!(csv.lines().count(), count);
    csv.lines().map(move |line| {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(row.len(), width);
        let solver = Apgd {
            max_iterations: row[0] as usize,
            warm_start: row[1] == 1.,
            tolerance: row[2],
        };
        (solver, row)
    })
}

fn compare(solution: &ApgdSolution, rows: &[Constraint], expected: &[f64], solver: &Apgd) {
    // Chrono reports the zero-based index on early exit, or the full budget.
    assert_eq!(solution.iterations as f64, expected[0], "{solver:?}");
    assert_eq!(solution.converged, expected[1] < solver.tolerance);
    assert_eq!(
        solution.converged,
        solution.iterations < solver.max_iterations
    );
    assert_eq!(expected.len(), 2 + solution.velocity.len() + rows.len());
    let actual = std::iter::once(solution.residual)
        .chain(solution.velocity.iter().copied())
        .chain(rows.iter().map(|r| r.lambda));
    for (index, (value, target)) in actual.zip(&expected[1..]).enumerate() {
        assert!(
            (value - target).abs() < 1e-12,
            "{solver:?} field {index}, {value} vs {target}"
        );
    }
}

#[test]
fn scalar_constraints_replay_best_iterate_and_projected_gradient() {
    for (solver, row) in fixtures(include_str!("apgd.csv"), 14, 11) {
        let mut rows = scalar_rows();
        let result = solver.solve(&INV, &FREE, &mut rows).unwrap();
        compare(&result, &rows, &row[3..], &solver);

        // The returned residual uses the projected gradient at the stored
        // multipliers with a step of 1 / (number of rows)^2.
        let [ab, ac, bc] = rows.map(|r| r.lambda);
        assert!(ac >= 0. && bc >= 0.);
        let v = &result.velocity;
        let g0 = v[0] - v[1] + 0.25 + 0.125 * ab;
        let g1 = (v[0] - v[2] + 2.5 + 0.25 * ac).min(9. * ac);
        let g2 = (v[1] - v[2] - 0.75 + 0.125 * bc).min(9. * bc);
        assert!((result.residual - g0.hypot(g1).hypot(g2)).abs() < 1e-12);
    }
}

const CONTACT_INV: [f64; 6] = [1., 0.5, 0.25, 0.5, 0.25, 1.];
const CONTACT_FREE: [f64; 6] = [-2., 1., -0.5, 0.5, -1., 0.25];

#[test]
fn joint_and_coulomb_contact_replay_including_cohesion() {
    for (solver, row) in fixtures(include_str!("apgd-contact.csv"), 56, 18) {
        let (mu, cohesion, bias) = (row[3], row[4], row[5]);
        let mut rows = contact_rows(cohesion, bias);
        let result = solver
            .solve_contacts(&CONTACT_INV, &CONTACT_FREE, &mut rows, 1, &[mu])
            .unwrap();
        compare(&result, &rows, &row[6..], &solver);

        // Reconstruct the primal velocity using the full best multipliers,
        // including the initial impulse for warm starts.
        let [joint, n, u, v] = rows.map(|r| r.lambda);
        assert!(n >= -cohesion);
        assert!(u.hypot(v) <= mu * (n + cohesion) + 1e-12);
        let impulse = [joint + n, u, v, -n, joint - u, -v];
        for i in 0..6 {
            let expected = CONTACT_FREE[i] + CONTACT_INV[i] * impulse[i];
            assert!((result.velocity[i] - expected).abs() < 1e-12);
        }
    }
}

#[test]
fn empty_solve_returns_immediately_and_stationary_rows_use_strict_tolerance() {
    for tolerance in [0., 1e-12] {
        let solver = Apgd {
            max_iterations: 7,
            tolerance,
            warm_start: false,
        };
        let empty = solver.solve(&INV, &FREE, &mut []).unwrap();
        assert_eq!(empty.velocity, FREE);
        assert_eq!(
            (empty.iterations, empty.residual, empty.converged),
            (0, 0., true)
        );

        // A zero step gives equality in the line search even at the optimum.
        let mut rows = [Constraint::bilateral(vec![(0, 1.)], 0.)];
        rows[0].lambda = f64::NAN; // Cold starts ignore stale seeds.
        let result = solver.solve(&[1.], &[0.], &mut rows).unwrap();
        assert_eq!((result.residual, rows[0].lambda), (0., 0.));
        assert_eq!(result.converged, tolerance > 0.);
        assert_eq!(result.iterations, if tolerance > 0. { 0 } else { 7 });
    }
}

#[test]
fn diagonal_fallback_handles_zero_initial_norm_or_zero_schur_product() {
    let mut solver = Apgd {
        max_iterations: 50,
        tolerance: 1e-12,
        warm_start: true,
    };
    // The initial search vector (lambda - ones) vanishes.
    let mut warm = [Constraint::bilateral(vec![(0, 1.)], 0.)];
    warm[0].lambda = 1.;
    let result = solver.solve(&[1.], &[-2.], &mut warm).unwrap();
    assert!(result.converged);
    assert_eq!(warm[0].lambda, 2.);
    assert_eq!(result.velocity, [0.]);

    // Opposite unilateral rows have N * ones = 0, but a positive diagonal.
    solver.warm_start = false;
    let mut pair = [1., -1.].map(|sign| Constraint::unilateral(vec![(0, sign)], 0.));
    let result = solver.solve(&[1.], &[-1.], &mut pair).unwrap();
    assert!(result.converged);
    assert!(result.velocity[0].abs() < 1e-12);
    assert!((pair[0].lambda - 1.).abs() < 1e-12);
    assert_eq!(pair[1].lambda, 0.);
}

#[test]
fn invalid_data_and_numerical_failures_preserve_seeds() {
    use SolveError::*;
    let solver = Apgd::default();
    let reject = |solver: Apgd, inv: &[f64], free: &[f64], mut rows: [Constraint; 3], error| {
        let seeds = rows.each_ref().map(|r| r.lambda.to_bits());
        assert_eq!(solver.solve(inv, free, &mut rows).unwrap_err(), error);
        assert_eq!(rows.map(|r| r.lambda.to_bits()), seeds);
    };
    for bad in [
        Apgd {
            max_iterations: 0,
            ..solver
        },
        Apgd {
            tolerance: -1.,
            ..solver
        },
        Apgd {
            tolerance: f64::NAN,
            ..solver
        },
    ] {
        reject(bad, &INV, &FREE, scalar_rows(), InvalidSettings);
    }
    reject(solver, &INV[..2], &FREE, scalar_rows(), InvalidState);
    let mut rows = scalar_rows();
    rows[2].lambda = f64::NAN;
    reject(
        Apgd {
            warm_start: true,
            ..solver
        },
        &INV,
        &FREE,
        rows,
        InvalidConstraint(2),
    );
    let mut rows = scalar_rows();
    rows[0].bias = 1e300;
    reject(solver, &INV, &FREE, rows, NumericalOverflow);

    let mut rows = contact_rows(0., 0.);
    let seeds = rows.each_ref().map(|r| r.lambda);
    for (joint_rows, mu) in [(usize::MAX, 0.5), (2, 0.5), (1, -1.), (1, f64::INFINITY)] {
        let result =
            solver.solve_contacts(&CONTACT_INV, &CONTACT_FREE, &mut rows, joint_rows, &[mu]);
        assert_eq!(result.unwrap_err(), InvalidSettings);
        assert_eq!(rows.each_ref().map(|r| r.lambda), seeds);
    }
}

#[test]
fn recorded_trials_match_cpp_early_exit_and_rollback() {
    let csv = include_str!("apgd-history.csv");
    assert_eq!(csv.lines().count(), 72);
    let mut contacts = fixtures(include_str!("apgd-contact.csv"), 56, 18);
    let mut early = 0;
    for (case, line) in csv.lines().enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        let solver = Apgd {
            max_iterations: data[2] as usize,
            warm_start: data[3] != 0.,
            tolerance: data[4],
        };
        let (inverse, free, mut rows, joints, friction) = match case {
            0..=13 => (
                INV.to_vec(),
                FREE.to_vec(),
                scalar_rows().to_vec(),
                3,
                vec![],
            ),
            14..=69 => {
                let (expected, row) = contacts.next().unwrap();
                assert_eq!(solver, expected);
                (
                    CONTACT_INV.to_vec(),
                    CONTACT_FREE.to_vec(),
                    contact_rows(row[4], row[5]).to_vec(),
                    1,
                    vec![[row[3], 0., 0.]],
                )
            }
            70 => (vec![1., 2.], vec![-1., 0.5], vec![], 0, vec![]),
            _ => (
                vec![1., 2.],
                vec![1e34; 2],
                vec![
                    Constraint::bilateral(vec![(0, 1.)], 0.),
                    Constraint::bilateral(vec![(1, 1.)], 0.),
                ],
                2,
                vec![],
            ),
        };
        assert_eq!(data[..2], [free.len() as f64, rows.len() as f64]);
        let (s, d) = solver
            .solve_recorded(&inverse, &free, &mut rows, joints, &friction)
            .unwrap();
        assert_eq!(s.iterations, data[5] as usize);
        assert_eq!(
            s.converged,
            rows.is_empty() || s.residual < solver.tolerance
        );
        if s.converged && !rows.is_empty() {
            early += 1;
        }
        assert!(d.violation[s.iterations..].iter().all(|&x| x == 0.));
        assert!(d.delta_lambda[s.iterations..].iter().all(|&x| x == 0.));
        let actual: Vec<_> = [s.residual, d.error]
            .into_iter()
            .chain(d.violation)
            .chain(d.delta_lambda)
            .chain(s.velocity)
            .chain(rows.iter().map(|r| r.lambda))
            .collect();
        assert_eq!(actual.len(), data.len() - 6);
        for (i, (&x, &y)) in actual.iter().zip(&data[6..]).enumerate() {
            assert!(
                (x - y).abs() <= 1e-12 * y.abs().max(1.),
                "case {case}, field {i}: {x} vs {y}"
            );
        }
    }
    assert!(early > 0);
    assert!(contacts.next().is_none());
}

#[test]
fn recording_limits_and_failed_solve_preserve_seeds() {
    let mut rows = scalar_rows();
    let original = rows.clone().map(|r| r.lambda);
    let invalid = Apgd {
        max_iterations: 100_001,
        ..Apgd::default()
    };
    assert!(matches!(
        invalid.solve_recorded(&INV, &FREE, &mut rows, 3, &[]),
        Err(SolveError::InvalidSettings)
    ));
    assert!(matches!(
        Apgd::default().solve_recorded(&INV, &FREE, &mut rows, 0, &[[-1., 0., 0.]]),
        Err(SolveError::InvalidSettings)
    ));
    assert_eq!(rows.map(|r| r.lambda), original);
}

#[test]
fn backtracking_keeps_the_rhs_and_accepts_the_quadratic_bound_at_equality() {
    let mut rows = [
        Constraint::bilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(1, 4.)], -32.),
    ];
    rows[1].lambda = 1.;
    let solver = Apgd {
        max_iterations: 1,
        tolerance: 1e-11,
        warm_start: true,
    };
    let result = solver.solve(&[1., 1.], &[0., 0.], &mut rows).unwrap();
    assert_eq!(rows.map(|r| r.lambda), [0., 2.]);
    assert_eq!(result.velocity, [0., 8.]);
    assert_eq!(result.residual, 0.);
}

#[test]
fn finite_large_displacements_and_small_schur_operators() {
    let solver = Apgd {
        max_iterations: 150,
        tolerance: 1e-11,
        warm_start: true,
    };
    let mut pair = [0, 1].map(|i| {
        let mut row = Constraint::bilateral(vec![(i, 1.)], -(1e16 - 2.));
        row.lambda = 1e16;
        row
    });
    let report = solver.solve(&[1., 1.], &[0., 0.], &mut pair).unwrap();
    assert!(report.converged);
    assert_eq!(pair.map(|r| r.lambda), [1e16 - 2.; 2]);

    for (inv, j, rhs, expected) in [(1e-200, 1., 1., 1e200), (1., 1e50, 1e160, 1e60)] {
        let mut rows = [Constraint::bilateral(vec![(0, j)], -rhs)];
        let report = solver.solve(&[inv], &[0.], &mut rows).unwrap();
        assert!(report.residual / rhs < 1e-12);
        assert!((rows[0].lambda / expected - 1.).abs() < 1e-12);
    }

    let mut rows = [Constraint::bilateral(vec![(0, 1.)], -1.)];
    rows[0].lambda = 0.25;
    let result = solver.solve(&[0.], &[0.], &mut rows).unwrap();
    assert_eq!((result.residual, rows[0].lambda), (1., 0.25));
    assert!(!result.converged);

    let mut rows = [
        Constraint::bilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(1, 1.)], -2f64.powi(500)),
    ];
    rows[1].lambda = 1.;
    let report = solver
        .solve(&[1., 2f64.powi(30)], &[0., 0.], &mut rows)
        .unwrap();
    assert_eq!(report.residual, 0.);
    assert_eq!(rows[1].lambda, 2f64.powi(470));
}

#[test]
fn subnormal_scale_and_seed_fallback() {
    let solver = Apgd {
        max_iterations: 10,
        tolerance: f64::from_bits(1),
        warm_start: true,
    };
    for seed in [0., 1.] {
        let tiny = 1e-320;
        let mut rows = [Constraint::bilateral(vec![(0, 1.)], -(seed + 1.) * tiny)];
        rows[0].lambda = seed;
        let report = solver.solve(&[tiny], &[0.], &mut rows).unwrap();
        assert_eq!(report.residual, 0.);
        assert_eq!(rows[0].lambda, seed + 1.);
    }
}

#[test]
fn overflowing_residual_probe_preserves_the_finite_seed() {
    let solver = Apgd {
        max_iterations: 1,
        tolerance: f64::MAX,
        warm_start: true,
    };
    let x = 2f64.powi(1023);
    let mut rows = [Constraint::bilateral(vec![(0, 1.)], -1.5 * x)];
    rows[0].lambda = x;
    let report = solver.solve(&[0.5], &[0.], &mut rows).unwrap();
    assert_eq!(report.residual, x);
    assert_eq!(rows[0].lambda, x);
    assert_eq!(report.velocity, [0.5 * x]);
}
