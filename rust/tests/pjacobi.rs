//! Scalar projected Jacobi and PSOR against the Chrono C++ fixtures.
#[path = "common/projected.rs"]
mod projected;
use chrono_rs::solver::{ChronoPsor, Constraint, PJacobi, ProjectedSweep, SolveError};

const INV: [f64; 3] = [1., 0.5, 0.25];
const FREE: [f64; 3] = [-2., 0.5, 1.];

fn rows() -> [Constraint; 3] {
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

fn replay_scalar<const SEQUENTIAL: bool>(csv: &str) {
    for (solver, case) in projected::cases::<SEQUENTIAL>(csv, 18, 14) {
        let mut constraints = rows();
        let result = solver.solve(&INV, &FREE, &mut constraints).unwrap();
        projected::compare(&case, 5, &result, &constraints);
    }
}

fn replay_boxed<const SEQUENTIAL: bool>(csv: &str) {
    for (solver, case) in projected::cases::<SEQUENTIAL>(csv, 32, 16) {
        let mut ab = Constraint::bounded(vec![(0, 1.), (1, -1.)], case[5], -2., 2.);
        ab.compliance = 0.125;
        let mut ac = Constraint::bounded(vec![(0, 1.), (2, -1.)], case[6], -0.25, 0.25);
        ac.compliance = 0.25;
        ac.lambda = case[7];
        let mut constraints = [ab, ac];
        let result = solver.solve(&INV, &[0.; 3], &mut constraints).unwrap();
        projected::compare(&case, 8, &result, &constraints);
    }
}

#[test]
fn replays_coupled_constraints_and_final_sweep_diagnostics() {
    replay_scalar::<false>(include_str!("pjacobi.csv"));
}

#[test]
fn replays_boxed_rows_and_near_bound_stopping() {
    replay_boxed::<false>(include_str!("pjacobi-boxed.csv"));
}

#[test]
fn psor_replays_coupled_and_boxed_constraints() {
    replay_scalar::<true>(include_str!("psor-scalar.csv"));
    replay_boxed::<true>(include_str!("psor-boxed.csv"));
}

#[test]
fn psor_updates_velocity_after_each_row_and_stops_strictly_below_tolerance() {
    let default = ChronoPsor::default();
    assert_eq!((default.max_iterations, default.tolerance), (50, 0.));
    assert_eq!(
        (default.omega, default.sharpness, default.warm_start),
        (1., 1., false)
    );
    let mut rows = [-1., 1.].map(|bias| Constraint::bilateral(vec![(0, 1.)], bias));
    rows[0].lambda = f64::NAN; // Unused in a cold start.
    let solver = ChronoPsor {
        max_iterations: 1,
        tolerance: 2.,
        ..default
    };
    let result = solver.solve(&[1.], &[0.], &mut rows).unwrap();
    // First row takes velocity to 1, so the second sees a residual of 2.
    assert_eq!(rows.map(|row| row.lambda), [1., -2.]);
    assert_eq!(result.velocity, [-1.]);
    assert_eq!((result.max_violation, result.max_delta), (2., 2.));
    assert!(!result.converged);
}

#[test]
fn psor_warm_start_applies_the_unprojected_seed_before_smoothing() {
    let solver = ChronoPsor {
        max_iterations: 1,
        warm_start: true,
        sharpness: 0.5,
        ..ChronoPsor::default()
    };
    let mut rows = [Constraint::unilateral(vec![(0, 1.)], 0.)];
    rows[0].lambda = -0.5;
    let result = solver.solve(&[1.], &[-1.], &mut rows).unwrap();
    // Initial velocity -1.5 gives a projected impulse of 1. Smoothing gives 0.25.
    assert_eq!((result.max_violation, result.max_delta), (1.5, 0.75));
    assert_eq!(rows[0].lambda, 0.25);
    assert_eq!(result.velocity, [-0.75]);
}

#[test]
fn psor_overflow_after_the_first_row_leaves_all_seeds_intact() {
    let mut constraints = rows();
    // The first trial sets the velocity to 1e308. Adding the second
    // bias to this updated velocity overflows within the same sweep.
    for (row, bias) in constraints.iter_mut().zip([-1e308, 1e308]) {
        let seed = row.lambda;
        *row = Constraint::bilateral(vec![(0, 1.)], bias);
        row.lambda = seed;
    }
    rejects(
        ChronoPsor {
            max_iterations: 1,
            ..ChronoPsor::default()
        },
        &INV,
        &[0.; 3],
        constraints,
        SolveError::NumericalOverflow,
    );
}

#[test]
fn unilateral_and_lower_bounded_rows_report_different_violations_at_zero() {
    let step = PJacobi {
        max_iterations: 1,
        omega: 1.,
        tolerance: 0.1,
        ..PJacobi::default()
    };
    let mut boxed = [Constraint::bounded(vec![(0, 1.)], 0., 0., f64::INFINITY)];
    let mut unilateral = [Constraint::unilateral(vec![(0, 1.)], 0.)];
    let a = step.solve(&[1.], &[-1.], &mut boxed).unwrap();
    let b = step.solve(&[1.], &[-1.], &mut unilateral).unwrap();
    assert_eq!((a.max_violation, a.converged), (0., true));
    assert_eq!((b.max_violation, b.converged), (1., false));
    assert_eq!((boxed[0].lambda, unilateral[0].lambda), (1., 1.));
    assert_eq!(a.velocity, b.velocity);
}

#[test]
fn opposite_rows_see_the_same_velocity_and_zero_tolerance_uses_the_budget() {
    let default = PJacobi::default();
    assert_eq!((default.max_iterations, default.tolerance), (50, 0.));
    assert_eq!(
        (default.omega, default.sharpness, default.warm_start),
        (0.2, 1., false)
    );
    let mut rows = [-1., 1.].map(|bias| Constraint::bilateral(vec![(0, 1.)], bias));
    rows[0].lambda = f64::NAN; // A cold start ignores the stored seed.
    let step = PJacobi {
        max_iterations: 1,
        tolerance: 1.,
        ..default
    };
    let result = step.solve(&[1.], &[0.], &mut rows).unwrap();
    assert_eq!(result.velocity, [0.]);
    assert_eq!(rows.each_ref().map(|r| r.lambda), [0.2, -0.2]);
    assert_eq!((result.max_violation, result.max_delta), (1., 0.2));
    assert!(!result.converged); // Equality does not satisfy the strict stopping test.
    let mut settled = [Constraint::bilateral(vec![(0, 1.)], 0.)];
    let result = default.solve(&[1.], &[0.], &mut settled).unwrap();
    assert_eq!((result.iterations, result.max_violation), (50, 0.));
    assert!(!result.converged);
}

#[test]
fn warm_start_preserves_momentum_across_repeated_solves() {
    let mut rows = [Constraint::bilateral(vec![(0, 1.), (1, -1.)], 0.)];
    rows[0].lambda = 0.25;
    for warm_start in [false, true, true] {
        let solver = PJacobi {
            omega: 1.,
            max_iterations: 3,
            tolerance: 1e-10,
            warm_start,
            ..PJacobi::default()
        };
        let result = solver.solve(&[1., 1.], &[1., 0.], &mut rows).unwrap();
        assert_eq!(result.velocity, [0.5, 0.5]);
        assert_eq!(rows[0].lambda, -0.5);
        assert_eq!(result.iterations, if warm_start { 1 } else { 2 });
        assert_eq!(result.max_violation, 0.);
    }
}

#[test]
fn warm_start_applies_the_full_smoothed_impulse_after_projection() {
    let solver = PJacobi {
        omega: 1.,
        sharpness: 0.5,
        tolerance: 0.01,
        warm_start: true,
        ..PJacobi::default()
    };
    let mut contact = [Constraint::unilateral(vec![(0, 1.)], 0.)];
    contact[0].lambda = 0.5;
    let result = solver.solve(&[1.], &[2.], &mut contact).unwrap();
    assert_eq!(
        (result.iterations, result.max_violation, result.max_delta),
        (1, 0., 0.25)
    );
    assert!(result.converged);
    assert_eq!(result.velocity, [2.25]);
    assert_eq!(contact[0].lambda, 0.25);

    // Keep the supplied seed until the first trial update, even outside the bounds.
    contact[0].lambda = -0.5;
    let once = PJacobi {
        max_iterations: 1,
        ..solver
    };
    let result = once.solve(&[1.], &[-1.], &mut contact).unwrap();
    assert_eq!(contact[0].lambda, 0.25);
    assert_eq!(result.velocity, [-0.75]);
    assert_eq!(result.max_delta, 0.75);

    let mut bounded = [Constraint::bounded(vec![(0, 1.)], 0., -1., 1.)];
    bounded[0].lambda = 0.75;
    let result = once.solve(&[1.], &[-2.], &mut bounded).unwrap();
    assert_eq!(bounded[0].lambda, 0.875);
    assert_eq!(result.velocity, [-1.125]);
}

fn rejects<const SEQUENTIAL: bool>(
    solver: ProjectedSweep<SEQUENTIAL>,
    inverse_mass: &[f64],
    free: &[f64],
    mut rows: [Constraint; 3],
    error: SolveError,
) {
    let seeds = rows.each_ref().map(|r| r.lambda.to_bits());
    assert_eq!(
        solver.solve(inverse_mass, free, &mut rows).unwrap_err(),
        error
    );
    assert_eq!(rows.each_ref().map(|r| r.lambda.to_bits()), seeds);
}

#[test]
fn invalid_settings_state_and_sparse_rows_preserve_every_seed() {
    check_invalid(PJacobi::default());
    check_invalid(ChronoPsor::default());
}

fn check_invalid<const SEQUENTIAL: bool>(base: ProjectedSweep<SEQUENTIAL>) {
    use SolveError::*;
    for solver in [
        ProjectedSweep {
            max_iterations: 0,
            ..base
        },
        ProjectedSweep {
            tolerance: -1.,
            ..base
        },
        ProjectedSweep {
            tolerance: f64::INFINITY,
            ..base
        },
        ProjectedSweep { omega: 0., ..base },
        ProjectedSweep { omega: 2., ..base },
        ProjectedSweep {
            omega: f64::NAN,
            ..base
        },
        ProjectedSweep {
            sharpness: 0.,
            ..base
        },
        ProjectedSweep {
            sharpness: 1.01,
            ..base
        },
    ] {
        rejects(solver, &INV, &FREE, rows(), InvalidSettings);
    }
    rejects(base, &INV[..2], &FREE, rows(), InvalidState);
    rejects(base, &[1., -1., 0.25], &FREE, rows(), InvalidState);
    rejects(base, &INV, &[-2., f64::INFINITY, 1.], rows(), InvalidState);
    for bad in [
        Constraint::bilateral(vec![(1, 1.), (1, -1.)], 0.),
        Constraint::unilateral(vec![(3, 1.)], 0.),
        Constraint::bilateral(vec![(1, f64::NAN)], 0.),
        Constraint::bounded(vec![(2, 1.)], 0., 1., -1.),
    ] {
        let mut invalid = rows();
        invalid[2] = bad;
        rejects(base, &INV, &FREE, invalid, InvalidConstraint(2));
    }
    let mut invalid = rows();
    invalid[2].compliance = -0.1;
    rejects(base, &INV, &FREE, invalid, InvalidConstraint(2));
    let mut invalid = rows();
    invalid[2].lambda = f64::NAN;
    rejects(
        ProjectedSweep {
            warm_start: true,
            ..base
        },
        &INV,
        &FREE,
        invalid,
        InvalidConstraint(2),
    );
    let mut singular = rows();
    singular[2].compliance = 0.;
    rejects(base, &[1., 0., 0.], &FREE, singular, SingularConstraint(2));
}

#[test]
fn overflow_after_successful_sweeps_is_atomic() {
    // Three identical rows take the velocity from zero to 1.2e308,
    // then -1.2e308. Only the third simultaneous update overflows.
    let rows = [1., 2., 3.].map(|seed| {
        let mut row = Constraint::bilateral(vec![(0, 1.)], -4e307);
        row.lambda = seed;
        row
    });
    let solver = PJacobi {
        max_iterations: 2,
        omega: 1.,
        ..PJacobi::default()
    };
    let mut successful = rows.clone();
    assert_eq!(
        solver
            .solve(&[1.], &[0.], &mut successful)
            .unwrap()
            .iterations,
        2
    );
    rejects(
        PJacobi {
            max_iterations: 3,
            ..solver
        },
        &[1.],
        &[0.],
        rows,
        SolveError::NumericalOverflow,
    );
}

#[test]
fn empty_sweeps_follow_chrono_strict_tolerance() {
    check_empty(PJacobi::default());
    check_empty(ChronoPsor::default());
}

fn check_empty<const SEQUENTIAL: bool>(base: ProjectedSweep<SEQUENTIAL>) {
    for (tolerance, iterations) in [(0., 7), (1e-12, 1)] {
        let solver = ProjectedSweep {
            max_iterations: 7,
            tolerance,
            ..base
        };
        let free = solver.solve(&[0.5], &[3.], &mut []).unwrap();
        assert_eq!(free.velocity, [3.]);
        assert_eq!(free.iterations, iterations);
        assert_eq!((free.max_violation, free.max_delta), (0., 0.));
        assert_eq!(free.converged, tolerance > 0.);
    }
}
