//! Diagonal mass solves against ChSolverLumped and ChSolverLumpedPSOR.
#[path = "common/projected.rs"]
mod projected;
use chrono_rs::solver::{
    lumped_acceleration, ChronoPsor, Constraint, JacobiSolution, SolveError, SweepHistory,
};

#[test]
fn direct_solve_matches_chrono_componentwise_division() {
    let csv = include_str!("lumped.csv");
    assert_eq!(csv.lines().count(), 4);
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(row.len(), 18);
        let acceleration = lumped_acceleration(&row[..6], &row[6..12]).unwrap();
        assert_eq!(acceleration.len(), 6);
        for (actual, expected) in acceleration.iter().zip(&row[12..]) {
            assert_eq!(actual.to_bits(), expected.to_bits());
        }
    }
    assert!(lumped_acceleration(&[], &[]).unwrap().is_empty());
    // A reciprocal would overflow for the first mass and change the rounding
    // of the second quotient.
    let tiny = f64::from_bits(1);
    assert_eq!(
        lumped_acceleration(&[tiny, 3.], &[tiny, 5.]).unwrap(),
        [1., 5. / 3.]
    );
}

#[test]
fn empty_sweeps_multiply_by_the_reciprocal_and_stop_on_positive_tolerance() {
    let solver = ChronoPsor {
        tolerance: 1e-12,
        ..ChronoPsor::default()
    };
    let free = solver.solve_lumped(&[3.], &[5.], &mut []).unwrap();
    assert_eq!(free.velocity, [3_f64.recip() * 5.]);
    assert_eq!((free.iterations, free.converged), (1, true));
    assert_eq!((free.max_violation, free.max_delta), (0., 0.));
}

fn seeded(mut row: Constraint, compliance: f64, seed: f64) -> Constraint {
    row.compliance = compliance;
    row.lambda = seed;
    row
}

fn check_history(index: usize, budget: usize, solution: &JacobiSolution, history: SweepHistory) {
    let records = include_str!("lumped-history.csv");
    assert_eq!(records.lines().count(), 58);
    let row: Vec<f64> = records
        .lines()
        .nth(index)
        .unwrap()
        .split(',')
        .map(|v| v.parse().unwrap())
        .collect();
    assert_eq!(row.len(), 2 + 2 * budget);
    assert_eq!(row[0], budget as f64);
    assert_eq!(row[1], solution.iterations as f64);
    assert_eq!(history.violation.len(), budget);
    assert_eq!(history.delta_lambda.len(), budget);
    assert_eq!(
        history.violation[solution.iterations - 1],
        solution.max_violation
    );
    assert_eq!(
        history.delta_lambda[solution.iterations - 1],
        solution.max_delta
    );
    for (x, target) in history
        .violation
        .into_iter()
        .chain(history.delta_lambda)
        .zip(&row[2..])
    {
        assert!(
            (x - target).abs() < 1e-13,
            "history case {index}, {x} vs {target}"
        );
    }
}

#[test]
fn scalar_rows_match_chrono_with_warm_and_cold_starts() {
    let mass = [1.5, 3., 5.];
    let rhs = [-3., 2., 5.];
    for (index, (solver, case)) in
        projected::cases::<true>(include_str!("lumped-scalar.csv"), 18, 14).enumerate()
    {
        let pair = |i, j| vec![(i, 1.), (j, -1.)];
        let mut rows = [
            seeded(Constraint::bilateral(pair(0, 1), 0.25), 0.125, -0.25),
            seeded(Constraint::unilateral(pair(0, 2), 2.5), 0.25, 0.125),
            seeded(Constraint::unilateral(pair(1, 2), -0.75), 0.125, 0.5),
        ];
        let mut recorded = rows.clone();
        let (solved, history) = solver
            .solve_lumped_recorded(&mass, &rhs, &mut recorded, 3, &[])
            .unwrap();
        projected::compare(&case, 5, &solved, &recorded);
        check_history(index, solver.max_iterations, &solved, history);
        let result = solver.solve_lumped(&mass, &rhs, &mut rows).unwrap();
        projected::compare(&case, 5, &result, &rows);
    }
}

#[test]
fn sparse_rows_use_column_order_and_commit_only_the_multiplier() {
    let solver = ChronoPsor {
        max_iterations: 1,
        ..ChronoPsor::default()
    };
    let mass = [1.; 3];
    let large = 2_f64.powi(56);
    let rhs = [large, -large, 3.];
    let mut rows = [Constraint::bilateral(vec![(0, 1.), (2, 1.), (1, 1.)], 0.)];
    // Eigen visits columns 0,1,2. The large terms cancel before adding 3.
    let solved = solver.solve_lumped(&mass, &rhs, &mut rows).unwrap();
    assert_eq!((solved.max_violation, rows[0].lambda), (3., -1.));
    // Ordinary PSOR sees the original order 0,2,1, where adding 3 rounds away.
    let ordinary = solver.solve(&[1.; 3], &rhs, &mut rows).unwrap();
    assert_eq!((ordinary.max_violation, rows[0].lambda), (0., 0.));
}

#[test]
fn joint_and_sliding_impulses_balance_the_rhs() {
    let mass = [1.5, 3., 5., 2.5, 6., 7.];
    let rhs = [-3., 2., -2.5, 1.25, -5., 1.75];
    for (index, (solver, case)) in
        projected::cases::<true>(include_str!("lumped-psor.csv"), 40, 21).enumerate()
    {
        let pair = |i| vec![(i, 1.), (i + 3, -1.)];
        let normal = if case[6] == 0. {
            Constraint::unilateral(pair(0), case[7])
        } else {
            Constraint::bounded(pair(0), case[7], -case[6], f64::INFINITY)
        };
        let mut rows = [
            seeded(
                Constraint::bilateral(vec![(0, 1.), (4, 1.)], 0.25),
                0.125,
                -0.25,
            ),
            seeded(normal, 0.125, 0.5),
            seeded(Constraint::bilateral(pair(1), 0.), 0.25, -0.125),
            seeded(Constraint::bilateral(pair(2), 0.), 0.0625, 0.0625),
        ];
        let mut recorded = rows.clone();
        let (solved, history) = solver
            .solve_lumped_recorded(&mass, &rhs, &mut recorded, 1, &[[case[5], 0., 0.]])
            .unwrap();
        projected::compare(&case, 8, &solved, &recorded);
        check_history(18 + index, solver.max_iterations, &solved, history);
        let result = solver
            .solve_lumped_contacts(&mass, &rhs, &mut rows, 1, &[case[5]])
            .unwrap();
        projected::compare(&case, 8, &result, &rows);
        let [joint, n, u, v] = rows.map(|r| r.lambda);
        let impulses = [joint + n, u, v, -n, joint - u, -v];
        for i in 0..6 {
            assert!((mass[i] * result.velocity[i] - rhs[i] - impulses[i]).abs() < 1e-13);
        }
    }
}

// These are the original diagonal mass and applied RHS blocks from
// pjacobi-resistance.sh --psor, including the three angular coordinates.
const MASS: [f64; 12] = [1., 2., 4., 4., 1., 2., 2., 4., 1., 8., 4., 8.];
const RHS: [f64; 12] = [-2., 2., -2., -12., 2., -2., 1., -4., 0.25, 8., -4., 4.];

fn resistance_rows() -> [Constraint; 6] {
    let seeds = [0.5, -0.125, 0.0625, 0.125, -0.25, 0.125];
    let compliance = [0.125, 0.25, 0.0625, 0.125, 0.25, 0.375];
    std::array::from_fn(|i| {
        let pair = vec![(i, 1.), (i + 6, -1.)];
        let row = if i == 0 {
            Constraint::unilateral(pair, 0.)
        } else {
            Constraint::bilateral(pair, 0.)
        };
        seeded(row, compliance[i], seeds[i])
    })
}

#[test]
fn rolling_and_spinning_match_chrono_including_the_projected_normal() {
    for (solver, case) in projected::cases::<true>(include_str!("psor-resistance.csv"), 30, 29) {
        let mut rows = resistance_rows();
        let friction = [[case[5], case[6], case[7]]];
        let result = solver
            .solve_lumped_resistance(&MASS, &RHS, &mut rows, 0, &friction)
            .unwrap();
        projected::compare(&case, 8, &result, &rows);
        let applied = |i: usize| MASS[i] * result.velocity[i] - RHS[i];
        for i in 0..6 {
            assert!((applied(i) + applied(i + 6)).abs() < 1e-13);
        }
        if result.iterations == 1 && !solver.warm_start {
            // Angular projection raises the stored normal after the linear update.
            assert!(rows[0].lambda > applied(0));
        }
    }
}

fn reject_sweeps(mass: &[f64], rhs: &[f64], error: SolveError) {
    let solver = ChronoPsor {
        warm_start: true,
        ..ChronoPsor::default()
    };
    let mut rows = resistance_rows();
    let seeds = rows.each_ref().map(|r| r.lambda);
    let scalar = solver.solve_lumped(mass, rhs, &mut rows[..1]);
    assert_eq!(scalar.unwrap_err(), error);
    assert_eq!(rows.each_ref().map(|r| r.lambda), seeds);
    let sliding = solver.solve_lumped_contacts(mass, rhs, &mut rows[..3], 0, &[0.5]);
    assert_eq!(sliding.unwrap_err(), error);
    assert_eq!(rows.each_ref().map(|r| r.lambda), seeds);
    let recorded = solver.solve_lumped_recorded(mass, rhs, &mut rows, 0, &[[0.5, 0.5, 0.25]]);
    assert_eq!(recorded.unwrap_err(), error);
    assert_eq!(rows.each_ref().map(|r| r.lambda), seeds);
    let rolling = solver.solve_lumped_resistance(mass, rhs, &mut rows, 0, &[[0.5, 0.5, 0.25]]);
    assert_eq!(rolling.unwrap_err(), error);
    assert_eq!(rows.map(|r| r.lambda), seeds);
}

#[test]
fn invalid_diagonals_rhs_and_overflow_preserve_all_seeds() {
    use SolveError::{InvalidState, NumericalOverflow};
    let reject = |mass: &[f64], rhs: &[f64], error| {
        assert_eq!(lumped_acceleration(mass, rhs), Err(error));
        reject_sweeps(mass, rhs, error);
    };
    reject(&MASS[..11], &RHS, InvalidState);
    reject(&MASS, &RHS[..11], InvalidState);
    for bad in [0., -0., -1., f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        let mut mass = MASS;
        mass[11] = bad;
        reject(&mass, &RHS, InvalidState);
        if !bad.is_finite() {
            let mut rhs = RHS;
            rhs[11] = bad;
            reject(&MASS, &rhs, InvalidState);
        }
    }
    let mut mass = MASS;
    mass[11] = f64::MIN_POSITIVE;
    reject(&mass, &RHS, NumericalOverflow);
    // Only the constrained path needs a representable reciprocal.
    mass[11] = f64::from_bits(1);
    reject_sweeps(&mass, &[0.; 12], NumericalOverflow);

    let mut seeds = resistance_rows();
    let limit = ChronoPsor {
        max_iterations: 100_001,
        ..ChronoPsor::default()
    };
    let result = limit.solve_lumped_recorded(&MASS, &RHS, &mut seeds, 0, &[[0.5, 0.5, 0.25]]);
    assert_eq!(result.unwrap_err(), SolveError::InvalidSettings);
    assert_eq!(seeds.map(|r| r.lambda), resistance_rows().map(|r| r.lambda));

    // Lumped PSOR squares the Jacobian entry before scaling by inverse mass.
    let mut rows = [seeded(Constraint::bilateral(vec![(0, 1e200)], 0.), 0., 3.)];
    let result = ChronoPsor::default().solve_lumped(&[1e200], &[0.], &mut rows);
    assert_eq!(result.unwrap_err(), NumericalOverflow);
    assert_eq!(rows[0].lambda, 3.);
}
