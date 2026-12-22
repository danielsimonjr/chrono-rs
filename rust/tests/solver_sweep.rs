//! Original ChSolverPJacobi and ChSolverPSOR sweeps with full recorded histories.
use chrono_rs::solver::{Constraint, ProjectedSweep, SolveError};

const INV: [f64; 12] = [1., 1., 1., 1., 1., 1., 0.5, 0.5, 0.5, 0.5, 0.5, 0.5];
const FREE: [f64; 12] = [-2., 1., -0.5, -3., 2., -1., 0.5, -1., 0.25, 1., -1., 0.5];

fn problem(scene: usize) -> (Vec<Constraint>, usize, Vec<[f64; 3]>) {
    let mut rows = Vec::new();
    if scene % 2 == 1 {
        for (k, (bias, compliance, lambda)) in [
            (0.25, 0.125, -0.25),
            (-1.5, 0.25, 0.375),
            (0.375, 0.0625, -0.125),
        ]
        .into_iter()
        .enumerate()
        {
            let j = vec![(k, 1.), (k + 7, 1.)];
            let mut row = match k {
                0 => Constraint::bilateral(j, bias),
                1 => Constraint::unilateral(j, bias),
                _ => Constraint::bounded(j, bias, -0.5, 0.25),
            };
            row.compliance = compliance;
            row.lambda = lambda;
            rows.push(row);
        }
    }
    let joints = rows.len();
    let mut friction = Vec::new();
    if scene >= 2 {
        let rolling = scene >= 4;
        friction.push(if rolling {
            [0.5, 0.25, 0.125]
        } else {
            [0.5, 0., 0.]
        });
        let seeds = [0.5, -0.125, 0.0625, 0.125, -0.25, 0.125];
        for (k, lambda) in seeds
            .into_iter()
            .take(if rolling { 6 } else { 3 })
            .enumerate()
        {
            let j = vec![(k, 1.), (k + 6, -1.)];
            let mut row = if k == 0 {
                Constraint::bounded(j, 0., -0.125, f64::INFINITY)
            } else {
                Constraint::bilateral(j, 0.)
            };
            row.compliance = 0.0625 * (k + 1) as f64;
            row.lambda = lambda;
            rows.push(row);
        }
    }
    (rows, joints, friction)
}

fn replay<const SEQUENTIAL: bool>(case: usize, data: &[f64]) {
    let solver = ProjectedSweep::<SEQUENTIAL> {
        warm_start: data[2] != 0.,
        omega: data[3],
        sharpness: data[4],
        max_iterations: data[5] as usize,
        tolerance: data[6],
    };
    let (mut rows, joints, friction) = problem(data[1] as usize);
    let mut plain = rows.clone();
    let (s, h) = solver
        .solve_recorded(&INV, &FREE, &mut rows, joints, &friction)
        .unwrap();
    let other = solver
        .solve_resistance(&INV, &FREE, &mut plain, joints, &friction)
        .unwrap();
    assert_eq!(s.iterations, data[7] as usize);
    assert_eq!(s.converged, data[8] < solver.tolerance);
    assert_eq!(s.max_violation, h.violation[s.iterations - 1]);
    assert_eq!(s.max_delta, h.delta_lambda[s.iterations - 1]);
    assert_eq!(s.velocity, other.velocity);
    assert_eq!(s.iterations, other.iterations);
    assert!(rows.iter().zip(&plain).all(|(a, b)| a.lambda == b.lambda));
    for values in [&h.violation, &h.delta_lambda] {
        assert_eq!(values.len(), solver.max_iterations);
        assert!(values[s.iterations..].iter().all(|&x| x == 0.));
    }
    let actual: Vec<_> = [s.max_violation]
        .into_iter()
        .chain(s.velocity)
        .chain(rows.iter().map(|r| r.lambda))
        .chain(h.violation)
        .chain(h.delta_lambda)
        .collect();
    assert_eq!(actual.len(), data.len() - 8);
    for (k, (&x, &y)) in actual.iter().zip(&data[8..]).enumerate() {
        assert!((x - y).abs() < 1e-12, "case {case}, field {k}: {x} vs {y}");
    }
}

#[test]
fn recorded_sweeps_include_the_final_converged_iteration() {
    let csv = include_str!("solver-sweep.csv");
    assert_eq!(csv.lines().count(), 144);
    for (i, line) in csv.lines().enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        assert_eq!([data[0] as usize, data[1] as usize], [i % 2, i / 24]);
        if i % 2 == 0 {
            replay::<false>(i, &data);
        } else {
            replay::<true>(i, &data);
        }
    }
}

fn rollback<const SEQUENTIAL: bool>() {
    let (mut rows, joints, friction) = problem(5);
    let before: Vec<_> = rows.iter().map(|r| r.lambda).collect();
    let mut solver = ProjectedSweep::<SEQUENTIAL> {
        max_iterations: 100001,
        warm_start: true,
        ..Default::default()
    };
    assert!(matches!(
        solver.solve_recorded(&INV, &FREE, &mut rows, joints, &friction),
        Err(SolveError::InvalidSettings)
    ));
    solver.max_iterations = 4;
    assert!(matches!(
        solver.solve_recorded(&INV, &[f64::MAX; 12], &mut rows, joints, &friction),
        Err(SolveError::NumericalOverflow)
    ));
    assert_eq!(before, rows.iter().map(|r| r.lambda).collect::<Vec<_>>());
}

#[test]
fn invalid_settings_and_failed_sweeps_preserve_seeds() {
    rollback::<false>();
    rollback::<true>();
}
