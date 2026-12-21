//! Cold replay of the demo_MBS_convergence descriptor from solver-admm.sh.
use chrono_rs::solver::{Admm, Constraint};

#[test]
fn sphere_stack() {
    let mut snapshots = Vec::new();
    for line in include_str!("solver-admm.csv").lines() {
        let mut values = line.split(',').map(|s| s.parse::<f64>().unwrap());
        let mut next = || values.next().unwrap();
        let (step, n, m, mu) = (next() as usize, next() as usize, next() as usize, next());
        assert_eq!((n, m), (96, 45));
        let inverse: Vec<_> = (0..n).map(|_| next()).collect();
        let free: Vec<_> = (0..n).map(|_| next()).collect();
        let rows: Vec<_> = (0..m)
            .map(|k| {
                let (bias, compliance, count) = (next(), next(), next() as usize);
                let j = (0..count).map(|_| (next() as usize, next())).collect();
                let mut row = if k % 3 == 0 {
                    Constraint::unilateral(j, bias)
                } else {
                    Constraint::bilateral(j, bias)
                };
                row.compliance = compliance;
                row
            })
            .collect();
        let friction = vec![mu; m / 3];
        snapshots.push(step);
        for case in 0..16 {
            let mut rows = rows.clone();
            let mode = next() as usize;
            let adaptive = mode % 2 == 1;
            assert_eq!(mode, case / 4);
            let max_iterations = next() as usize;
            let tolerance = next();
            let solver = Admm {
                max_iterations,
                adaptive,
                primal_tolerance: tolerance,
                dual_tolerance: tolerance,
                ..Default::default()
            };
            let solution = if mode >= 2 {
                solver.solve_nesterov_contacts(&inverse, &free, &mut rows, &friction)
            } else {
                solver.solve_contacts(&inverse, &free, &mut rows, &friction)
            }
            .unwrap();
            assert_eq!(
                solution.iterations,
                next() as usize,
                "step {step}, case {case}"
            );
            assert_eq!(
                solution.converged,
                solution.primal < tolerance && solution.dual < tolerance
            );
            // KKT impulses from truncated solves need not be cone feasible.
            let violation = rows
                .as_chunks::<3>()
                .0
                .iter()
                .map(|[n, u, v]| u.lambda.hypot(v.lambda) - mu * n.lambda)
                .fold(0_f64, f64::max);
            assert_eq!(violation > 1e-10, max_iterations == 1);
            for x in [solution.primal, solution.dual]
                .into_iter()
                .chain(solution.velocity)
                .chain(rows.iter().map(|r| r.lambda))
            {
                let expected = next();
                assert!(
                    (x - expected).abs() < 1e-9,
                    "step {step}, case {case}: {x} vs {expected}"
                );
            }
        }
        assert_eq!(values.next(), None);
    }
    assert_eq!(snapshots, [1, 4]);
}

#[test]
fn independent_tolerances_and_rollback() {
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(1, 1.)], 0.),
        Constraint::bilateral(vec![(2, 1.)], 0.),
    ];
    let inv = [1.; 3];
    let free = [-2., 0., 0.];
    let solver = Admm {
        max_iterations: 2,
        adaptive: false,
        rho: 1.,
        sigma: 0.,
        primal_tolerance: 1.,
        dual_tolerance: 0.9,
    };
    let s = solver
        .solve_contacts(&inv, &free, &mut rows, &[0.])
        .unwrap();
    assert_eq!(s.iterations, 2);
    assert!(s.converged);
    assert!((rows[0].lambda - 1.5).abs() < 1e-14);
    let before = rows[0].lambda;
    rows[1].bias = f64::MAX;
    assert!(solver
        .solve_contacts(&inv, &free, &mut rows, &[1.])
        .is_err());
    assert_eq!(rows[0].lambda, before);
}

#[test]
fn fixed_iteration_budget_at_equilibrium_and_extreme_scales() {
    for solve in [Admm::solve_contacts, Admm::solve_nesterov_contacts] {
        for (speed, mu, max_iterations) in [
            (0., 0.4, 1000),
            (-1e300, 0., 5),
            (-1e200, 0.4, 5),
            (-1., 1e-200, 5),
        ] {
            let mut rows = [
                Constraint::unilateral(vec![(0, 1.)], 0.),
                Constraint::bilateral(vec![(1, 1.)], 0.),
                Constraint::bilateral(vec![(2, 1.)], 0.),
            ];
            let solver = Admm {
                max_iterations,
                primal_tolerance: 0.,
                dual_tolerance: 0.,
                ..Default::default()
            };
            let s = solve(&solver, &[1.; 3], &[speed, 0., 0.], &mut rows, &[mu]).unwrap();
            assert_eq!(s.iterations, max_iterations);
            assert!(!s.converged);
            assert!(s.primal.is_finite() && s.dual.is_finite());
            assert!(s.velocity[0].abs() <= speed.abs() * 0.001);
        }
    }
}
