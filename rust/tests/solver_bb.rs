//! Original ChSolverBB::Solve and both recorded histories, including
//! high-scale descriptors that force nonmonotone backtracking.
use chrono_rs::solver::{Bb, BbOptions, Constraint, SolveError};

fn problem(scene: usize) -> ([f64; 6], [f64; 6], Vec<Constraint>, Vec<f64>) {
    let mut inverse = [1., 1., 1., 0.5, 0.5, 0.5];
    let mut free = [-2., 1., -0.5, 0.5, -1., 0.25];
    let mut rows = Vec::new();
    let mut friction = Vec::new();
    if scene >= 4 {
        inverse[0] = 1048576.;
        free[0] = 1e18;
    }
    if scene == 5 {
        inverse[1] = 134217728.;
        free[1] = 1e18;
    }
    if scene != 0 && scene != 2 {
        let mut lock = Constraint::bilateral(vec![(0, 1.), (4, 1.)], 0.25);
        lock.compliance = 0.125;
        lock.lambda = -0.25;
        let mut j = vec![(0, 0.25), (1, 1.), (5, -1.)];
        if scene == 5 {
            j.remove(0);
        }
        let mut stop = if scene >= 4 {
            Constraint::bilateral(j, -1.)
        } else {
            Constraint::unilateral(j, -1.)
        };
        stop.lambda = -0.75;
        rows.extend([lock, stop]);
        if scene != 5 {
            let mut boxed =
                Constraint::bounded(vec![(1, 1.), (2, -1.), (3, -1.)], 0.375, -0.5, 0.25);
            boxed.lambda = 0.875;
            rows.push(boxed);
        }
    }
    if scene == 2 || scene == 3 {
        for (k, seed) in [0.5, -0.5, 0.375].into_iter().enumerate() {
            let j = vec![(k, 1.), (k + 3, -1.)];
            let mut row = if k == 0 {
                Constraint::unilateral(j, 0.)
            } else {
                Constraint::bilateral(j, 0.)
            };
            row.compliance = k as f64 * 0.0625;
            row.lambda = seed;
            rows.push(row);
        }
        friction.push(0.5);
    }
    (inverse, free, rows, friction)
}

#[test]
fn chrono_controls_best_iterate_and_history() {
    let csv = include_str!("solver-bb.csv");
    assert_eq!(csv.lines().count(), 69);
    assert_eq!(Bb::chrono_default().tolerance, 0.);
    assert_eq!(Bb::chrono_default().solver_type(), "BARZILAIBORWEIN");
    assert_eq!(
        BbOptions::default(),
        BbOptions {
            armijo_window: 10,
            armijo_backtrace: 3,
            record_violation: false,
        }
    );
    for (case, line) in csv.lines().enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        let scene = data[0] as usize;
        let (inverse, free, mut rows, friction) = problem(scene);
        let solver = Bb {
            warm_start: data[1] != 0.,
            precondition: data[2] != 0.,
            max_iterations: data[3] as usize,
            tolerance: data[4],
        };
        let options = BbOptions {
            armijo_window: data[5] as usize,
            armijo_backtrace: data[6] as usize,
            record_violation: true,
        };
        let (s, h) = solver
            .solve_chrono(&inverse, &free, &mut rows, &friction, options)
            .unwrap();
        let h = h.unwrap();
        assert_eq!(s.iterations, data[7] as usize, "case {case}");
        assert_eq!(s.converged, data[9] < solver.tolerance);
        assert_eq!(h.violation.len(), solver.max_iterations);
        assert_eq!(h.delta_lambda.len(), solver.max_iterations);
        assert!(h.violation[..s.iterations].windows(2).all(|w| w[0] >= w[1]));
        let actual: Vec<_> = [s.residual, s.relative_residual]
            .into_iter()
            .chain(s.velocity)
            .chain(rows.iter().map(|r| r.lambda))
            .chain(h.violation)
            .chain(h.delta_lambda)
            .collect();
        assert_eq!(actual.len(), data.len() - 8);
        for (k, (&x, &y)) in actual.iter().zip(&data[8..]).enumerate() {
            assert!(
                (x - y).abs() <= 1e-12 * y.abs().max(1.),
                "case {case}, field {k}: {x} vs {y}"
            );
        }
    }
}

#[test]
fn failed_trials_leave_the_descriptor_intact() {
    let (inverse, free, mut rows, friction) = problem(3);
    let original: Vec<_> = rows.iter().map(|r| r.lambda).collect();
    let solver = Bb {
        warm_start: true,
        ..Bb::chrono_default()
    };
    let options = BbOptions::default();
    for bad in [
        BbOptions {
            armijo_window: i32::MAX as usize + 1,
            ..options
        },
        BbOptions {
            armijo_backtrace: 257,
            ..options
        },
    ] {
        assert!(matches!(
            solver.solve_chrono(&inverse, &free, &mut rows, &friction, bad),
            Err(SolveError::InvalidSettings)
        ));
    }
    assert!(matches!(
        solver.solve_chrono(&inverse, &[1e200; 6], &mut rows, &friction, options),
        Err(SolveError::NumericalOverflow)
    ));
    assert!(matches!(
        solver.solve_chrono(&[0.; 6], &free, &mut rows, &friction, options),
        Err(SolveError::SingularConstraint(_))
    ));
    assert_eq!(original, rows.iter().map(|r| r.lambda).collect::<Vec<_>>());
    assert!(solver
        .solve_chrono(&inverse, &free, &mut rows, &friction, options)
        .unwrap()
        .1
        .is_none());
}
