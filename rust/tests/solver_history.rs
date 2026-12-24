//! Iteration diagnostics and post-solve ChSystemDescriptor checks.
use chrono_rs::solver::{
    evaluate_descriptor, Admm, AdmmMass, AdmmOptions, AdmmSteps, Constraint, SolveError,
};

fn compare(actual: &[f64], reference: &[f64], case: usize) {
    assert_eq!(actual.len(), reference.len());
    for (i, (&x, &y)) in actual.iter().zip(reference).enumerate() {
        assert!((x - y).abs() < 1e-11, "case {case}, field {i}: {x} vs {y}");
    }
}

#[test]
fn replay_histories_and_descriptor_violations() {
    let csv = include_str!("solver-history.csv");
    assert_eq!(csv.lines().count(), 22);
    let mut previous = Vec::new();
    for (case, line) in csv.lines().enumerate() {
        let data: Vec<_> = line.split(',').map(|s| s.parse::<f64>().unwrap()).collect();
        let mut at = 0;
        let mut read = |n: usize| {
            at += n;
            &data[at - n..at]
        };
        let header = read(8);
        let (mode, tick, mask) = (header[0] as usize, header[1] as usize, header[2] as u32);
        assert_eq!((mode, tick), (case / 11, case % 11));
        let (n, m) = (header[3] as usize, header[4] as usize);
        let contacts = mask.count_ones() as usize;
        assert_eq!((n, m), (12, 3 + 3 * contacts));
        let friction = vec![header[5]; contacts];
        let max_iterations = header[7] as usize;
        let inverse = read(n);
        let free = read(n);
        let mut rows: Vec<_> = (0..m)
            .map(|i| {
                let fields = read(3 + n);
                let j = fields[3..].iter().copied().enumerate().collect();
                let mut row = if i >= 3 && i % 3 == 0 {
                    Constraint::unilateral(j, fields[1])
                } else {
                    Constraint::bilateral(j, fields[1])
                };
                row.compliance = fields[2];
                row
            })
            .collect();
        for (row, &value) in rows.iter_mut().zip(read(m)) {
            row.lambda = value;
        }
        let errors = read(2);
        let velocity = read(n);
        let lambda = read(m);
        let parameters = read(6);
        let solver = Admm {
            max_iterations,
            rho: parameters[0],
            sigma: parameters[1],
            primal_tolerance: parameters[2],
            dual_tolerance: parameters[3],
            ..Default::default()
        };
        let options = AdmmOptions {
            nesterov: mode == 1,
            precondition: true,
            rho_bilaterals: header[6],
            warm_velocity: (tick > 0).then_some(previous.as_slice()),
        };
        let mut plain = rows.clone();
        let reference = solver
            .solve_with_options(inverse, free, &mut plain, &friction, options)
            .unwrap();
        let blocks: Vec<_> = inverse.iter().map(std::slice::from_ref).collect();
        let mass = if tick % 2 == 0 {
            AdmmMass::Diagonal(inverse)
        } else {
            AdmmMass::Blocks(&blocks)
        };
        let (out, history) = solver
            .solve_recorded(
                mass,
                free,
                &mut rows,
                &friction,
                options,
                AdmmSteps::default(),
            )
            .unwrap();
        assert_eq!(out.velocity, reference.velocity);
        assert_eq!(out.iterations, parameters[4] as usize, "case {case}");
        assert_eq!(
            out.converged,
            errors[0] < parameters[2] && errors[1] < parameters[3]
        );
        compare(&[out.primal, out.dual], errors, case);
        assert_eq!(errors[1], parameters[5]);
        compare(&out.velocity, velocity, case);
        compare(
            &rows.iter().map(|r| r.lambda).collect::<Vec<_>>(),
            lambda,
            case,
        );
        compare(&history.violation, read(max_iterations), case);
        compare(&history.delta_lambda, read(max_iterations), case);
        for values in [history.violation, history.delta_lambda] {
            assert!(values[out.iterations..].iter().all(|&v| v == 0.));
        }
        for unilateral in [false, true] {
            if unilateral {
                let j = data[8 + 2 * n + 3..8 + 3 * n + 3]
                    .iter()
                    .copied()
                    .enumerate()
                    .collect();
                let mut probe = Constraint::unilateral(j, if tick % 2 == 1 { 0.75 } else { -0.75 });
                probe.lambda = 0.375;
                probe.compliance = rows[0].compliance;
                rows[0] = probe;
            }
            let stats = evaluate_descriptor(&out.velocity, &rows, contacts).unwrap();
            compare(&[stats.max_violation, stats.max_feasibility], read(2), case);
            compare(&stats.residuals, read(m), case);
        }
        assert_eq!(at, data.len());
        previous = velocity.to_vec();
    }
}

#[test]
fn recorded_empty_and_exact_solutions_keep_the_full_history_length() {
    let solver = Admm {
        max_iterations: 7,
        ..Default::default()
    };
    for count in [0, 1] {
        let mut rows = vec![Constraint::bilateral(vec![(0, 1.)], 0.); count];
        let (result, history) = solver
            .solve_recorded(
                AdmmMass::Diagonal(&[1.]),
                &[0.],
                &mut rows,
                &[],
                AdmmOptions::default(),
                AdmmSteps::default(),
            )
            .unwrap();
        assert_eq!(result.iterations, count);
        assert_eq!(history.violation, [0.; 7]);
        assert_eq!(history.delta_lambda, [0.; 7]);
    }
}

#[test]
fn scalar_and_friction_diagnostics_use_chrono_modes() {
    let mut rows = [
        Constraint::unilateral(vec![], 4.),
        Constraint::unilateral(vec![], 3.),
        Constraint::bilateral(vec![], 50.),
        Constraint::bilateral(vec![], -90.),
    ];
    rows[0].lambda = 2.;
    rows[0].compliance = 0.5;
    rows[1].lambda = 8.;
    let result = evaluate_descriptor(&[0.], &rows, 1).unwrap();
    assert_eq!(result.max_violation, 3.);
    assert_eq!(result.max_feasibility, 10.);
    assert_eq!(result.residuals, [5., 3., 50., -90.]);
    assert_eq!(
        evaluate_descriptor(&[0.], &rows, 2).unwrap_err(),
        SolveError::InvalidSettings
    );
    rows[0].lambda = f64::MAX;
    assert_eq!(
        evaluate_descriptor(&[0.], &rows, 1).unwrap_err(),
        SolveError::NumericalOverflow
    );
}
