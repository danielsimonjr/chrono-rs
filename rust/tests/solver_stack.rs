//! Cold replay of the demo_MBS_convergence descriptor from solver-stack.sh.
use chrono_rs::solver::{Apgd, Bb, Constraint};

#[test]
fn sphere_stack() {
    let mut snapshots = Vec::new();
    for line in include_str!("solver-stack.csv").lines() {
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
        for case in 0..12 {
            let mut rows = rows.clone();
            let (method, max_iterations, tolerance) = (next() as usize, next() as usize, next());
            let (expected_iterations, expected_error, expected_stop) =
                (next() as usize, next(), next());
            let (iterations, error, stop, converged, v) = if method == 0 {
                let s = Apgd {
                    max_iterations,
                    tolerance,
                    warm_start: false,
                }
                .solve_archived(&inverse, &free, &mut rows, 0, &vec![[mu, 0., 0.]; m / 3])
                .unwrap();
                (
                    s.iterations,
                    s.residual,
                    s.residual,
                    s.converged,
                    s.velocity,
                )
            } else {
                let s = Bb {
                    max_iterations,
                    tolerance,
                    warm_start: false,
                    precondition: method == 1,
                }
                .solve_chrono_contacts(&inverse, &free, &mut rows, &friction)
                .unwrap();
                (
                    s.iterations,
                    s.residual,
                    s.relative_residual,
                    s.converged,
                    s.velocity,
                )
            };
            assert_eq!(method, case / 4);
            assert_eq!(iterations, expected_iterations, "step {step}, case {case}");
            assert_eq!(converged, expected_stop < tolerance);
            assert!((error - expected_error).abs() < 1e-14);
            assert!((stop - expected_stop).abs() < 1e-14);
            assert_eq!(v.len(), n);
            for x in v.into_iter().chain(rows.iter().map(|row| row.lambda)) {
                let expected = next();
                assert!(
                    (x - expected).abs() < 1e-12,
                    "step {step}, case {case}: {x} vs {expected}"
                );
            }
            for [n, u, v] in rows.as_chunks::<3>().0 {
                assert!(u.lambda.hypot(v.lambda) <= mu * n.lambda + 1e-12);
            }
        }
        assert_eq!(values.next(), None);
    }
    assert_eq!(snapshots, [1, 4]);
}

#[test]
fn warm_contact_probes_and_failure_rollback() {
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(1, 1.)], 0.),
        Constraint::bilateral(vec![(2, 1.)], 0.),
    ];
    rows[0].lambda = 1.;
    let mut solver = Bb {
        warm_start: true,
        max_iterations: 4,
        tolerance: 0.,
        precondition: true,
    };
    let mut run =
        |solver: Bb, d: &[f64]| solver.solve_chrono_contacts(d, &[-1., 0., 0.], &mut rows, &[0.4]);
    let exact = run(solver, &[1., 0., 0.]).unwrap();
    assert_eq!(exact.iterations, 4);
    assert_eq!(exact.residual, 0.);
    assert!(!exact.converged);
    solver.tolerance = 1e-6;
    assert_eq!(run(solver, &[1., 0., 0.]).unwrap().iterations, 1);
    assert!(run(solver, &[0.; 3]).is_err());
    assert_eq!(rows.map(|r| r.lambda), [1., 0., 0.]);
}
