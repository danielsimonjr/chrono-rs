//! ChSolverADMM on two moving bodies with a spherical joint and optional floor.
use chrono_rs::solver::{Admm, AdmmOptions, Constraint};

pub fn replay(csv: &str, precondition: bool, blocks: bool) {
    let cases = csv.lines();
    assert_eq!(
        cases.clone().count(),
        if blocks {
            8
        } else if precondition {
            4
        } else {
            3
        }
    );
    let epsilon = if precondition || blocks { 1e-11 } else { 1e-9 };
    for (scene, line) in cases.enumerate() {
        let precondition = precondition || scene >= 4;
        let mut values = line.split(',').map(|s| s.parse::<f64>().unwrap());
        let mut next = || values.next().unwrap();
        assert_eq!(next(), scene as f64);
        let (n, m, contacts) = (next() as usize, next() as usize, next() as usize);
        assert_eq!(n, 12);
        assert_eq!(contacts, [0, 1, 1, 2][scene % 4]);
        assert_eq!(m, 3 + 3 * contacts);
        let friction = vec![next(); contacts];
        let rho_b = next();
        let mass_words = if blocks { 2 * 36 } else { n };
        let inverse: Vec<_> = (0..mass_words).map(|_| next()).collect();
        let matrices: Vec<_> = inverse
            .as_chunks::<36>()
            .0
            .iter()
            .map(|m| m.as_slice())
            .collect();
        if blocks {
            assert!(matrices.iter().all(|m| m[3 * 6 + 4].abs() > 0.));
        }
        let free: Vec<_> = (0..n).map(|_| next()).collect();
        let rows: Vec<_> = (0..m)
            .map(|i| {
                let (bias, compliance) = (next(), next());
                let j = (0..n).map(|k| (k, next())).collect();
                let mut row = if i >= 3 && i % 3 == 0 {
                    Constraint::unilateral(j, bias)
                } else {
                    Constraint::bilateral(j, bias)
                };
                row.compliance = compliance;
                row
            })
            .collect();
        for trial in 0..12 {
            let mode = next() as usize;
            assert_eq!(mode, trial / 3);
            let limit = next() as usize;
            let tolerance = next();
            let iterations = next() as usize;
            let solver = Admm {
                max_iterations: limit,
                primal_tolerance: tolerance,
                dual_tolerance: tolerance,
                adaptive: mode % 2 == 1,
                ..Default::default()
            };
            let mut rows = rows.clone();
            let options = AdmmOptions {
                nesterov: mode >= 2,
                precondition,
                rho_bilaterals: rho_b,
                warm_velocity: None,
            };
            let out = if blocks {
                solver.solve_blocks(&matrices, &free, &mut rows, &friction, options)
            } else if precondition {
                solver.solve_with_options(&inverse, &free, &mut rows, &friction, options)
            } else {
                match (mode >= 2, scene) {
                    (false, 2) => solver.solve_mixed(&inverse, &free, &mut rows, &friction, rho_b),
                    (true, 2) => {
                        solver.solve_nesterov_mixed(&inverse, &free, &mut rows, &friction, rho_b)
                    }
                    (false, _) => solver.solve_contacts(&inverse, &free, &mut rows, &friction),
                    (true, _) => {
                        solver.solve_nesterov_contacts(&inverse, &free, &mut rows, &friction)
                    }
                }
            }
            .unwrap();
            assert_eq!(out.iterations, iterations, "scene {scene}, trial {trial}");
            assert_eq!(out.converged, tolerance > 0.);
            let expected_cold: Vec<_> = (0..2 + n + m).map(|_| next()).collect();
            for (field, v) in [out.primal, out.dual]
                .into_iter()
                .chain(out.velocity.iter().copied())
                .chain(rows.iter().map(|r| r.lambda))
                .enumerate()
            {
                let expected = expected_cold[field];
                assert!(
                    (v - expected).abs() < epsilon,
                    "scene {scene}, trial {trial} field {field}: {v} vs {expected}"
                );
            }
            let mut changed = free.clone();
            let impulse = next();
            if blocks {
                // The applied angular impulse affects all three rotation axes.
                for (k, v) in changed[..6].iter_mut().enumerate() {
                    *v += impulse * matrices[0][k * 6 + 3];
                }
            } else {
                changed[0] += impulse * inverse[0];
            }
            let warm = Admm {
                max_iterations: next() as usize,
                primal_tolerance: 0.,
                dual_tolerance: 0.,
                ..solver
            };
            let solve = if mode >= 2 {
                Admm::solve_nesterov_warm
            } else {
                Admm::solve_warm
            };
            let reference: Vec<_> = (0..2 + n + m).map(|_| next()).collect();
            // Compare both the exact C++ seed and a fully chained solve.
            // Nesterov projects y / rho_b before solving, amplifying tiny
            // differences in the previous velocity with the default rho_b.
            for replay in [true, false] {
                let mut prior = rows.clone();
                let velocity = if replay {
                    for (row, &lambda) in prior.iter_mut().zip(&expected_cold[2 + n..]) {
                        row.lambda = lambda;
                    }
                    &expected_cold[2..2 + n]
                } else {
                    &out.velocity
                };
                let restart = AdmmOptions {
                    warm_velocity: Some(velocity),
                    ..options
                };
                let repeated = if blocks {
                    warm.solve_blocks(&matrices, &changed, &mut prior, &friction, restart)
                } else if precondition {
                    warm.solve_with_options(&inverse, &changed, &mut prior, &friction, restart)
                } else {
                    solve(
                        &warm, &inverse, &changed, &mut prior, &friction, rho_b, velocity,
                    )
                }
                .unwrap();
                assert_eq!(repeated.iterations, 6);
                assert!(!repeated.converged);
                let tolerance = if !replay && mode >= 2 && rho_b < 1e-6 {
                    1e-7
                } else {
                    epsilon
                };
                for (field, v) in [repeated.primal, repeated.dual]
                    .into_iter()
                    .chain(repeated.velocity)
                    .chain(prior.iter().map(|r| r.lambda))
                    .enumerate()
                {
                    let expected = reference[field];
                    assert!(
                        (v - expected).abs() < tolerance,
                        "warm scene {scene}, trial {trial} field {field}: {v} vs {expected}"
                    );
                }
            }
        }
        assert_eq!(values.next(), None);
    }
}
