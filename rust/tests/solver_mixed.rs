//! ChSolverADMM on two moving bodies with a spherical joint and optional floor.
use chrono_rs::solver::{Admm, Constraint};

#[test]
fn mixed_cpp_reactions() {
    let cases = include_str!("solver-mixed.csv").lines();
    assert_eq!(cases.clone().count(), 3);
    for (scene, line) in cases.enumerate() {
        let mut values = line.split(',').map(|s| s.parse::<f64>().unwrap());
        let mut next = || values.next().unwrap();
        assert_eq!(next(), scene as f64);
        let (n, m, contacts) = (next() as usize, next() as usize, next() as usize);
        assert_eq!(n, 12);
        assert_eq!(m, 3 + 3 * contacts);
        let friction = vec![next(); contacts];
        let rho_b = next();
        let inverse: Vec<_> = (0..n).map(|_| next()).collect();
        let free: Vec<_> = (0..n).map(|_| next()).collect();
        let rows: Vec<_> = (0..m)
            .map(|i| {
                let (bias, compliance) = (next(), next());
                let j = (0..n).map(|k| (k, next())).collect();
                let mut row = if i == 3 {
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
            let out = match (mode >= 2, scene) {
                (false, 2) => solver.solve_mixed(&inverse, &free, &mut rows, &friction, rho_b),
                (true, 2) => {
                    solver.solve_nesterov_mixed(&inverse, &free, &mut rows, &friction, rho_b)
                }
                (false, _) => solver.solve_contacts(&inverse, &free, &mut rows, &friction),
                (true, _) => solver.solve_nesterov_contacts(&inverse, &free, &mut rows, &friction),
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
                    (v - expected).abs() < 1e-9,
                    "scene {scene}, trial {trial} field {field}: {v} vs {expected}"
                );
            }
            let mut changed = free.clone();
            changed[0] += next() * inverse[0];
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
                let repeated = solve(
                    &warm, &inverse, &changed, &mut prior, &friction, rho_b, velocity,
                )
                .unwrap();
                assert_eq!(repeated.iterations, 6);
                assert!(!repeated.converged);
                let tolerance = if !replay && mode >= 2 && rho_b < 1e-6 {
                    1e-7
                } else {
                    1e-9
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

#[test]
fn lock_penalty_and_cohesion_offset() {
    let solver = Admm {
        max_iterations: 1,
        adaptive: false,
        sigma: 0.,
        ..Admm::default()
    };
    let mut rows = vec![Constraint::bilateral(vec![(0, 1.)], 1.)];
    rows[0].compliance = 0.25;
    let result = solver
        .solve_mixed(&[1.], &[0.], &mut rows, &[], 0.5)
        .unwrap();
    assert!((rows[0].lambda + 1. / 1.75).abs() < 1e-14);
    assert!((result.dual - 0.5 / 1.75).abs() < 1e-14);
    // The trailing normal can sustain tensile impulse. Projection must
    // read the cohesion from row 1, not the unbounded lock in row 0.
    rows.push(Constraint::bounded(
        vec![(1, 1.)],
        0.1,
        -0.25,
        f64::INFINITY,
    ));
    rows.extend((2..4).map(|i| Constraint::bilateral(vec![(i, 1.)], 0.)));
    let result = solver
        .solve_mixed(&[1.; 4], &[0.; 4], &mut rows, &[0.4], 0.5)
        .unwrap();
    assert_eq!(result.primal, 0.);
    assert!(rows[1].lambda < 0.);
}

#[test]
fn invalid_lock_preserves_multipliers() {
    let solver = Admm::default();
    let mut rows = [Constraint::bilateral(vec![(0, 1.)], 0.)];
    rows[0].lambda = 2.;
    for penalty in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(solver
            .solve_mixed(&[1.], &[0.], &mut rows, &[], penalty)
            .is_err());
        assert_eq!(rows[0].lambda, 2.);
    }
    for mut bad in [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bounded(vec![(0, 1.)], 0., -1., 1.),
    ] {
        bad.lambda = 0.5;
        assert!(solver
            .solve_contacts(&[1.], &[0.], std::slice::from_mut(&mut bad), &[])
            .is_err());
        assert_eq!(bad.lambda, 0.5);
    }
}

#[test]
fn lock_transfers_support_impulse_to_second_mass() {
    // Two falling masses (1 kg and 2 kg) constrained to the same speed.
    // The floor only touches the first, so the joint must transmit 2 N s
    // to the second and the floor must arrest both momenta (4 N s).
    let solver = Admm {
        max_iterations: 200,
        primal_tolerance: 1e-10,
        dual_tolerance: 1e-10,
        adaptive: false,
        ..Admm::default()
    };
    for solve in [Admm::solve_contacts, Admm::solve_nesterov_contacts] {
        let mut rows = [
            Constraint::bilateral(vec![(0, 1.), (1, -1.)], 0.),
            Constraint::unilateral(vec![(0, 1.)], 0.),
            Constraint::bilateral(vec![(2, 1.)], 0.),
            Constraint::bilateral(vec![(3, 1.)], 0.),
        ];
        let result = solve(
            &solver,
            &[1., 0.5, 1., 1.],
            &[-2., -1., 0., 0.],
            &mut rows,
            &[0.5],
        )
        .unwrap();
        assert!(result.converged);
        assert!(result.velocity.iter().all(|v| v.abs() < 1e-8));
        assert!((rows[0].lambda + 2.).abs() < 1e-8);
        assert!((rows[1].lambda - 4.).abs() < 1e-8);
    }
}

#[test]
fn warm_dual_uses_descriptor_velocity_and_compliance() {
    let solver = Admm {
        max_iterations: 1,
        adaptive: false,
        sigma: 0.,
        ..Admm::default()
    };
    let mut lock = Constraint::bilateral(vec![(0, 1.)], 0.125);
    lock.compliance = 0.25;
    lock.lambda = -2.;
    let mut rows = [lock];
    // y = -(0.75 + .125 - .5), z = -2. The current free velocity
    // differs from the stored descriptor state.
    let first = solver
        .solve_warm(&[1.], &[0.25], &mut rows, &[], 0.5, &[0.75])
        .unwrap();
    let impulse = (-(0.25 + 0.125) + 0.5 * -2. + 0.375) / 1.75;
    assert!((rows[0].lambda - impulse).abs() < 1e-14);
    assert!((first.velocity[0] - 0.25 - impulse).abs() < 1e-14);
    let before = rows[0].lambda;
    for previous in [&[][..], &[f64::NAN], &[1., 2.]] {
        assert!(solver
            .solve_warm(&[1.], &[0.25], &mut rows, &[], 0.5, previous)
            .is_err());
        assert_eq!(rows[0].lambda, before);
    }
    rows[0].lambda = f64::INFINITY;
    assert!(solver
        .solve_nesterov_warm(&[1.], &[0.25], &mut rows, &[], 0.5, &[0.75])
        .is_err());
    assert_eq!(rows[0].lambda, f64::INFINITY);
}
