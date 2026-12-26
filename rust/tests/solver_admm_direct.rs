//! ChSolverADMM with the direct solver of the caller: replay of solver-admm-direct.sh.
use chrono_rs::solver::{
    Admm, AdmmMass, AdmmOptions, AdmmStepPolicy, AdmmSteps, Constraint, DirectKind, DirectLs,
};

/// Largest errors 7.4e-13 of the velocities and impulses, and 2.6e-12 of the matrix diagonal and the unknowns.
const BOUND: f64 = 5e-12;

fn steps(adaptive: bool) -> AdmmSteps {
    AdmmSteps {
        policy: if adaptive {
            AdmmStepPolicy::BalancedFast
        } else {
            AdmmStepPolicy::None
        },
        ..Default::default()
    }
}

#[test]
fn engines_match_chrono() {
    let mut largest = [0_f64; 2];
    let mut cases = 0;
    for line in include_str!("solver-admm-direct.csv").lines() {
        let mut values = line.split(',').map(|s| s.parse::<f64>().unwrap());
        let mut next = || values.next().unwrap();
        let (_, n, m, mu) = (next(), next() as usize, next() as usize, next());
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
        for _ in 0..16 {
            let kind = [DirectKind::SparseLu, DirectKind::SparseQr][next() as usize];
            let precondition = next() != 0.;
            let mode = next() as usize;
            let solver = Admm {
                max_iterations: 40,
                primal_tolerance: 1e-4,
                dual_tolerance: 1e-4,
                ..Default::default()
            };
            let options = AdmmOptions {
                nesterov: mode >= 2,
                precondition,
                ..Default::default()
            };
            let mut engine = DirectLs::new(kind);
            let mut rows = rows.clone();
            let mass = AdmmMass::Diagonal(&inverse);
            let steps = steps(mode % 2 == 1);
            let solution = solver
                .solve_with_engine(
                    &mut engine,
                    mass,
                    &free,
                    &mut rows,
                    &friction,
                    options,
                    steps,
                )
                .unwrap();
            let errors = [next(), next()];
            assert!((solution.primal - errors[0]).abs() < BOUND);
            assert!((solution.dual - errors[1]).abs() < BOUND);
            assert_eq!(engine.setup_calls(), next() as u32);
            assert_eq!(engine.solve_calls(), next() as u32);
            assert_eq!(engine.solve_calls() as usize, solution.iterations);
            let mut check = |k: usize, x: f64| {
                let error = (x - next()).abs();
                largest[k] = largest[k].max(error);
                assert!(error < BOUND, "case {cases}: {error}");
            };
            for x in solution.velocity.iter().copied() {
                check(0, x);
            }
            for row in &rows {
                check(0, row.lambda);
            }
            let matrix = engine.matrix().unwrap();
            assert_eq!(matrix.rows(), n + m);
            for (i, j, value, _) in matrix.entries() {
                if i == j {
                    check(1, value);
                }
            }
            for &x in engine.solution() {
                check(1, x);
            }
            cases += 1;
        }
        assert_eq!(values.next(), None);
    }
    assert_eq!(cases, 32);
    println!("ADMM engines: {cases} solves, largest errors {largest:?}");
}

// Two coupled mass blocks, a lock, a contact and a fixed DOF: the KKT system gives the result of the Schur system.
#[test]
fn an_engine_gives_the_result_of_the_schur_system() {
    let free = [0.3, -2., 0.4, 0.7, -0.1];
    let contact = || {
        vec![
            Constraint::bilateral(vec![(0, 1.), (3, -1.)], 0.05),
            Constraint::unilateral(vec![(1, 1.), (4, 0.5)], -0.1),
            Constraint::bilateral(vec![(2, 1.), (3, 0.3)], 0.),
            Constraint::bilateral(vec![(0, 0.2), (4, 1.)], 0.),
        ]
    };
    let block = [2., 0.5, 0.1, 0.5, 1., 0.2, 0.1, 0.2, 1.5];
    let second = [1., -0.3, -0.3, 0.8];
    let blocks: [&[f64]; 2] = [&block, &second];
    let solver = Admm {
        max_iterations: 200,
        ..Default::default()
    };
    for mass in [
        AdmmMass::Blocks(&blocks),
        AdmmMass::Diagonal(&[2., 1., 0., 1.5, 0.8]),
    ] {
        for precondition in [false, true] {
            let options = AdmmOptions {
                precondition,
                rho_bilaterals: 0.1,
                ..Default::default()
            };
            let mut plain = contact();
            let (expected, _) = solver
                .solve_recorded(mass, &free, &mut plain, &[0.4], options, steps(true))
                .unwrap();
            let mut rows = contact();
            let mut engine = DirectLs::new(DirectKind::SparseLu);
            let result = solver
                .solve_with_engine(
                    &mut engine,
                    mass,
                    &free,
                    &mut rows,
                    &[0.4],
                    options,
                    steps(true),
                )
                .unwrap();
            assert!(result.converged && expected.converged);
            assert_eq!(result.iterations, expected.iterations);
            for (a, b) in result.velocity.iter().zip(&expected.velocity) {
                assert!((a - b).abs() < 1e-12, "{a} {b}");
            }
            for (a, b) in rows.iter().zip(&plain) {
                assert!((a.lambda - b.lambda).abs() < 1e-12);
            }
            // The first unknowns of the engine are the velocities of the last iteration.
            for (a, b) in engine.solution().iter().zip(&result.velocity) {
                assert!((a - b).abs() < 1e-12, "{a} {b}");
            }
        }
    }
}

#[test]
fn a_refused_solve_keeps_the_impulses() {
    let mut rows = [Constraint::bilateral(vec![(0, 1.)], 0.)];
    rows[0].lambda = 0.25;
    let mut engine = DirectLs::new(DirectKind::SparseLu);
    let solver = Admm::default();
    let mut solve = |engine: &mut DirectLs, free: f64| {
        let mass = AdmmMass::Diagonal(&[1.]);
        let options = AdmmOptions::default();
        let result =
            solver.solve_with_engine(engine, mass, &[free], &mut rows, &[], options, steps(false));
        (result.is_ok(), rows[0].lambda)
    };
    assert_eq!(solve(&mut engine, f64::NAN), (false, 0.25));
    assert_eq!(engine.setup_calls(), 0);
    // An engine without room for the factors refuses, and works again with room.
    engine.set_max_entries(1).unwrap();
    assert_eq!(solve(&mut engine, 1.), (false, 0.25));
    engine.set_max_entries(100).unwrap();
    let (ok, lambda) = solve(&mut engine, 1.);
    assert!(ok && (lambda + 1.).abs() < 1e-5);
}
