//! Non-diagonal inverse inertia and mixed ADMM.
#[path = "common/admm.rs"]
pub mod admm;

#[test]
fn coupled_body_reactions() {
    admm::replay(include_str!("solver-blocks.csv"), admm::Fixture::Blocks);
}

use chrono_rs::solver::{Admm, AdmmOptions, Constraint, SolveError};

#[test]
fn sparse_rows_see_the_full_inverse_mass_column() {
    // In row order the regularized Schur matrix is
    // [2.5, 0, .5; 0, .75, 0; .5, 0, 1.5] with RHS [1, 3, 2].
    // The middle row must not inherit scratch data from the first.
    let mut rows = [0, 2, 1].map(|i| Constraint::bilateral(vec![(i, 1.)], 0.));
    let solver = Admm {
        max_iterations: 1,
        sigma: 0.,
        ..Default::default()
    };
    let blocks: &[&[f64]] = &[&[2., 0.5, 0.5, 1.], &[0.25]];
    let options = AdmmOptions {
        rho_bilaterals: 0.5,
        ..Default::default()
    };
    let out = solver
        .solve_blocks(blocks, &[-1., -2., -3.], &mut rows, &[], options)
        .unwrap();
    for (row, expected) in rows.iter().zip([1. / 7., 4., 9. / 7.]) {
        assert!((row.lambda - expected).abs() < 1e-14);
    }
    for (value, expected) in out.velocity.iter().zip([-1. / 14., -9. / 14., -2.]) {
        assert!((value - expected).abs() < 1e-14);
    }
    assert_eq!(out.iterations, 1);
    assert!(!out.converged);
    let empty = solver
        .solve_blocks(blocks, &[1., 2., 3.], &mut [], &[], options)
        .unwrap();
    assert_eq!(empty.velocity, [1., 2., 3.]);
    assert_eq!(empty.iterations, 0);
    assert!(empty.converged);
}

#[test]
fn reject_invalid_blocks_and_preserve_all_previous_reactions() {
    let solver = Admm::default();
    let mut rows = [0, 1].map(|i| Constraint::bilateral(vec![(i, 1.)], 0.));
    rows[0].lambda = 3.;
    rows[1].lambda = -4.;
    let options = AdmmOptions {
        precondition: true,
        warm_velocity: Some(&[1., -1.]),
        ..Default::default()
    };
    let malformed: &[&[&[f64]]] = &[
        &[],
        &[&[]],
        &[&[1.]],
        &[&[1.], &[1.], &[1.]],
        &[&[1., 2., 3.]],
        &[&[1., 1., 0., 1.]],
        &[&[1., 1., 1., 1.]],
        &[&[1., 2., 2., 1.]],
        &[&[1.], &[f64::INFINITY]],
    ];
    for blocks in malformed {
        assert_eq!(
            solver
                .solve_blocks(blocks, &[0.; 2], &mut rows, &[], options)
                .unwrap_err(),
            SolveError::InvalidState
        );
        assert_eq!(rows.each_ref().map(|r| r.lambda), [3., -4.]);
    }
    assert_eq!(
        solver
            .solve_blocks(&[&[1.], &[1e200]], &[0.; 2], &mut rows, &[], options)
            .unwrap_err(),
        SolveError::NumericalOverflow
    );
    assert_eq!(rows.each_ref().map(|r| r.lambda), [3., -4.]);
}

#[test]
fn contact_impulse_reaches_an_unconstrained_axis() {
    let blocks: &[&[f64]] = &[&[2., 0.5, 0.5, 1.], &[1.], &[1.]];
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(2, 1.)], 0.),
        Constraint::bilateral(vec![(3, 1.)], 0.),
    ];
    let solver = Admm {
        max_iterations: 1,
        sigma: 0.,
        ..Default::default()
    };
    let options = AdmmOptions {
        precondition: true,
        ..Default::default()
    };
    let out = solver
        .solve_blocks(blocks, &[-1., 0., 0., 0.], &mut rows, &[0.4], options)
        .unwrap();
    // Average contact diagonal (2+1+1)/3. No Jacobian refers to axis 1.
    let normal = 1. / (2. + 0.1 * 3. / 4.);
    assert!((rows[0].lambda - normal).abs() < 1e-14);
    assert!((out.velocity[1] - 0.5 * normal).abs() < 1e-14);
}
