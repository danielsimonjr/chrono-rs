//! ChSolverADMM diagonal preconditioning and descriptor warm starts.
#[path = "common/admm.rs"]
pub mod admm;

#[test]
fn preconditioned_cpp_reactions() {
    admm::replay(
        include_str!("solver-precondition.csv"),
        admm::Fixture::Precondition,
    );
}

use chrono_rs::solver::{Admm, AdmmOptions, Constraint, SolveError};

#[test]
fn scaled_dual_and_impulse_from_a_previous_descriptor() {
    // The stored velocity and impulse need not be consistent with the new
    // force. Here the physical dual is -(.75 + .125 + .25 * -2) = -.375.
    let solver = Admm {
        max_iterations: 1,
        adaptive: false,
        sigma: 0.25,
        ..Default::default()
    };
    for nesterov in [false, true] {
        let mut row = Constraint::bilateral(vec![(0, 1.)], 0.125);
        row.compliance = 0.25;
        row.lambda = -2.;
        let mut rows = [row];
        let options = AdmmOptions {
            precondition: true,
            nesterov,
            rho_bilaterals: 0.5,
            warm_velocity: Some(&[0.75]),
        };
        let out = solver
            .solve_with_options(&[3.75], &[0.25], &mut rows, &[], options)
            .unwrap();
        // S² = 4, so rho + sigma adds .75 / 4 in physical coordinates.
        // Nesterov projects first, shifting z by S² * y / rho = -3.
        let z = if nesterov { -5. } else { -2. };
        let impulse = (0.75 * z / 4.) / (4. + 0.75 / 4.);
        let primal = if nesterov { impulse - z } else { 3. };
        let change = 0.5 * (impulse + 2.) / 4.;
        let dual = if nesterov { change } else { 0.375 - change };
        assert!((rows[0].lambda - impulse).abs() < 1e-14);
        assert!((out.velocity[0] - 0.25 - 3.75 * impulse).abs() < 1e-14);
        assert!((out.primal - primal).abs() < 1e-14);
        assert!((out.dual - dual).abs() < 1e-14);
    }
}

#[test]
fn zero_tangents_share_the_normal_scale_and_failed_solves_are_atomic() {
    let mut rows = [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![], 0.),
        Constraint::bilateral(vec![], 0.),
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
        .solve_with_options(&[12.], &[-1.], &mut rows, &[0.4], options)
        .unwrap();
    let impulse = 1. / (12. + 0.1 / 4.);
    assert!((rows[0].lambda - impulse).abs() < 1e-14);
    assert!((out.dual - 0.1 * impulse / 4.).abs() < 1e-14);
    let saved = rows.each_ref().map(|r| r.lambda);
    for (mass, error) in [
        (0., SolveError::SingularConstraint(0)),
        (1e200, SolveError::NumericalOverflow),
    ] {
        assert_eq!(
            solver
                .solve_with_options(&[mass], &[-1.], &mut rows, &[0.4], options)
                .unwrap_err(),
            error
        );
        assert_eq!(rows.each_ref().map(|r| r.lambda), saved);
    }
}
