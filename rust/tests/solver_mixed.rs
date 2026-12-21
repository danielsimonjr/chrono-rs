//! ChSolverADMM on two moving bodies with a spherical joint and optional floor.
use chrono_rs::solver::{Admm, Constraint};

#[path = "common/admm.rs"]
pub mod admm;

#[test]
fn mixed_cpp_reactions() {
    admm::replay(include_str!("solver-mixed.csv"), admm::Fixture::Mixed);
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
