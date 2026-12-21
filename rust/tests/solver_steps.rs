//! Chrono ADMM step adjustment on one or two contacts with coupled inertia.
#[path = "common/admm.rs"]
pub mod admm;

#[test]
fn adjusted_cpp_reactions() {
    admm::replay(include_str!("solver-steps.csv"), admm::Fixture::Steps);
}

use chrono_rs::solver::{Admm, AdmmOptions, AdmmStepPolicy, AdmmSteps, Constraint, SolveError};

fn contact() -> [Constraint; 3] {
    [
        Constraint::unilateral(vec![(0, 1.)], 0.),
        Constraint::bilateral(vec![(1, 1.)], 0.),
        Constraint::bilateral(vec![(2, 1.)], 0.),
    ]
}

#[test]
fn first_trial_cadence_clamp_and_strict_threshold() {
    // Separation projects every BASIC trial to zero. Primal stays positive
    // and dual zero, so the unscaled ratio saturates at max_factor.
    let solver = Admm {
        max_iterations: 4,
        sigma: 0.,
        adaptive: false,
        ..Default::default()
    };
    for (each, threshold, divisor) in [
        (1, 1.5, 1.1 * 1.2 * 1.4 * 1.8),
        (3, 1.5, 1.1 * 1.2 * 1.2 * 1.2),
        (1, 2., 1.1 * 1.1 * 1.1 * 1.1),
    ] {
        let mut rows = contact();
        let steps = AdmmSteps {
            policy: AdmmStepPolicy::BalancedUnscaled,
            each,
            threshold,
            max_factor: 2.,
        };
        let out = solver
            .solve_with_steps(
                &[1.; 3],
                &[1., 0., 0.],
                &mut rows,
                &[0.5],
                AdmmOptions::default(),
                steps,
            )
            .unwrap();
        assert_eq!(out.iterations, 4);
        assert_eq!(out.dual, 0.);
        assert!((rows[0].lambda + 1. / divisor).abs() < 1e-14);
    }
}

#[test]
fn invalid_adjustment_does_not_overwrite_warm_impulses() {
    let solver = Admm {
        dual_tolerance: 0.,
        ..Default::default()
    };
    let mut rows = contact();
    rows[0].lambda = 3.;
    let options = AdmmOptions {
        warm_velocity: Some(&[0.; 3]),
        ..Default::default()
    };
    for steps in [
        AdmmSteps {
            each: 0,
            ..Default::default()
        },
        AdmmSteps {
            each: usize::MAX,
            ..Default::default()
        },
        AdmmSteps {
            threshold: 0.99,
            ..Default::default()
        },
        AdmmSteps {
            threshold: f64::NAN,
            ..Default::default()
        },
        AdmmSteps {
            max_factor: 0.5,
            ..Default::default()
        },
        AdmmSteps {
            max_factor: f64::INFINITY,
            ..Default::default()
        },
        AdmmSteps {
            policy: AdmmStepPolicy::BalancedRange,
            ..Default::default()
        },
    ] {
        assert_eq!(
            solver
                .solve_with_steps(&[1.; 3], &[0.; 3], &mut rows, &[0.5], options, steps)
                .unwrap_err(),
            SolveError::InvalidSettings
        );
        assert_eq!(rows[0].lambda, 3.);
    }
    let steps = AdmmSteps {
        policy: AdmmStepPolicy::BalancedUnscaled,
        ..Default::default()
    };
    let out = solver
        .solve_with_steps(
            &[1.; 3],
            &[0.; 3],
            &mut rows,
            &[0.5],
            AdmmOptions::default(),
            steps,
        )
        .unwrap();
    assert_eq!(out.iterations, solver.max_iterations);
    assert_eq!((out.primal, out.dual), (0., 0.));
}
