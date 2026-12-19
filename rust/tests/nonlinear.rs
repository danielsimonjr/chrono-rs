//! Nonlinear HHT integration checked against dense linear dynamics and
//! direct force balance at consecutive endpoints.
use chrono_rs::{
    linear::LinearError,
    newmark::Newmark,
    nonlinear::{Network, Options, Spring},
};

const X0: [f64; 2] = [0.2, -0.15];
const V0: [f64; 2] = [-0.35, 0.25];
const F0: [f64; 2] = [3., -1.];
const MASSES: [f64; 2] = [2., 1.5];
const TOLERANCE: f64 = 1e-10;

fn initialized(alpha: f64, nonlinear: bool, max_iterations: usize) -> Network {
    let springs = vec![
        Spring {
            a: 0,
            b: None,
            stiffness: 10.,
            cubic: if nonlinear { 80. } else { 0. },
            damping: 1.8,
        },
        Spring {
            a: 1,
            b: None,
            stiffness: 4.,
            cubic: 0.,
            damping: 1.,
        },
        Spring {
            a: 1,
            b: Some(0),
            stiffness: 4.,
            cubic: if nonlinear { 120. } else { 0. },
            damping: 0.4,
        },
    ];
    let options = Options {
        hht_alpha: alpha,
        tolerance: TOLERANCE,
        max_iterations,
    };
    let mut model = Network::new(MASSES.to_vec(), springs, options).unwrap();
    model.initialize(&X0, &V0, &F0).unwrap();
    model
}

#[test]
fn linear_limit_matches_dense_rayleigh_damped_integration() {
    let dt = 0.0625;
    for alpha in [0., -0.2, -1. / 3.] {
        // C = 0.4 M + 0.1 K, including the off-diagonal dashpot.
        let mut dense = Newmark::with_hht(
            vec![14., -4., -4., 8.],
            vec![2., 0., 0., 1.5],
            0.4,
            0.1,
            dt,
            alpha,
        )
        .unwrap();
        dense.initialize(&X0, &V0, &F0).unwrap();
        let mut model = initialized(alpha, false, 1);
        for load in [[-4., 7.], [0., 0.], [2., -1.], [0.25, 6.]]
            .into_iter()
            .cycle()
            .take(64)
        {
            dense.step(&load).unwrap();
            model.step(dt, &load).unwrap();
            let state = model.state();
            assert_eq!(state.time, dense.time());
            assert!(state.iterations <= 1 && state.residual <= TOLERANCE);
            for (actual, expected) in [
                (&state.displacement, dense.displacement()),
                (&state.velocity, dense.velocity()),
                (&state.acceleration, dense.acceleration()),
            ] {
                assert_eq!(actual.len(), expected.len());
                for (x, y) in actual.iter().zip(expected) {
                    assert!((x - y).abs() < 1e-11, "{x} vs {y}");
                }
            }
        }
    }
}

fn force(x: &[f64], v: &[f64], load: [f64; 2]) -> [f64; 2] {
    let stretch = x[1] - x[0];
    let coupling = 4. * stretch + 120. * stretch.powi(3) + 0.4 * (v[1] - v[0]);
    [
        load[0] - 10. * x[0] - 80. * x[0].powi(3) - 1.8 * v[0] + coupling,
        load[1] - 4. * x[1] - v[1] - coupling,
    ]
}

#[test]
fn cubic_springs_satisfy_weighted_equilibrium_with_variable_steps_and_loads() {
    let alpha = -0.25;
    let mut model = initialized(alpha, true, 16);
    let mut previous = force(&X0, &V0, F0);
    for i in 0..2 {
        assert!((MASSES[i] * model.state().acceleration[i] - previous[i]).abs() < 1e-12);
    }
    let mut time = 0.;
    let mut largest_count = 0;
    for (dt, load) in [
        (0.1, [-8., 7.]),
        (0.025, [1., 0.]),
        (0.2, [20., -12.]),
        (0.04, [-2., 3.]),
    ] {
        model.step(dt, &load).unwrap();
        time += dt;
        let state = model.state();
        assert_eq!(state.time, time);
        let current = force(&state.displacement, &state.velocity, load);
        let mut residual = 0_f64;
        for i in 0..2 {
            let net = (1. + alpha) * current[i] - alpha * previous[i];
            residual = residual.max((MASSES[i] * state.acceleration[i] - net).abs());
        }
        assert!(residual <= TOLERANCE + 1e-13);
        assert!((state.residual - residual).abs() < 1e-13);
        largest_count = largest_count.max(state.iterations);
        previous = current;
    }
    assert!(largest_count > 1);
}

#[test]
fn failed_newton_step_rolls_back_state_diagnostics_and_force_history() {
    let mut control = initialized(-0.2, true, 1);
    let mut trial = initialized(-0.2, true, 1);
    for model in [&mut trial, &mut control] {
        model.step(1e-5, &[7., 3.]).unwrap();
    }
    let load = [1000., -400.];
    // One tangent correction cannot resolve this large nonlinear increment.
    assert_eq!(trial.step(0.1, &load), Err(LinearError::NoConvergence));
    assert_eq!(trial.state(), control.state());
    assert_eq!(trial.step(0., &load), Err(LinearError::InvalidInput));
    assert_eq!(
        trial.step(1e-5, &[f64::NAN, 0.]),
        Err(LinearError::InvalidInput)
    );
    assert_eq!(trial.state(), control.state());
    // Retry the same load at a shorter step. A corrupted prior force would
    // change the acceleration even if the visible vectors were restored.
    for next in [load, [3., -2.]] {
        trial.step(1e-5, &next).unwrap();
        control.step(1e-5, &next).unwrap();
        assert_eq!(trial.state(), control.state());
    }
}

#[test]
fn bisected_ramp_commits_only_after_both_halves_converge() {
    let model = |tolerance| {
        Network::new(
            vec![1.],
            vec![Spring {
                a: 0,
                b: None,
                stiffness: 0.,
                cubic: 1.,
                damping: 0.,
            }],
            Options {
                hht_alpha: 0.,
                max_iterations: 1,
                tolerance,
            },
        )
        .unwrap()
    };
    let mut manual = model(0.005);
    let mut ramp = manual.clone();
    assert_eq!(ramp.step(1., &[1.]), Err(LinearError::NoConvergence));
    assert_eq!(ramp.step_ramp(1., &[1.], 1), Ok(2));
    manual.step(0.5, &[0.5]).unwrap();
    manual.step(0.5, &[1.]).unwrap();
    assert_eq!(ramp.state(), manual.state());
    let mut strict = model(1e-4);
    let mut reference = strict.clone();
    reference.step(0.5, &[0.5]).unwrap();
    assert_eq!(reference.step(0.5, &[1.]), Err(LinearError::NoConvergence));
    let before = strict.state().clone();
    assert_eq!(
        strict.step_ramp(1., &[1.], 1),
        Err(LinearError::NoConvergence)
    );
    assert_eq!(strict.state(), &before);
    assert!(strict.step_ramp(1., &[1.], 6).unwrap() > 2);
}
