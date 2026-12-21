// The generalized coordinates use the same constraint equations as LinkMate.
// LinkLock uses a different formulation, so also measure the rate at which
// its discrepancy decreases under timestep refinement.
use chrono_rs::{
    constrained_hht::{Constraint, Hht, Model, SliderPendulum, State},
    linear::LinearError,
};

#[test]
fn slider_com_and_joint_drift_under_refinement() {
    let mut rows = include_str!("slider-hht.csv").lines();
    for stiffness in [10., 1000.] {
        let model = SliderPendulum {
            stiffness,
            ..Default::default()
        };
        let mut previous = None;
        for hz in [128, 256, 512, 1024] {
            let dt = 1. / hz as f64;
            let mut state = model.initial(0., 0.).unwrap();
            let mut samples = Vec::new();
            for i in 1..=2 * hz {
                state = state.step(&model, dt, Hht::default()).unwrap();
                let rows = model.constraints(state.time, &state.position);
                let drift = rows[0].value.hypot(rows[1].value);
                assert!(drift < 2e-13);
                if i == 1 || i % (hz / 32) == 0 {
                    let mut values = state.position.to_vec();
                    values[3] = values[3].sin().atan2(values[3].cos());
                    values.extend(state.velocity);
                    values.extend([drift, model.energy(&state)]);
                    samples.push((state.time, values));
                }
            }
            let mut squared_error = 0.;
            for mate in [false, true] {
                for (sample, (t, values)) in samples.iter().enumerate() {
                    let r: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|s| s.parse().unwrap())
                        .collect();
                    assert_eq!(r.len(), 14);
                    assert_eq!(r[..4], [stiffness, f64::from(mate), dt, *t]);
                    assert!(r[12] < 2e-13);
                    // Lock's error is O(dt²), including the energy difference.
                    for (j, &x) in values.iter().enumerate() {
                        let bound = if mate {
                            2e-9
                        } else if j == 9 {
                            10. * dt * dt
                        } else {
                            4. * dt * dt
                        };
                        assert!(
                            (r[j + 4] - x).abs() < bound,
                            "k={stiffness}, dt={dt}, t={t}, mate={mate}, field {j}: {x} vs {}",
                            r[j + 4]
                        );
                    }
                    // Compare only coincident observation times across all refinements.
                    if !mate && sample != 0 {
                        squared_error += (values[1] - r[5]).powi(2) + (values[2] - r[6]).powi(2);
                    }
                }
            }
            let rms = (squared_error / 64.).sqrt();
            assert!(rms < 0.45 * dt * dt);
            if let Some(coarse) = previous {
                assert!((3.8..4.2).contains(&(coarse / rms)));
            }
            previous = Some(rms);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn reject_invalid_models_steps_and_nonconvergence_without_advancing() {
    let mut m = SliderPendulum::default();
    let x = m.initial(0., 0.).unwrap();
    assert!(m.initial(f64::NAN, 0.).is_none());
    for h in [0., -1., f64::MIN_POSITIVE, f64::NAN] {
        assert_eq!(
            x.step(&m, h, Hht::default()),
            Err(LinearError::InvalidInput)
        );
    }
    let limited = Hht {
        max_iterations: 1,
        ..Default::default()
    };
    assert_eq!(x.step(&m, 0.1, limited), Err(LinearError::NoConvergence));
    assert_eq!(x, m.initial(0., 0.).unwrap());
    m.cart_mass = 0.;
    assert!(m.initial(0., 0.).is_none());
    assert_eq!(
        x.step(&m, 0.1, Hht::default()),
        Err(LinearError::InvalidInput)
    );
}

#[test]
fn unequal_masses_and_a_moving_constraint() {
    // A prescribed gap t² gives a relative acceleration of two. The
    // common translation stays at rest with zero net external force.
    struct Pair;
    impl Model<2, 1> for Pair {
        fn inertia(&self) -> [f64; 2] {
            [3., 1.]
        }
        fn forces(&self, _: f64, _: &[f64; 2], _: &[f64; 2]) -> [f64; 2] {
            [0., 0.]
        }
        fn constraints(&self, t: f64, q: &[f64; 2]) -> [Constraint<2>; 1] {
            [Constraint {
                value: q[1] - q[0] - t * t,
                jacobian: [-1., 1.],
            }]
        }
    }
    for alpha in [-1. / 3., -0.2, 0.] {
        let mut s = State {
            time: 0.,
            position: [0.; 2],
            velocity: [0.; 2],
            acceleration: [-0.5, 1.5],
            multipliers: [1.5],
        };
        for _ in 0..32 {
            s = s
                .step(
                    &Pair,
                    1. / 32.,
                    Hht {
                        alpha,
                        ..Default::default()
                    },
                )
                .unwrap();
            assert!((s.position[0] + 0.25 * s.time * s.time).abs() < 1e-12);
            assert!((s.position[1] - 0.75 * s.time * s.time).abs() < 1e-12);
            assert!((s.multipliers[0] - 1.5).abs() < 1e-9);
        }
    }
}
