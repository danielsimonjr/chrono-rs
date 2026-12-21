// Reproduce with src/tests/rust/slider-control.sh and a shared Chrono_core build.
use chrono_rs::{
    constrained_hht::{AdaptiveHht, Constraint, Model, SliderPendulum, State, StepControl},
    linear::LinearError,
};

const DT: f64 = 1. / 32.;

fn settings(alpha: f64) -> AdaptiveHht {
    AdaptiveHht {
        alpha,
        state_tolerance: 1e-8,
        multiplier_tolerance: 1e-8,
        ..Default::default()
    }
}

#[test]
fn chrono_stiff_transition_matches_every_accepted_state_and_reaction() {
    let mut rows = include_str!("slider-control.csv").lines();
    assert_eq!(rows.clone().count(), 180);
    for alpha in [-0.2, -0.1] {
        let mut model = SliderPendulum::default();
        let mut state = model.initial(0., 0.).unwrap();
        let mut control = StepControl {
            relative_tolerance: 1e-5,
            ..Default::default()
        };
        for frame in 1..=32 {
            model.stiffness = if (7..=12).contains(&frame) {
                8000.
            } else {
                10.
            };
            let trace = state
                .step_controlled(&model, DT, settings(alpha), &mut control)
                .unwrap();
            assert_eq!(state.time, f64::from(frame) * DT);
            assert_eq!(trace.substeps.last(), Some(&state));
            assert_eq!(trace.report.accepted, trace.substeps.len());
            for sample in trace.substeps {
                let r: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 25);
                assert_eq!(
                    r[..9],
                    [
                        alpha,
                        f64::from(frame),
                        model.stiffness,
                        control.step_size,
                        control.successful_steps as f64,
                        trace.report.accepted as f64,
                        trace.report.rejected as f64,
                        trace.report.iterations as f64,
                        sample.time
                    ]
                );
                let c = model.constraints(sample.time, &sample.position);
                let drift = c[0].value.hypot(c[1].value);
                let values = [model.energy(&sample), drift]
                    .into_iter()
                    .chain(sample.position)
                    .chain(sample.velocity)
                    .chain(sample.acceleration)
                    .chain(sample.multipliers);
                for (j, (x, y)) in values.zip(&r[9..]).enumerate() {
                    let error = (x - y).abs();
                    // Recovering reactions from position errors amplifies
                    // round-off by 1/(beta*h²) on the smaller substeps.
                    let limit = if j < 10 { 2e-12 } else { 2e-9 };
                    assert!(error < limit, "at t={}, field {j}: {x} vs {y}", sample.time);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_interval_restores_state_and_step_control() {
    let mut model = SliderPendulum::default();
    let mut state = model.initial(0., 0.).unwrap();
    let mut control = StepControl {
        relative_tolerance: 1e-5,
        ..Default::default()
    };
    let opts = settings(-0.2);
    for _ in 0..6 {
        state
            .step_controlled(&model, DT, opts, &mut control)
            .unwrap();
    }
    model.stiffness = 8000.;
    let start = state;
    // Three failed attempts and one successful substep do not finish the interval.
    for mut limited in [
        StepControl {
            max_attempts: 4,
            ..control
        },
        StepControl {
            min_step: DT / 4.,
            ..control
        },
    ] {
        let before = limited;
        assert_eq!(
            state.step_controlled(&model, DT, opts, &mut limited),
            Err(LinearError::NoConvergence)
        );
        assert_eq!(limited, before);
        assert_eq!(state, start);
    }
    let before = control;
    for bad in [
        AdaptiveHht {
            multiplier_tolerance: 0.,
            ..opts
        },
        AdaptiveHht {
            state_tolerance: f64::NAN,
            ..opts
        },
        AdaptiveHht {
            max_iterations: 0,
            ..opts
        },
    ] {
        assert_eq!(
            state.step_controlled(&model, DT, bad, &mut control),
            Err(LinearError::InvalidInput)
        );
        assert_eq!(control, before);
        assert_eq!(state, start);
    }
    let trace = state
        .step_controlled(&model, DT, opts, &mut control)
        .unwrap();
    assert_eq!((trace.report.rejected, trace.report.accepted), (3, 8));
}

#[test]
fn multiplier_update_alone_can_trigger_a_retry() {
    // The fixed coordinate never accelerates. Its entire load is carried by
    // the multiplier, so testing acceleration alone would accept immediately.
    struct Fixed;
    impl Model<1, 1> for Fixed {
        fn inertia(&self) -> [f64; 1] {
            [1.]
        }
        fn forces(&self, _: f64, _: &[f64; 1], _: &[f64; 1]) -> [f64; 1] {
            [1.]
        }
        fn constraints(&self, _: f64, q: &[f64; 1]) -> [Constraint<1>; 1] {
            [Constraint {
                value: q[0],
                jacobian: [1.],
            }]
        }
    }
    let mut s = State {
        time: 0.,
        position: [0.],
        velocity: [0.],
        acceleration: [0.],
        multipliers: [0.],
    };
    let mut control = StepControl {
        max_attempts: 1,
        ..Default::default()
    };
    let mut opts = AdaptiveHht {
        alpha: 0.,
        multiplier_tolerance: 1.,
        max_iterations: 1,
        ..Default::default()
    };
    assert_eq!(
        s.step_controlled(&Fixed, DT, opts, &mut control),
        Err(LinearError::NoConvergence)
    );
    opts.multiplier_tolerance = 1.01;
    let trace = s.step_controlled(&Fixed, DT, opts, &mut control).unwrap();
    assert_eq!(trace.report.iterations, 1);
    assert_eq!(s.multipliers, [-1.]);
    assert_eq!(s.acceleration, [0.]);
    // Non-dividing intervals shorten only the last substep.
    control.max_attempts = 3;
    let trace = s
        .step_controlled(&Fixed, 2.5 * DT, opts, &mut control)
        .unwrap();
    assert_eq!(
        trace.substeps.iter().map(|s| s.time).collect::<Vec<_>>(),
        [2. * DT, 3. * DT, 3.5 * DT]
    );
    assert_eq!(control.step_size, DT);
}

#[test]
fn invalid_corrected_endpoint_cannot_commit() {
    // A loose absolute tolerance permits one large correction. The shifted
    // constraint has an invalid Jacobian at the endpoint of the second step.
    struct Shift;
    impl Model<1, 1> for Shift {
        fn inertia(&self) -> [f64; 1] {
            [1.]
        }
        fn forces(&self, _: f64, _: &[f64; 1], _: &[f64; 1]) -> [f64; 1] {
            [0.]
        }
        fn constraints(&self, t: f64, q: &[f64; 1]) -> [Constraint<1>; 1] {
            let target = if t < 2. * DT { 0. } else { 1. };
            [Constraint {
                value: q[0] - target,
                jacobian: [if q[0] > 0.5 { 0. } else { 1. }],
            }]
        }
    }
    let mut state = State {
        time: 0.,
        position: [0.],
        velocity: [0.],
        acceleration: [0.],
        multipliers: [0.],
    };
    let mut control = StepControl {
        step_size: DT,
        ..Default::default()
    };
    let opts = AdaptiveHht {
        state_tolerance: 2.,
        ..Default::default()
    };
    let start = (state, control);
    assert_eq!(
        state.step_controlled(&Shift, 2. * DT, opts, &mut control),
        Err(LinearError::NotPositiveDefinite)
    );
    assert_eq!((state, control), start);
}
