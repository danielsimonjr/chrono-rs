//! C++ ChSystem kinematics reference from slider-assembly.sh BUILD OUT --kinematics.
use chrono_rs::{
    constrained_hht::{
        AssemblyExit, SliderAssembly, SliderJoint, SliderPendulum, SystemAssemblySettings,
    },
    linear::LinearError,
    solver::ChronoPsor,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper},
};

fn predictor(scenario: usize, joint: SliderJoint) -> SliderAssembly {
    let mut model =
        SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap();
    let method = if scenario == 0 {
        ExplicitMethod::EulerII
    } else {
        ExplicitMethod::Heun
    };
    let stepper = ExplicitStepper {
        method,
        penalty: Some(ConstraintPenalty {
            damping: 3.5,
            ..Default::default()
        }),
    };
    let count = match scenario {
        0 => 1,
        1 => 6,
        _ => 12,
    };
    for _ in 0..count {
        model.step_explicit(1. / 128., 10., stepper).unwrap();
    }
    model
}

fn psor(max_iterations: usize) -> ChronoPsor {
    ChronoPsor {
        max_iterations,
        tolerance: 0.,
        omega: 0.95,
        sharpness: 0.9,
        warm_start: false,
    }
}

#[test]
fn signed_steps_frames_and_restart_dynamics() {
    let mut records = include_str!("system-kinematics.csv").lines();
    let mut worst = [0f64; 5];
    let mut counts = [0usize; 5];
    for scenario in 0..4 {
        let sweeps = match scenario {
            2 => 2,
            3 => 7,
            _ => 0,
        };
        let settings = SystemAssemblySettings {
            solver: (sweeps != 0).then_some(psor(sweeps)),
            ..Default::default()
        };
        for joint in [SliderJoint::Lock, SliderJoint::Mate] {
            let mut model = predictor(2, joint);
            let last = if scenario == 0 { 5 } else { 10 };
            for index in 0..=last {
                let r: Vec<f64> = records
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 40);
                let before = *model.state();
                let old_counts = model.counts();
                let op = if index == last {
                    2
                } else {
                    usize::from(scenario != 0)
                };
                let dt = if op == 2 {
                    1. / 128.
                } else if op == 0 {
                    [1. / 128., 1. / 64., 1. / 32., -1. / 64., 1. / 128.][index]
                } else {
                    1. / 64.
                };
                let target = if op == 1 {
                    before.time
                        + dt * [3.25, 0.5, 1., 1.25, 1.5, 2.5, 5.25, 0., -0.25, 1e-12][index]
                } else {
                    before.time + dt
                };
                assert_eq!(
                    r[..7],
                    [
                        f64::from(joint == SliderJoint::Mate),
                        scenario as f64,
                        index as f64,
                        op as f64,
                        sweeps as f64,
                        target,
                        dt
                    ]
                );
                if op == 2 {
                    let step = model
                        .step_explicit(dt, 10., ExplicitStepper::default())
                        .unwrap();
                    assert_eq!(step.solve_calls as f64, r[10]);
                    assert_ne!(model.state().position, before.position);
                } else {
                    let result = if op == 0 {
                        model.do_step_kinematics(dt, settings)
                    } else {
                        model.do_frame_kinematics(target, dt, settings)
                    }
                    .unwrap();
                    assert_eq!(result.exit_flag as usize as f64, r[7]);
                    assert_eq!(result.last_step, r[9]);
                    if let Some(analysis) = result.last {
                        let expected = if op == 0 || result.exit_flag == AssemblyExit::NotConverged
                        {
                            1
                        } else {
                            [3, 1, 1, 1, 2, 3, 5][index]
                        };
                        assert_eq!(result.steps, expected);
                        assert_eq!(analysis.solve_calls as f64, r[10]);
                        worst[4] = worst[4].max((analysis.acceleration_error - r[11]).abs());
                        assert!(worst[4] < 2e-10);
                        assert_eq!(result.solve_calls, model.step_counts().solve_calls);
                        assert_eq!(
                            result.position_solves as u64,
                            model.step_counts().iterations
                        );
                        counts[0] += result.steps;
                        counts[1] += usize::from(result.exit_flag == AssemblyExit::NotConverged);
                        counts[2] +=
                            usize::from(result.exit_flag == AssemblyExit::AccelerationInaccurate);
                        counts[3] += usize::from(result.last_step != dt);
                    } else {
                        assert_eq!(result.steps, 0);
                        assert_eq!(result.exit_flag, AssemblyExit::Success);
                        assert_eq!(*model.state(), before);
                        assert_eq!(model.counts(), old_counts);
                        counts[4] += 1;
                    }
                }
                let state = model.state();
                assert_eq!(state.time, r[8]);
                let planar = |v: [f64; 12]| [v[0], v[1], v[5], v[6], v[7], v[11]];
                let fields = planar(state.position)
                    .into_iter()
                    .chain(planar(state.velocity))
                    .chain(planar(state.acceleration))
                    .chain(state.multipliers);
                for (i, (x, y)) in fields.zip(&r[12..]).enumerate() {
                    let diff = (x - y).abs();
                    let group = (i / 6).min(3);
                    worst[group] = worst[group].max(diff);
                    assert!(
                        diff < if i < 12 { 2e-12 } else { 2e-9 },
                        "scenario {scenario} {joint:?} index {index} field {i}: {x} vs {y}"
                    );
                }
            }
        }
    }
    assert!(records.next().is_none());
    eprintln!(
        "worst q/v/a/l/err {worst:?}, counts steps/early/inaccurate/adjusted/noop {counts:?}"
    );
    assert_eq!(counts, [102, 2, 26, 34, 18]);
}

#[test]
fn moving_guide_and_free_motion() {
    use chrono_rs::constrained_hht::{Constraint, Model, State, SystemAssemblyModel};
    struct Guide;
    impl Model<2, 1> for Guide {
        fn inertia(&self) -> [f64; 2] {
            [1., 2.]
        }
        fn forces(&self, _: f64, _: &[f64; 2], _: &[f64; 2]) -> [f64; 2] {
            [0., 4.]
        }
        fn constraints(&self, t: f64, x: &[f64; 2]) -> [Constraint<2>; 1] {
            [Constraint {
                value: x[0] - t * t * t * t,
                jacobian: [1., 0.],
            }]
        }
        fn constraint_time_derivatives(&self, t: f64, _: &[f64; 2]) -> [f64; 1] {
            [-4. * t * t * t]
        }
    }
    impl SystemAssemblyModel<2, 1> for Guide {
        fn variable_blocks(&self) -> &[(usize, usize)] {
            &[(2, 2)]
        }
        fn model_size(&self, _: f64, _: &[f64; 2]) -> f64 {
            1.
        }
    }
    let mut state = State {
        time: 0.,
        position: [0., 2.],
        velocity: [0., 3.],
        acceleration: [0.; 2],
        multipliers: [0.],
    };
    let result = state
        .do_frame_kinematics(&Guide, 1.125, 0.5, Default::default())
        .unwrap();
    assert_eq!(result.steps, 2);
    assert_eq!(result.last_step, 0.625);
    assert_eq!(state.position, [1.125f64.powi(4), 2.]);
    assert_eq!(state.velocity, [4. * 1.125f64.powi(3), 3.]);
    // The one-sided derivative of 4t^3 uses requested h/1000.
    let expected = 12. * 1.125f64.powi(2) - 8. * 0.0005f64.powi(2);
    assert!((state.acceleration[0] - expected).abs() < 1e-10);
    assert_eq!(state.acceleration[1], 2.);
}

#[test]
fn invalid_requests_are_bounded_and_atomic() {
    let mut a = predictor(2, SliderJoint::Lock);
    let before = a.clone();
    for (target, step) in [
        (1., -0.1),
        (1., 0.),
        (f64::NAN, 0.1),
        (1., f64::INFINITY),
        (10., 1e-8),
    ] {
        assert_eq!(
            a.do_frame_kinematics(target, step, Default::default()),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(
        a.do_step_kinematics(1e-30, Default::default()),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(a.state(), before.state());
    assert_eq!(a.counts(), before.counts());
}
