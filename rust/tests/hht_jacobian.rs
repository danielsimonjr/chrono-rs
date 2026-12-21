//! ChTimestepperImplicit Jacobian policy reference from
//! src/tests/rust/slider-assembly.sh BUILD OUT --jacobian.
use chrono_rs::{
    constrained_hht::{
        AdaptiveHht, JacobianUpdate, NewmarkSettings, SliderAssembly, SliderJoint, SliderPendulum,
        StepControl, StepPolicy,
    },
    linear::LinearError,
};

const MODES: [JacobianUpdate; 4] = [
    JacobianUpdate::EveryIteration,
    JacobianUpdate::EveryStep,
    JacobianUpdate::Never,
    JacobianUpdate::Automatic,
];

fn setup(joint: SliderJoint) -> SliderAssembly {
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap()
}

fn control() -> StepControl {
    StepControl {
        relative_tolerance: 1e-5,
        ..Default::default()
    }
}

fn settings(max_iterations: usize) -> AdaptiveHht {
    AdaptiveHht {
        max_iterations,
        state_tolerance: 1e-8,
        multiplier_tolerance: 1e-8,
        ..Default::default()
    }
}

#[test]
fn persistent_matrix_retries_and_mode_switches() {
    let mut records = include_str!("slider-assembly-jacobian.csv").lines();
    let mut totals = [0; 5];
    let mut worst = [0f64; 4];
    for case in 1..=5 {
        for joint in [SliderJoint::Lock, SliderJoint::Mate] {
            let mut model = setup(joint);
            let mut controller = control();
            let enabled = matches!(case, 3 | 4);
            let budget = match case {
                3 | 4 => 6,
                5 => 7,
                _ => 4,
            };
            let policy = StepPolicy {
                enabled,
                ..Default::default()
            };
            for frame in 1..=16 {
                let idx = match (case, frame) {
                    (2 | 4, _) | (5, 7..=10) => 2,
                    (5, 1..=2) => 0,
                    (5, 15..=16) => 1,
                    _ => 3,
                };
                model.set_jacobian_update(MODES[idx]);
                assert_eq!(
                    model.jacobian_update().name(),
                    ["EVERY_ITERATION", "EVERY_STEP", "NEVER", "AUTOMATIC"][idx]
                );
                let modified = matches!((case, frame), (2, 5) | (5, 13));
                if modified {
                    model.force_setup();
                }
                let k = if (7..=11).contains(&frame) {
                    if enabled {
                        8000.
                    } else {
                        400.
                    }
                } else {
                    10.
                };
                if case == 3 && frame == 7 {
                    // Exhaust the budget after the stale attempt and a
                    // refreshed retry. The next call must still start stale.
                    let snapshot = |s: &SliderAssembly| {
                        (
                            *s.state(),
                            s.counts(),
                            s.step_counts(),
                            s.num_terminated(),
                            s.convergence(),
                        )
                    };
                    let before = snapshot(&model);
                    for max_attempts in [1, 2, 4] {
                        let prior = StepControl {
                            max_attempts,
                            ..controller
                        };
                        let mut limited = prior;
                        let attempt = model.step_with_policy(
                            1. / 64.,
                            k,
                            settings(budget),
                            &mut limited,
                            policy,
                        );
                        assert!(matches!(attempt, Err(LinearError::NoConvergence)));
                        assert_eq!(limited, prior);
                        assert_eq!(snapshot(&model), before);
                    }
                }
                let trace = model
                    .step_with_policy(1. / 64., k, settings(budget), &mut controller, policy)
                    .unwrap();
                let report = trace.report;
                let step = model.step_counts();
                let total = model.counts();
                assert_eq!(report.iterations, step.iterations as usize);
                assert_eq!(report.accepted, trace.substeps.len());
                assert_eq!(Some(model.state()), trace.substeps.last());
                for (count, n) in totals.iter_mut().zip([
                    report.accepted,
                    report.rejected,
                    report.iterations,
                    step.setup_calls as usize,
                    report.terminated,
                ]) {
                    *count += n;
                }
                for state in trace.substeps {
                    let r: Vec<f64> = records
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|x| x.parse().unwrap())
                        .collect();
                    assert_eq!(r.len(), 69);
                    assert_eq!(
                        r[..12],
                        [
                            f64::from(joint == SliderJoint::Mate),
                            64.,
                            0.025,
                            model.removed_constraints() as f64,
                            frame as f64,
                            k,
                            controller.step_size,
                            controller.successful_steps as f64,
                            report.accepted as f64,
                            report.rejected as f64,
                            report.iterations as f64,
                            state.time
                        ],
                        "case {case} {joint:?} frame {frame}"
                    );
                    assert_eq!(
                        r[58..],
                        [
                            step.setup_calls as f64,
                            step.solve_calls as f64,
                            total.iterations as f64,
                            total.setup_calls as f64,
                            total.solve_calls as f64,
                            case as f64,
                            idx as f64,
                            f64::from(enabled),
                            budget as f64,
                            f64::from(modified),
                            model.num_terminated() as f64
                        ]
                    );
                    let fields = state
                        .position
                        .into_iter()
                        .chain(state.velocity)
                        .chain(state.acceleration)
                        .chain(state.multipliers);
                    for (i, (x, y)) in fields.zip(&r[12..58]).enumerate() {
                        let diff = (x - y).abs();
                        worst[i / 12] = worst[i / 12].max(diff);
                        assert!(
                            diff < if i < 24 { 2e-12 } else { 2e-9 },
                            "case {case} {joint:?} frame {frame} field {i}: {x} vs {y}"
                        );
                    }
                }
            }
        }
    }
    assert_eq!(totals, [280, 25, 1252, 61, 26]);
    assert!(records.next().is_none());
    eprintln!("maximum absolute differences {worst:?}");
}

#[test]
fn switching_integrators_rebuilds_the_matrix() {
    for mode in [JacobianUpdate::Automatic, JacobianUpdate::Never] {
        let mut model = setup(SliderJoint::Mate);
        model.set_jacobian_update(mode);
        let mut control = control();
        for _ in 0..2 {
            for expected in [1, 0] {
                model
                    .step_controlled(1. / 64., 10., settings(8), &mut control)
                    .unwrap();
                assert_eq!(model.step_counts().setup_calls, expected);
            }
            for _ in 0..2 {
                let report = model
                    .step_newmark(1. / 64., 10., NewmarkSettings::default())
                    .unwrap();
                assert_eq!(report.counts.setup_calls, 1);
            }
        }
    }
}
