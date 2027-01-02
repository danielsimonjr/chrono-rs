//! Reproduce with the step-control, slider-control and slider-assembly
//! scripts in src/tests/rust, passing --policy after the output directory.
use chrono_rs::{
    constrained_hht::{
        AdaptiveHht, JacobianUpdate, Model, SliderAssembly, SliderJoint, SliderPendulum, State,
    },
    linear::LinearError,
    nonlinear::{Network, Options, Spring, StepControl, StepPolicy, StepReport},
};

fn policy(frame: usize) -> StepPolicy {
    StepPolicy {
        enabled: frame > 4,
        max_success_iterations: 5,
        required_successful_steps: 2,
        increase_factor: 1.5,
        decrease_factor: 0.375,
        ..Default::default()
    }
}

fn rows(csv: &str) -> impl Iterator<Item = Vec<f64>> + '_ {
    csv.lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
}

fn close(x: f64, y: f64, limit: f64) {
    assert!((x - y).abs() < limit, "{x} vs {y}, limit {limit}");
}

#[test]
fn hardening_spring_fixed_termination_and_recovery() {
    let mut rows = rows(include_str!("step-control-policy.csv"));
    for alpha in [0., -0.2] {
        let mut net = Network::new(
            vec![1.],
            vec![Spring {
                a: 0,
                b: None,
                stiffness: 30.,
                cubic: 1e5,
                damping: 0.5,
            }],
            Options {
                hht_alpha: alpha,
                tolerance: 1e-10,
                max_iterations: 4,
            },
        )
        .unwrap();
        net.initialize(&[0.], &[2.], &[0.]).unwrap();
        let mut control = StepControl {
            relative_tolerance: 1e-6,
            ..Default::default()
        };
        let mut terminated = 0;
        for frame in 1..=20 {
            let mut policy = policy(frame);
            policy.max_success_iterations = 4;
            if frame == 1 {
                let before = (net.state().clone(), control);
                let reject = StepPolicy {
                    accept_terminated: false,
                    ..policy
                };
                assert_eq!(
                    net.step_with_policy(0.0625, &[0.], &mut control, reject),
                    Err(LinearError::NoConvergence)
                );
                assert_eq!((net.state(), control), (&before.0, before.1));
            }
            let report = net
                .step_with_policy(0.0625, &[0.], &mut control, policy)
                .unwrap();
            terminated += report.terminated;
            let s = net.state();
            let r = rows.next().unwrap();
            assert_eq!(r.len(), 9);
            assert_eq!([alpha, s.time], [r[0], r[1]]);
            assert_eq!(
                r[5..],
                [
                    control.step_size,
                    control.successful_steps as f64,
                    report.iterations as f64,
                    terminated as f64
                ]
            );
            close(s.displacement[0], r[2], 1e-12);
            close(s.velocity[0], r[3], 1e-10);
            close(s.acceleration[0], r[4], 1e-9);
        }
    }
    assert!(rows.next().is_none());
}

fn settings(alpha: f64, frame: usize) -> AdaptiveHht {
    AdaptiveHht {
        alpha,
        state_tolerance: 1e-8,
        multiplier_tolerance: 1e-8,
        max_iterations: if frame <= 4 { 2 } else { 6 },
    }
}

fn stiffness(frame: usize) -> f64 {
    if (7..=12).contains(&frame) {
        8000.
    } else {
        10.
    }
}

fn check_report(r: &[f64], frame: usize, control: StepControl, report: StepReport, time: f64) {
    assert_eq!(
        r,
        [
            frame as f64,
            stiffness(frame),
            control.step_size,
            control.successful_steps as f64,
            report.accepted as f64,
            report.rejected as f64,
            report.iterations as f64,
            time
        ]
    );
}

fn check_state<const N: usize, const M: usize>(s: State<N, M>, r: &[f64]) {
    assert_eq!(r.len(), 3 * N + M);
    for (j, (x, y)) in s
        .position
        .into_iter()
        .chain(s.velocity)
        .chain(s.acceleration)
        .chain(s.multipliers)
        .zip(r)
        .enumerate()
    {
        close(x, *y, if j < 2 * N { 2e-12 } else { 2e-9 });
    }
}

const DT: f64 = 1. / 32.;

#[test]
fn reduced_slider_fixed_to_adaptive() {
    let mut rows = rows(include_str!("slider-control-policy.csv"));
    for alpha in [-0.2, -0.1] {
        let mut model = SliderPendulum::default();
        let mut state = model.initial(0., 0.).unwrap();
        let mut control = StepControl {
            relative_tolerance: 1e-5,
            ..Default::default()
        };
        let mut terminated = 0;
        for frame in 1..=18 {
            model.stiffness = stiffness(frame);
            let trace = state
                .step_with_policy(
                    &model,
                    DT,
                    settings(alpha, frame),
                    &mut control,
                    JacobianUpdate::EveryIteration,
                    policy(frame),
                )
                .unwrap();
            terminated += trace.report.terminated;
            for s in trace.substeps {
                let r = rows.next().unwrap();
                assert_eq!(r.len(), 26);
                assert_eq!(alpha, r[0]);
                check_report(&r[1..9], frame, control, trace.report, s.time);
                let c = model.constraints(s.time, &s.position);
                close(model.energy(&s), r[9], 2e-12);
                close(c[0].value.hypot(c[1].value), r[10], 2e-12);
                check_state(s, &r[11..25]);
                assert_eq!(r[25], terminated as f64);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn redundant_assembly_retains_setup_and_termination_counts() {
    let mut rows = rows(include_str!("slider-assembly-policy.csv"));
    for joint in [SliderJoint::Lock, SliderJoint::Mate] {
        let mut assembly =
            SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap();
        let mut control = StepControl {
            relative_tolerance: 1e-5,
            ..Default::default()
        };
        let mut terminated = 0;
        for frame in 1..=18 {
            if frame == 1 {
                let before = (*assembly.state(), assembly.counts(), control);
                for bad in [
                    StepPolicy {
                        accept_terminated: false,
                        ..policy(1)
                    },
                    StepPolicy {
                        increase_factor: 1.,
                        ..policy(1)
                    },
                    StepPolicy {
                        decrease_factor: 0.,
                        ..policy(1)
                    },
                    StepPolicy {
                        required_successful_steps: 0,
                        ..policy(1)
                    },
                    StepPolicy {
                        max_success_iterations: usize::MAX,
                        ..policy(1)
                    },
                ] {
                    assert!(assembly
                        .step_with_policy(DT, 10., settings(-0.2, 1), &mut control, bad)
                        .is_err());
                    assert_eq!((*assembly.state(), assembly.counts(), control), before);
                    assert_eq!(assembly.num_terminated(), 0);
                }
            }
            let trace = assembly
                .step_with_policy(
                    DT,
                    stiffness(frame),
                    settings(-0.2, frame),
                    &mut control,
                    policy(frame),
                )
                .unwrap();
            terminated += trace.report.terminated;
            assert_eq!(terminated as u64, assembly.num_terminated());
            let step = assembly.step_counts();
            let total = assembly.counts();
            if frame == 7 {
                // The first six steps leave a short tail. Share it evenly
                // across two solves without changing the proposal.
                let steps = &trace.substeps;
                assert_eq!(steps.len(), 8);
                assert_eq!(steps[6].time - steps[5].time, steps[7].time - steps[6].time);
                assert_eq!(steps[7].time, frame as f64 * DT);
                assert_eq!(control.step_size, 9. / 2048.);
            }
            for s in trace.substeps {
                let r = rows.next().unwrap();
                assert_eq!(r.len(), 64);
                assert_eq!(
                    r[..4],
                    [
                        f64::from(joint == SliderJoint::Mate),
                        32.,
                        0.025,
                        assembly.removed_constraints() as f64
                    ]
                );
                check_report(&r[4..12], frame, control, trace.report, s.time);
                check_state(s, &r[12..58]);
                assert_eq!(
                    r[58..],
                    [
                        step.setup_calls,
                        step.solve_calls,
                        total.iterations,
                        total.setup_calls,
                        total.solve_calls,
                        assembly.num_terminated()
                    ]
                    .map(|x| x as f64)
                );
            }
        }
    }
    assert!(rows.next().is_none());
}
