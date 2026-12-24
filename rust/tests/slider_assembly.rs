//! Full Chrono LinkLock and LinkMate assemblies with a moving support.
//! Generate with src/tests/rust/slider-assembly.sh and Chrono_core.
use chrono_rs::{
    constrained_hht::{
        AdaptiveHht, HhtCounts, JacobianUpdate, SliderAssembly, SliderJoint, SliderPendulum,
        StepControl,
    },
    linear::LinearError,
};

fn settings() -> AdaptiveHht {
    AdaptiveHht {
        state_tolerance: 1e-8,
        multiplier_tolerance: 1e-8,
        ..Default::default()
    }
}

#[test]
fn compare_every_accepted_endpoint_and_retry_at_two_step_sizes() {
    replay(
        JacobianUpdate::EveryIteration,
        include_str!("slider-assembly.csv"),
        [856, 20, 3509, 3509],
    );
    replay(
        JacobianUpdate::EveryStep,
        include_str!("slider-assembly-step.csv"),
        [764, 20, 2866, 784],
    );
}

fn replay(update: JacobianUpdate, csv: &str, reference: [usize; 4]) {
    let reuse = update == JacobianUpdate::EveryStep;
    let mut records = csv.lines();
    assert_eq!(records.clone().count(), reference[0]);
    let mut totals = [0; 4];
    for hz in [32, 64] {
        let dt = 1. / f64::from(hz);
        let mut worst = [0_f64; 4];
        for amplitude in [0., 0.025] {
            let duplicate = amplitude != 0.;
            for joint in [SliderJoint::Lock, SliderJoint::Mate] {
                let mut assembly = SliderAssembly::new(
                    SliderPendulum::default(),
                    joint,
                    0.,
                    0.,
                    amplitude,
                    6.,
                    duplicate,
                )
                .unwrap();
                assert_eq!(assembly.removed_constraints(), usize::from(duplicate));
                assert_eq!(assembly.jacobian_update().name(), "EVERY_STEP");
                if !reuse {
                    assembly.set_jacobian_update(update);
                    assert_eq!(assembly.jacobian_update().name(), "EVERY_ITERATION");
                }
                assert_eq!(assembly.counts(), HhtCounts::default());
                assert_eq!(assembly.step_counts(), HhtCounts::default());
                let mut control = StepControl {
                    relative_tolerance: 1e-5,
                    ..Default::default()
                };
                for frame in 1..=hz {
                    let stiffness = if frame > 6 * hz / 32 && frame <= 12 * hz / 32 {
                        8000.
                    } else {
                        10.
                    };
                    if frame == 6 * hz / 32 + 1 {
                        // Reject the interval after at least one accepted substep.
                        let mut limited = StepControl {
                            max_attempts: 1 + records
                                .clone()
                                .next()
                                .unwrap()
                                .split(',')
                                .nth(9)
                                .unwrap()
                                .parse::<usize>()
                                .unwrap(),
                            ..control
                        };
                        let before = (*assembly.state(), limited);
                        let counts = (assembly.step_counts(), assembly.counts());
                        assert_eq!(
                            assembly.step_controlled(dt, stiffness, settings(), &mut limited),
                            Err(LinearError::NoConvergence)
                        );
                        assert_eq!((*assembly.state(), limited), before);
                        assert_eq!((assembly.step_counts(), assembly.counts()), counts);
                    }
                    let trace = assembly
                        .step_controlled(dt, stiffness, settings(), &mut control)
                        .unwrap();
                    let report = trace.report;
                    assert_eq!(report.accepted, trace.substeps.len());
                    assert_eq!(trace.substeps.last(), Some(assembly.state()));
                    assert_eq!(assembly.state().time, f64::from(frame) * dt);
                    totals[0] += report.accepted;
                    totals[1] += report.rejected;
                    totals[2] += report.iterations;
                    let step = assembly.step_counts();
                    let total = assembly.counts();
                    totals[3] += step.setup_calls as usize;
                    assert_eq!(step.iterations as usize, report.iterations);
                    assert_eq!(step.solve_calls, step.iterations);
                    if !reuse {
                        assert_eq!(step.setup_calls, step.iterations);
                        assert_eq!(total.setup_calls, total.iterations);
                    }
                    for state in trace.substeps {
                        let r: Vec<f64> = records
                            .next()
                            .unwrap()
                            .split(',')
                            .map(|v| v.parse().unwrap())
                            .collect();
                        assert_eq!(r.len(), if reuse { 63 } else { 58 });
                        if reuse {
                            assert_eq!(
                                r[58..],
                                [
                                    step.setup_calls,
                                    step.solve_calls,
                                    total.iterations,
                                    total.setup_calls,
                                    total.solve_calls
                                ]
                                .map(|x| x as f64)
                            );
                        }
                        assert_eq!(
                            r[..12],
                            [
                                f64::from(joint == SliderJoint::Mate),
                                f64::from(hz),
                                amplitude,
                                assembly.removed_constraints() as f64,
                                f64::from(frame),
                                stiffness,
                                control.step_size,
                                f64::from(control.successful_steps),
                                report.accepted as f64,
                                report.rejected as f64,
                                report.iterations as f64,
                                state.time
                            ]
                        );
                        let values = state
                            .position
                            .into_iter()
                            .chain(state.velocity)
                            .chain(state.acceleration)
                            .chain(state.multipliers);
                        for (j, (x, y)) in values.zip(&r[12..]).enumerate() {
                            let error = (x - y).abs();
                            worst[j / 12] = worst[j / 12].max(error);
                            let limit = if j < 24 { 2e-12 } else { 2e-9 };
                            assert!(
                                error < limit,
                                "{joint:?} at {} field {j}, {x} vs {y}",
                                state.time
                            );
                        }
                    }
                }
            }
        }
        eprintln!("{update:?} {hz} Hz maximum absolute errors for position, velocity, acceleration and reactions {worst:?}");
    }
    assert_eq!(totals, reference);
    assert!(records.next().is_none());
}

#[test]
fn duplicate_guide_does_not_change_a_loaded_solution() {
    let slider = SliderPendulum {
        cart_mass: 1.5,
        pendulum_mass: 0.75,
        inertia: 2.0,
        arm: 0.625,
        ..Default::default()
    };
    let run = |duplicate| {
        let mut a =
            SliderAssembly::new(slider, SliderJoint::Mate, 0.25, -0.8, -0.05, 3., duplicate)
                .unwrap();
        let mut control = StepControl::default();
        a.step_controlled(1. / 64., 75., settings(), &mut control)
            .unwrap()
    };
    assert_eq!(run(false), run(true));
}

#[test]
fn invalid_assembly_and_overflow_leave_previous_state_intact() {
    let create = |amplitude, frequency| {
        SliderAssembly::new(
            SliderPendulum::default(),
            SliderJoint::Lock,
            0.,
            0.,
            amplitude,
            frequency,
            false,
        )
    };
    assert!(create(f64::NAN, 1.).is_err());
    assert!(create(0.1, -1.).is_err());
    let mut a = create(f64::MAX, 4.).unwrap();
    let mut control = StepControl::default();
    let original = (*a.state(), control);
    for k in [-1., f64::NAN, f64::INFINITY] {
        assert_eq!(
            a.step_controlled(1., k, settings(), &mut control),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(
        a.step_controlled(1., 10., settings(), &mut control),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!((*a.state(), control), original);
}

#[test]
fn switching_update_policy_keeps_cumulative_counts() {
    let mut assembly = SliderAssembly::new(
        SliderPendulum::default(),
        SliderJoint::Lock,
        0.,
        0.,
        0.,
        0.,
        false,
    )
    .unwrap();
    let mut control = StepControl::default();
    for policy in [
        JacobianUpdate::EveryStep,
        JacobianUpdate::EveryIteration,
        JacobianUpdate::EveryStep,
    ] {
        let previous = assembly.counts();
        assembly.set_jacobian_update(policy);
        let trace = assembly
            .step_controlled(1. / 64., 10., settings(), &mut control)
            .unwrap();
        let step = assembly.step_counts();
        assert_eq!(
            step.setup_calls,
            if policy == JacobianUpdate::EveryStep {
                1
            } else {
                trace.report.iterations as u64
            }
        );
        assert_eq!(
            assembly.counts().setup_calls,
            previous.setup_calls + step.setup_calls
        );
        assert_eq!(
            assembly.counts().solve_calls,
            previous.solve_calls + step.solve_calls
        );
        assert_eq!(
            assembly.counts().iterations,
            previous.iterations + step.iterations
        );
    }
}
