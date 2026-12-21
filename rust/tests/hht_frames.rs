//! Original ChSystemNSC trace from slider-assembly.sh BUILD OUT --hht-frames.
use chrono_rs::{
    constrained_hht::{
        AdaptiveHht, JacobianUpdate, SliderAssembly, SliderJoint, SliderPendulum, StepControl,
        StepPolicy,
    },
    linear::LinearError,
};

fn setup(joint: SliderJoint) -> SliderAssembly {
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap()
}

#[test]
fn adaptive_frame_timings_retries_and_termination() {
    let mut records = include_str!("hht-frames.csv").lines();
    let mut worst = [0f64; 4];
    let factors = [
        1., 2., 3.25, 0.5, 2.5, 3.25, 1., 1.25, 3., 0., -1., 1e-12, 4.25,
    ];
    let mut totals = [0usize; 5];
    for (id, mode) in [
        JacobianUpdate::EveryStep,
        JacobianUpdate::EveryIteration,
        JacobianUpdate::Automatic,
        JacobianUpdate::EveryStep,
    ]
    .into_iter()
    .enumerate()
    {
        let settings = AdaptiveHht {
            state_tolerance: 1e-8,
            multiplier_tolerance: 1e-8,
            max_iterations: if id == 3 { 2 } else { 6 },
            ..Default::default()
        };
        let policy = if id == 1 {
            StepPolicy {
                max_success_iterations: 5,
                required_successful_steps: 2,
                increase_factor: 1.5,
                decrease_factor: 0.375,
                ..Default::default()
            }
        } else {
            StepPolicy {
                enabled: id != 3,
                ..Default::default()
            }
        };
        for joint in [SliderJoint::Lock, SliderJoint::Mate] {
            let mut model = setup(joint);
            model.set_jacobian_update(mode);
            let mut control = StepControl {
                relative_tolerance: 1e-5,
                ..Default::default()
            };
            for (index, factor) in factors.into_iter().enumerate() {
                let dt = if index >= 5 { 1. / 64. } else { 1. / 32. };
                let start = *model.state();
                let saved = control;
                let frame = index != 0 && index != 6;
                let target = start.time + factor * dt;
                let k = if (2..=5).contains(&index) {
                    if id == 3 {
                        400.
                    } else {
                        8000.
                    }
                } else {
                    10.
                };
                let before = model.counts();
                let steps = model.num_steps();
                let terminations = model.num_terminated();
                let report = model
                    .do_hht_dynamics(
                        frame.then_some(target),
                        dt,
                        k,
                        settings,
                        &mut control,
                        policy,
                    )
                    .unwrap();
                let r: Vec<f64> = records
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 46);
                let state = model.state();
                let now = model.counts();
                let outer = report.dynamics;
                assert_eq!(now.iterations - before.iterations, outer.counts.iterations);
                assert_eq!(
                    now.setup_calls - before.setup_calls,
                    outer.counts.setup_calls
                );
                assert_eq!(
                    now.solve_calls - before.solve_calls,
                    outer.counts.solve_calls
                );
                assert_eq!(model.num_terminated() - terminations, outer.terminated);
                assert_eq!(model.num_steps() - steps, outer.steps as u64);
                assert_eq!(outer.last_step, model.step_size());
                assert_eq!(
                    r[..18],
                    [
                        f64::from(joint == SliderJoint::Mate),
                        id as f64,
                        index as f64,
                        f64::from(frame),
                        target,
                        dt,
                        k,
                        state.time,
                        model.step_size(),
                        model.num_steps() as f64,
                        control.step_size,
                        f64::from(control.successful_steps),
                        report.accepted as f64,
                        report.rejected as f64,
                        now.iterations as f64,
                        now.setup_calls as f64,
                        now.solve_calls as f64,
                        model.num_terminated() as f64
                    ]
                );
                totals[0] += outer.steps;
                totals[1] += report.accepted;
                totals[2] += report.rejected;
                totals[3] += outer.terminated as usize;
                totals[4] += usize::from(frame && outer.steps > 0 && state.time > target);
                let planar = |v: [f64; 12]| [v[0], v[1], v[5], v[6], v[7], v[11]];
                let fields = planar(state.position)
                    .into_iter()
                    .chain(planar(state.velocity))
                    .chain(planar(state.acceleration))
                    .chain(state.multipliers);
                for (i, (x, y)) in fields.zip(&r[18..]).enumerate() {
                    let diff = (x - y).abs();
                    let group = (i / 6).min(3);
                    worst[group] = worst[group].max(diff);
                    assert!(
                        diff < if i < 12 { 2e-12 } else { 1e-9 },
                        "{id} {joint:?} index {index} field {i} {x} vs {y}"
                    );
                }
                if outer.steps == 0 {
                    assert_eq!(*state, start);
                    assert_eq!(control, saved);
                }
            }
        }
    }
    assert!(records.next().is_none());
    assert_eq!(totals, [176, 542, 26, 44, 14]);
    eprintln!("worst q/v/a/l {worst:?}");
}

#[test]
fn invalid_settings_and_failed_frame_are_atomic() {
    let mut model = setup(SliderJoint::Mate);
    model.set_jacobian_update(JacobianUpdate::Automatic);
    let settings = AdaptiveHht::default();
    let policy = StepPolicy::default();
    let mut control = StepControl {
        max_attempts: 1,
        step_size: 1. / 64.,
        ..Default::default()
    };
    let before = control;
    // The first outer step succeeds. The final interval is 1.25 steps,
    // requiring two internal steps with only one attempt available.
    assert_eq!(
        model.do_hht_dynamics(
            Some(2.25 / 64.),
            1. / 64.,
            10.,
            settings,
            &mut control,
            policy
        ),
        Err(LinearError::NoConvergence)
    );
    assert_eq!(control, before);
    for invalid in [
        StepControl {
            max_attempts: 0,
            ..control
        },
        StepControl {
            min_step: 0.,
            ..control
        },
        StepControl {
            relative_tolerance: f64::NAN,
            ..control
        },
    ] {
        let mut bad = invalid;
        assert_eq!(
            model.do_hht_dynamics(Some(-1.), 1. / 64., 10., settings, &mut bad, policy),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(model.num_steps(), 0);
    assert_eq!(model.state().time, 0.);
    assert_eq!(model.step_size(), 0.04);
    assert_eq!(model.counts().iterations, 0);
    let report = model
        .do_hht_dynamics(None, 1. / 64., 10., settings, &mut control, policy)
        .unwrap();
    assert_eq!(report.dynamics.counts.setup_calls, 1);
}
