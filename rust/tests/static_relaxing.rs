//! ChSystem::DoStaticRelaxing from slider-assembly.sh BUILD OUT --relaxing.
#[path = "common/slider_dynamics.rs"]
mod slider_dynamics;
use chrono_rs::{
    constrained_hht::{AdaptiveHht, DynamicsMethod, SliderJoint, StepControl, StepPolicy},
    linear::LinearError,
};
use slider_dynamics::{method, setup};

#[test]
fn relaxation_and_dynamics_restart() {
    let mut records = include_str!("static-relaxing.csv").lines();
    let mut worst = [0f64; 4];
    let requests = [-1, 1, -1, 4, -1, 10, 3, -1, 0, -1];
    let mut total = 0;
    for id in 0..15 {
        for joint in [SliderJoint::Lock, SliderJoint::Mate] {
            let mut model = setup(joint);
            let settings = AdaptiveHht {
                state_tolerance: 1e-8,
                multiplier_tolerance: 1e-8,
                ..Default::default()
            };
            let mut control = StepControl {
                relative_tolerance: 1e-5,
                ..Default::default()
            };
            for (index, iterations) in requests.into_iter().enumerate() {
                let dt = if index >= 5 { 1. / 256. } else { 1. / 128. };
                let start = *model.state();
                let before = model.counts();
                let steps = model.num_steps();
                let k = if (3..=5).contains(&index) { 400. } else { 10. };
                let report = if id == 14 {
                    if iterations < 0 {
                        model.do_hht_dynamics(
                            None,
                            dt,
                            k,
                            settings,
                            &mut control,
                            StepPolicy::default(),
                        )
                    } else {
                        model.do_static_relaxing_hht(
                            dt,
                            iterations as usize,
                            k,
                            settings,
                            &mut control,
                            StepPolicy::default(),
                        )
                    }
                    .unwrap()
                    .dynamics
                } else if iterations < 0 {
                    model.do_step_dynamics(dt, k, method(id)).unwrap()
                } else {
                    model
                        .do_static_relaxing(dt, iterations as usize, k, method(id))
                        .unwrap()
                };
                let r: Vec<f64> = records
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 41);
                let state = model.state();
                let step = model.step_counts();
                let now = model.counts();
                assert_eq!(now.iterations - before.iterations, report.counts.iterations);
                assert_eq!(
                    now.setup_calls - before.setup_calls,
                    report.counts.setup_calls
                );
                assert_eq!(
                    now.solve_calls - before.solve_calls,
                    report.counts.solve_calls
                );
                assert_eq!(model.num_steps() - steps, report.steps as u64);
                assert_eq!(model.step_size(), report.last_step);
                total += report.steps;
                assert_eq!(
                    r[..13],
                    [
                        f64::from(joint == SliderJoint::Mate),
                        id as f64,
                        index as f64,
                        f64::from(iterations),
                        dt,
                        k,
                        state.time,
                        model.step_size(),
                        model.num_steps() as f64,
                        step.solve_calls as f64,
                        step.setup_calls as f64,
                        control.step_size,
                        f64::from(control.successful_steps)
                    ]
                );
                if iterations >= 0 {
                    assert_eq!(state.time, start.time);
                    assert_eq!(state.velocity, [0.; 12]);
                    assert_eq!(state.acceleration, [0.; 12]);
                }
                if iterations == 0 {
                    assert_eq!(state.position, start.position);
                    assert_eq!(state.multipliers, start.multipliers);
                }
                let planar = |v: [f64; 12]| [v[0], v[1], v[5], v[6], v[7], v[11]];
                let fields = planar(state.position)
                    .into_iter()
                    .chain(planar(state.velocity))
                    .chain(planar(state.acceleration))
                    .chain(state.multipliers);
                for (i, (x, y)) in fields.zip(&r[13..]).enumerate() {
                    let diff = (x - y).abs();
                    let group = (i / 6).min(3);
                    worst[group] = worst[group].max(diff);
                    // Final intervals reach 0.000703125 s. Reactions
                    // inherit roundoff scaled by the inverse squared step.
                    let tolerance = match i {
                        0..=11 => 2e-12,
                        12..=17 => 1e-9,
                        _ => 2e-9,
                    };
                    assert!(
                        diff < tolerance,
                        "{id} {joint:?} index {index} field {i} {x} vs {y}"
                    );
                }
            }
        }
    }
    assert!(records.next().is_none());
    assert_eq!(total, 899);
    eprintln!("steps {total} worst q/v/a/l {worst:?}");
}

#[test]
fn relaxation_rejects_invalid_inputs_and_rolls_back_intermediate_steps() {
    let mut model = setup(SliderJoint::Mate);
    model
        .do_step_dynamics(1. / 64., 10., DynamicsMethod::default())
        .unwrap();
    let before = model.clone();
    for (dt, n) in [(1., 1001), (0., 4), (f64::MAX, 2)] {
        assert_eq!(
            model.do_static_relaxing(dt, n, 10., method(2)),
            Err(LinearError::InvalidInput)
        );
    }
    let mut control = StepControl {
        max_attempts: 1,
        ..Default::default()
    };
    let saved = control;
    // The first 1.8-step frame completes in two steps. The next
    // frame needs two internal steps on its first interval, exceeding
    // the controller budget after the first frame was already applied.
    let mut probe = saved;
    let completed = before
        .clone()
        .do_static_relaxing_hht(
            1. / 64.,
            1,
            10.,
            AdaptiveHht::default(),
            &mut probe,
            StepPolicy::default(),
        )
        .unwrap();
    assert_eq!(completed.dynamics.steps, 2);
    assert_eq!(
        model.do_static_relaxing_hht(
            1. / 64.,
            4,
            10.,
            AdaptiveHht::default(),
            &mut control,
            StepPolicy::default()
        ),
        Err(LinearError::NoConvergence)
    );
    assert_eq!(control, saved);
    assert_eq!(model.state(), before.state());
    assert_eq!(model.counts(), before.counts());
    assert_eq!(model.step_counts(), before.step_counts());
    assert_eq!(model.num_steps(), before.num_steps());
}
