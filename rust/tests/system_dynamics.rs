//! Original ChSystemNSC trace from slider-assembly.sh BUILD OUT --dynamics.
#[path = "common/slider_dynamics.rs"]
mod slider_dynamics;
use chrono_rs::{
    constrained_hht::{DynamicsMethod, SliderJoint, SystemAssemblySettings},
    linear::LinearError,
};
use slider_dynamics::{method, setup};

#[test]
fn frame_timing_state_and_solver_work() {
    let mut records = include_str!("system-dynamics.csv").lines();
    let mut worst = [0f64; 4];
    let factors = [1., 3.25, 0.5, 1.25, 1.5, 2.5, 0., -0.25, 1e-12, 1., 4.25];
    let mut total = 0;
    for id in 0..14 {
        let method = method(id);
        for joint in [SliderJoint::Lock, SliderJoint::Mate] {
            let mut model = setup(joint);
            assert_eq!(model.step_size(), 0.04);
            assert_eq!(model.num_steps(), 0);
            for (index, factor) in factors.into_iter().enumerate() {
                let dt = if index >= 5 { 1. / 256. } else { 1. / 128. };
                let start = *model.state();
                let frame = index != 0 && index != 9;
                let target = start.time + factor * dt;
                let k = if (3..=5).contains(&index) { 400. } else { 10. };
                if index == 4 {
                    model.reset_num_steps();
                }
                let before = model.counts();
                let report = if frame {
                    model.do_frame_dynamics(target, dt, k, method)
                } else {
                    model.do_step_dynamics(dt, k, method)
                }
                .unwrap();
                let r: Vec<f64> = records
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 40);
                let state = model.state();
                let step = model.step_counts();
                let now = model.counts();
                assert_eq!(now.iterations - before.iterations, report.counts.iterations);
                assert_eq!(
                    now.solve_calls - before.solve_calls,
                    report.counts.solve_calls
                );
                assert_eq!(
                    now.setup_calls - before.setup_calls,
                    report.counts.setup_calls
                );
                assert_eq!(report.last_step, model.step_size());
                assert_eq!(report.steps, [1, 3, 1, 1, 2, 3, 0, 0, 0, 1, 4][index]);
                total += report.steps;
                assert_eq!(
                    r[..12],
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
                        step.solve_calls as f64,
                        step.setup_calls as f64
                    ]
                );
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
                        diff < if i < 12 { 2e-12 } else { 1e-9 },
                        "{id} {joint:?} index {index} field {i} {x} vs {y}"
                    );
                }
                if report.steps == 0 {
                    assert_eq!(*state, start);
                }
            }
        }
    }
    assert!(records.next().is_none());
    assert_eq!(total, 448);
    eprintln!("worst q/v/a/l {worst:?}");
}

#[test]
fn dynamic_count_omits_kinematic_steps_and_failed_frames() {
    let mut model = setup(SliderJoint::Lock);
    model
        .do_step_dynamics(1. / 128., 10., DynamicsMethod::default())
        .unwrap();
    assert_eq!(model.num_steps(), 1);
    model
        .do_frame_kinematics(0.078125, 1. / 64., SystemAssemblySettings::default())
        .unwrap();
    assert_eq!(model.step_size(), 1. / 128.);
    assert_eq!(model.num_steps(), 1);
    model.reset_num_steps();
    let before = model.clone();
    for (t, h) in [
        (1., 0.),
        (1., -0.25),
        (1., 1e-9),
        (f64::NAN, 1.),
        (1., f64::INFINITY),
    ] {
        assert_eq!(
            model.do_frame_dynamics(t, h, 10., method(1)),
            Err(LinearError::InvalidInput)
        );
    }
    // One finite Euler predictor precedes the force overflow.
    assert!(model.do_frame_dynamics(10., 1., 1e200, method(1)).is_err());
    assert_eq!(model.state(), before.state());
    assert_eq!(model.step_size(), before.step_size());
    assert_eq!(model.num_steps(), 0);
    assert_eq!(model.counts(), before.counts());
}
