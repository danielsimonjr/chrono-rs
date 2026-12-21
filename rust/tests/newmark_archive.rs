//! Reproduce with src/tests/rust/newmark-archive.sh BUILD OUT.
//! Set CHRONO_NEWMARK_REWRITE_DIR to export JSON for C++ reload.
use chrono_rs::{
    chrono_archive::{HhtArchive, NewmarkArchive},
    constrained_hht::{
        JacobianUpdate, NewmarkSettings, SliderAssembly, SliderJoint, SliderPendulum,
    },
    linear::LinearError,
    newmark::Newmark,
};

const RECORDS: [&str; 8] = [
    include_str!("newmark-archive-0.json"),
    include_str!("newmark-archive-1.json"),
    include_str!("newmark-archive-2.json"),
    include_str!("newmark-archive-3.json"),
    include_str!("newmark-archive-4.json"),
    include_str!("newmark-archive-5.json"),
    include_str!("newmark-archive-6.json"),
    include_str!("newmark-archive-7.json"),
];

fn record(id: usize) -> NewmarkArchive {
    NewmarkArchive::from_json(RECORDS[id]).unwrap()
}

fn numbers(line: &str) -> Vec<f64> {
    line.split(',').map(|s| s.parse().unwrap()).collect()
}

fn assembly(id: usize) -> SliderAssembly {
    let joint = if id % 2 == 1 {
        SliderJoint::Mate
    } else {
        SliderJoint::Lock
    };
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0., 0., false).unwrap()
}

#[test]
fn archive_and_coefficient_limits() {
    for (id, text) in RECORDS.iter().enumerate() {
        let archive = record(id);
        let a = archive.settings;
        assert_eq!(a.timestepper_type(), "NEWMARK");
        assert_eq!(archive.object_id, (id % 2 == 1).then_some(1000000001));
        assert!(a.accept_terminated);
        let mut parameters = NewmarkSettings::default();
        parameters
            .set_gamma_beta(
                [0.6, 0.5, 0.2, 1.4, 0.9, 0.5, 0.75, 0.6][id],
                [0.3, 0.25, 1. / 6., 2., -0.1, 0.25, 0.45, 0.3][id],
            )
            .unwrap();
        assert_eq!((parameters.gamma, parameters.beta), (a.gamma, a.beta));
        if id == 0 {
            assert_eq!(archive, NewmarkArchive::default());
        }
        let rewritten = archive.to_json().unwrap();
        assert_eq!(NewmarkArchive::from_json(&rewritten), Some(archive));
        assert!(HhtArchive::from_json(text).is_none());
        if let Some(dir) = std::env::var_os("CHRONO_NEWMARK_REWRITE_DIR") {
            std::fs::write(
                std::path::Path::new(&dir).join(format!("newmark-archive-{id}.json")),
                rewritten,
            )
            .unwrap();
        }
    }
    let text = record(1).to_json().unwrap();
    for (from, to) in [
        ("ChTimestepperNewmark", "ChTimestepperHHT"),
        ("1000000001", "0"),
        ("\"_version\":1", "\"_version\":0"),
        ("\"max_iters\":8", "\"max_iters\":0"),
        ("\"beta\":0.25", "\"beta\":2"),
        ("\"gamma\":0.5", "\"gamma\":0.49"),
        ("\"reltol\"", "\"alpha\":0,\"reltol\""),
        ("\"reltol\"", "\"reltol\":1,\"reltol\""),
    ] {
        let bad = text.replace(from, to);
        assert_ne!(text, bad);
        assert!(NewmarkArchive::from_json(&bad).is_none());
    }
}

#[test]
fn full_constrained_steps_with_cumulative_setup_counts() {
    let mut rows = include_str!("newmark-archive.csv").lines();
    assert_eq!(rows.clone().count(), 168);
    for id in 0..8 {
        let a = record(id).settings;
        if a.beta == 0. {
            continue;
        }
        // The C++ generator verifies that both policies below share the
        // EVERY_STEP reference because Newmark resets Setup at every step.
        let mut others = [JacobianUpdate::Never, JacobianUpdate::Automatic].map(|method| {
            let mut model = assembly(id);
            model.set_jacobian_update(method);
            model
        });
        for refresh in [false, true] {
            let mut slider = assembly(id);
            if refresh {
                slider.set_jacobian_update(JacobianUpdate::EveryIteration);
            }
            for frame in 1..=12 {
                let r = numbers(rows.next().unwrap());
                assert_eq!(r.len(), 38);
                let k = if (5..=8).contains(&frame) { 8000. } else { 10. };
                let report = slider.step_newmark(1. / 64., k, a).unwrap();
                if !refresh {
                    for model in &mut others {
                        assert_eq!(model.step_newmark(1. / 64., k, a).unwrap(), report);
                        assert_eq!(model.state(), slider.state());
                        assert_eq!(model.counts(), slider.counts());
                    }
                }
                assert_eq!(report.counts, slider.step_counts());
                assert_eq!(
                    report.terminated,
                    report.dynamics_residual >= a.state_tolerance
                        || report.constraint_violation >= a.state_tolerance
                );
                let step = slider.step_counts();
                let total = slider.counts();
                let s = slider.state();
                assert_eq!(
                    r[..16],
                    [
                        id as f64,
                        frame as f64,
                        r[2],
                        r[3],
                        a.gamma,
                        a.beta,
                        f64::from(refresh),
                        a.max_iterations as f64,
                        step.iterations as f64,
                        step.setup_calls as f64,
                        step.solve_calls as f64,
                        total.iterations as f64,
                        total.setup_calls as f64,
                        total.solve_calls as f64,
                        slider.num_terminated() as f64,
                        s.time
                    ]
                );
                let planar = |v: [f64; 12]| [v[0], v[6], v[7], v[11]];
                let fields = planar(s.position)
                    .into_iter()
                    .chain(planar(s.velocity))
                    .chain(planar(s.acceleration))
                    .chain(s.multipliers);
                for (i, (x, y)) in fields.zip(&r[16..]).enumerate() {
                    // Linear acceleration (beta=1/6) amplifies high-frequency
                    // constraint errors under this stiffness switch.
                    let limit = if i < 4 {
                        2e-12
                    } else if id == 2 {
                        1e-8 * y.abs().max(1.)
                    } else if i < 8 {
                        2e-12
                    } else {
                        2e-9
                    };
                    assert!(
                        (x - y).abs() < limit,
                        "case {id} refresh {refresh} frame {frame} field {i}: {x} vs {y}"
                    );
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn unconstrained_linear_update_includes_zero_beta() {
    let mut rows = include_str!("newmark-linear.csv").lines();
    for id in 0..8 {
        let a = record(id).settings;
        let mut model =
            Newmark::with_coefficients(vec![3.5], vec![2.], 0.125, 0., 1. / 32., a.gamma, a.beta)
                .unwrap();
        model.initialize(&[0.25], &[-1.2], &[1.]).unwrap();
        for i in 1..=32 {
            let r = numbers(rows.next().unwrap());
            model.step(&[r[3]]).unwrap();
            assert_eq!(r[..3], [id as f64, i as f64, model.time()]);
            for (x, y) in [
                model.displacement()[0],
                model.velocity()[0],
                model.acceleration()[0],
            ]
            .into_iter()
            .zip(&r[4..])
            {
                assert!((x - y).abs() < 2e-13, "case {id} frame {i}: {x} vs {y}");
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn rejection_preserves_state_and_counts() {
    let mut model = assembly(1);
    let a = NewmarkSettings::default();
    model.step_newmark(1. / 64., 10., a).unwrap();
    let before = (
        *model.state(),
        model.counts(),
        model.step_counts(),
        model.num_terminated(),
    );
    for bad in [
        NewmarkSettings { beta: 0., ..a },
        NewmarkSettings {
            gamma: f64::NAN,
            ..a
        },
        NewmarkSettings {
            max_iterations: 0,
            ..a
        },
        NewmarkSettings {
            max_iterations: 1,
            accept_terminated: false,
            ..a
        },
    ] {
        let error = if bad.accept_terminated {
            LinearError::InvalidInput
        } else {
            LinearError::NoConvergence
        };
        assert_eq!(model.step_newmark(1. / 64., 8000., bad), Err(error));
        assert_eq!(
            (
                *model.state(),
                model.counts(),
                model.step_counts(),
                model.num_terminated()
            ),
            before
        );
    }
    let mut s = a;
    assert_eq!(
        s.set_gamma_beta(0.7, f64::INFINITY),
        Err(LinearError::InvalidInput)
    );
    assert_eq!(s, a);
}

#[test]
fn equilibrated_predictor_needs_no_setup_or_solve() {
    let model = SliderPendulum {
        gravity: 0.,
        ..Default::default()
    };
    let mut state = model.initial(0., 0.).unwrap();
    let report = state
        .step_newmark(
            &model,
            0.01,
            NewmarkSettings::default(),
            JacobianUpdate::EveryStep,
        )
        .unwrap();
    assert_eq!(report.counts, Default::default());
    assert!(!report.terminated);
    assert_eq!(state.time, 0.01);
}

// Reduced constrained reference from slider-control.sh BUILD OUT --newmark.
#[test]
fn reduced_slider_infinity_norms_and_corrections() {
    let mut rows = include_str!("newmark-slider.csv").lines();
    for gamma in [0.6, 0.5] {
        let mut model = SliderPendulum::default();
        let mut state = model.initial(0., 0.).unwrap();
        let opts = NewmarkSettings {
            gamma,
            beta: 0.5 * gamma,
            max_iterations: 8,
            state_tolerance: 1e-8,
            multiplier_tolerance: 2e-8,
            ..Default::default()
        };
        let mut terminated = 0;
        for frame in 1..=16 {
            model.stiffness = if (5..=8).contains(&frame) { 8000. } else { 10. };
            let report = state
                .step_newmark(&model, 1. / 64., opts, JacobianUpdate::EveryIteration)
                .unwrap();
            let r = numbers(rows.next().unwrap());
            terminated += usize::from(report.terminated);
            assert_eq!(r.len(), 21);
            assert_eq!(
                r[..4],
                [
                    gamma,
                    frame as f64,
                    report.counts.iterations as f64,
                    terminated as f64
                ]
            );
            assert_eq!(r[6], state.time);
            assert!((report.dynamics_residual - r[4]).abs() < 2e-9);
            assert!((report.constraint_violation - r[5]).abs() < 2e-14);
            let fields = state
                .position
                .into_iter()
                .chain(state.velocity)
                .chain(state.acceleration)
                .chain(state.multipliers);
            for (i, (x, y)) in fields.zip(&r[7..]).enumerate() {
                assert!((x - y).abs() < if i < 8 { 2e-12 } else { 2e-9 });
            }
        }
    }
    assert!(rows.next().is_none());
}
