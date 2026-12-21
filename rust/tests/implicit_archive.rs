//! Reproduce with src/tests/rust/implicit-archive.sh BUILD OUT.
//! Set CHRONO_IMPLICIT_REWRITE_DIR to export JSON for C++ reload.
use chrono_rs::{
    chrono_archive::{HhtArchive, ImplicitArchive},
    constrained_hht::{
        Constraint, ImplicitMethod, ImplicitSettings, Model, SliderAssembly, SliderJoint,
        SliderPendulum, State,
    },
    linear::LinearError,
};

const RECORDS: [&str; 14] = [
    include_str!("implicit-archive-0.json"),
    include_str!("implicit-archive-1.json"),
    include_str!("implicit-archive-2.json"),
    include_str!("implicit-archive-3.json"),
    include_str!("implicit-archive-4.json"),
    include_str!("implicit-archive-5.json"),
    include_str!("implicit-archive-6.json"),
    include_str!("implicit-archive-7.json"),
    include_str!("implicit-archive-8.json"),
    include_str!("implicit-archive-9.json"),
    include_str!("implicit-archive-10.json"),
    include_str!("implicit-archive-11.json"),
    include_str!("implicit-archive-12.json"),
    include_str!("implicit-archive-13.json"),
];

fn record(id: usize) -> ImplicitArchive {
    ImplicitArchive::from_json(RECORDS[id]).unwrap()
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
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap()
}

#[test]
fn implicit_settings_reload() {
    for (id, text) in RECORDS.iter().enumerate() {
        let a = record(id);
        assert_eq!(a.object_id, (id % 2 == 1).then_some(1_000_000_001));
        assert_eq!(
            a.method.name(),
            [
                "EULER_IMPLICIT",
                "EULER_IMPLICIT_LINEARIZED",
                "EULER_IMPLICIT_PROJECTED",
                "TRAPEZOIDAL",
                "TRAPEZOIDAL_LINEARIZED",
            ][[0, 0, 1, 1, 2, 2, 0, 1, 3, 3, 4, 4, 3, 3][id]]
        );
        assert!(HhtArchive::from_json(text).is_none());
        let json = a.to_json().unwrap();
        assert_eq!(ImplicitArchive::from_json(&json), Some(a));
        let mut modified = a;
        modified.settings.accept_terminated = false;
        modified.settings.max_recovery_speed = None;
        assert_eq!(modified.to_json(), Some(json.clone()));
        if let Some(dir) = std::env::var_os("CHRONO_IMPLICIT_REWRITE_DIR") {
            std::fs::write(
                std::path::Path::new(&dir).join(format!("implicit-archive-{id}.json")),
                json,
            )
            .unwrap();
        }
    }
    let text = record(1).to_json().unwrap();
    for (from, to) in [
        ("ChTimestepperEulerImplicit", "ChTimestepperHHT"),
        ("1000000001", "0"),
        (r#""_version":1"#, r#""_version":0"#),
        (r#""max_iters":8"#, r#""max_iters":0"#),
        (r#""reltol""#, r#""alpha":0,"reltol""#),
        (r#""reltol""#, r#""reltol":1,"reltol""#),
        ("abstolL", "abstol"),
    ] {
        let bad = text.replace(from, to);
        assert_ne!(bad, text);
        assert!(ImplicitArchive::from_json(&bad).is_none());
    }
}

#[test]
fn full_constrained_steps_with_distinct_projection_multipliers() {
    let mut rows = include_str!("implicit-archive.csv").lines();
    for id in 0..RECORDS.len() {
        let a = record(id);
        let clamp = if id == 7 { 1e-6 } else { 0.6 };
        let settings = ImplicitSettings {
            max_recovery_speed: Some(clamp),
            ..a.settings
        };
        let mut slider = assembly(id);
        assert_eq!(slider.removed_constraints(), 1);
        for frame in 1..=24 {
            let r = numbers(rows.next().unwrap());
            assert_eq!(r.len(), 45);
            let k = if (7..=14).contains(&frame) { 400. } else { 10. };
            let prev = slider.num_terminated();
            let report = slider
                .step_implicit(1. / 64., k, a.method, settings)
                .unwrap();
            assert_eq!(report.counts, slider.step_counts());
            assert_eq!(report.terminated, slider.num_terminated() > prev);
            let step = slider.step_counts();
            let total = slider.counts();
            let s = slider.state();
            assert_eq!(
                r[..13],
                [
                    id as f64,
                    frame as f64,
                    a.method as usize as f64,
                    clamp,
                    a.settings.max_iterations as f64,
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
                .chain(s.multipliers)
                .chain(report.multipliers);
            for (i, (x, y)) in fields.zip(&r[13..]).enumerate() {
                assert!(
                    (x - y).abs() < if i < 8 { 2e-12 } else { 2e-10 },
                    "case {id} frame {frame} field {i}: {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

struct MovingGuide;
impl Model<1, 1> for MovingGuide {
    fn inertia(&self) -> [f64; 1] {
        [1.]
    }
    fn forces(&self, _: f64, _: &[f64; 1], _: &[f64; 1]) -> [f64; 1] {
        [0.]
    }
    fn constraints(&self, t: f64, q: &[f64; 1]) -> [Constraint<1>; 1] {
        [Constraint {
            value: q[0] - 2. * t,
            jacobian: [1.],
        }]
    }
    fn constraint_time_derivatives(&self, _: f64, _: &[f64; 1]) -> [f64; 1] {
        [-2.]
    }
}

#[test]
fn explicit_time_derivative_added_after_clamping() {
    let initial = State {
        time: 0.,
        position: [1.],
        velocity: [0.],
        acceleration: [0.],
        multipliers: [0.],
    };
    for (limit, want) in [(Some(0.6), 1.4), (Some(0.), 2.), (None, -8.)] {
        let mut s = initial;
        let settings = ImplicitSettings {
            max_recovery_speed: limit,
            ..Default::default()
        };
        s.step_implicit(&MovingGuide, 0.1, ImplicitMethod::EulerLinearized, settings)
            .unwrap();
        assert!((s.velocity[0] - want).abs() < 1e-14);
        assert!((s.multipliers[0] - 10. * want).abs() < 1e-13);
    }
    let mut s = State {
        position: [0.],
        ..initial
    };
    let report = s
        .step_implicit(
            &MovingGuide,
            0.01,
            ImplicitMethod::EulerProjected,
            ImplicitSettings::default(),
        )
        .unwrap();
    assert_eq!(s.velocity, [2.]);
    assert_eq!(s.position, [0.02]);
    assert_eq!(s.multipliers, [200.]);
    assert_eq!(report.multipliers, [0.]);
}

#[test]
fn failed_step_preserves_state_reactions_and_counts() {
    let mut slider = assembly(1);
    let a = ImplicitSettings::default();
    slider
        .step_implicit(1. / 64., 10., ImplicitMethod::EulerProjected, a)
        .unwrap();
    let before = (
        *slider.state(),
        slider.step_counts(),
        slider.counts(),
        slider.num_terminated(),
    );
    for bad in [
        ImplicitSettings {
            max_iterations: 0,
            ..a
        },
        ImplicitSettings {
            max_recovery_speed: Some(-1.),
            ..a
        },
        ImplicitSettings {
            state_tolerance: f64::NAN,
            ..a
        },
        ImplicitSettings {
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
        assert_eq!(
            slider.step_implicit(1. / 64., 400., ImplicitMethod::Euler, bad),
            Err(error)
        );
        assert_eq!(
            (
                *slider.state(),
                slider.step_counts(),
                slider.counts(),
                slider.num_terminated()
            ),
            before
        );
    }
}

#[test]
fn equilibrated_predictor_skips_setup() {
    let slider = SliderPendulum {
        gravity: 0.,
        ..Default::default()
    };
    let mut state = slider.initial(0., 0.).unwrap();
    let report = state
        .step_implicit(
            &slider,
            0.01,
            ImplicitMethod::Euler,
            ImplicitSettings::default(),
        )
        .unwrap();
    assert_eq!(report.counts, Default::default());
    assert!(!report.terminated);
    assert_eq!(state.time, 0.01);
}

#[test]
fn trapezoidal_corrections_have_distinct_iteration_policies() {
    let model = SliderPendulum {
        gravity: 0.,
        ..Default::default()
    };
    let mut state = model.initial(0., 0.).unwrap();
    let settings = ImplicitSettings {
        max_iterations: 1,
        accept_terminated: false,
        ..Default::default()
    };
    let nonlinear = ImplicitMethod::Trapezoidal;
    let linear = ImplicitMethod::TrapezoidalLinearized;
    let a = state
        .step_implicit(&model, 0.01, nonlinear, settings)
        .unwrap();
    assert_eq!(a.counts.iterations, 0);
    let b = state.step_implicit(&model, 0.01, linear, settings).unwrap();
    assert_eq!(b.counts.iterations, 1);
    assert!(!b.terminated);
    // Trapezoidal uses C at the predictor, with a correction of C/h.
    // A single iteration closes half the gap on this moving guide.
    let initial = State {
        time: 0.,
        position: [0.],
        velocity: [0.],
        acceleration: [0.],
        multipliers: [700.],
    };
    let mut state = initial;
    assert_eq!(
        state.step_implicit(&MovingGuide, 0.125, nonlinear, settings),
        Err(LinearError::NoConvergence)
    );
    assert_eq!(state, initial);
    let b = state
        .step_implicit(&MovingGuide, 0.125, linear, settings)
        .unwrap();
    assert_eq!(state.velocity, [2.]);
    assert_eq!(state.position, [0.125]);
    assert_eq!(b.multipliers, [16.]);
    assert_eq!(state.multipliers, b.multipliers);
    let mut state = initial;
    let settings = ImplicitSettings {
        max_iterations: 64,
        ..settings
    };
    let a = state
        .step_implicit(&MovingGuide, 0.125, nonlinear, settings)
        .unwrap();
    assert!(a.counts.iterations > 1 && !a.terminated);
    assert!((state.position[0] - 0.25).abs() < 1e-10);
    assert!((a.multipliers[0] - 32.).abs() < 2e-8);
}
