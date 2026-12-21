//! Reproduce with src/tests/rust/explicit-archive.sh BUILD OUT.
//! Set CHRONO_EXPLICIT_REWRITE_DIR to export JSON for C++ reload.
use chrono_rs::{
    chrono_archive::{ExplicitArchive, ImplicitArchive},
    linear::LinearError,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper, State},
};

const RECORDS: [&str; 18] = [
    include_str!("explicit-archive-0.json"),
    include_str!("explicit-archive-1.json"),
    include_str!("explicit-archive-2.json"),
    include_str!("explicit-archive-3.json"),
    include_str!("explicit-archive-4.json"),
    include_str!("explicit-archive-5.json"),
    include_str!("explicit-archive-6.json"),
    include_str!("explicit-archive-7.json"),
    include_str!("explicit-archive-8.json"),
    include_str!("explicit-archive-9.json"),
    include_str!("explicit-archive-10.json"),
    include_str!("explicit-archive-11.json"),
    include_str!("explicit-archive-12.json"),
    include_str!("explicit-archive-13.json"),
    include_str!("explicit-archive-14.json"),
    include_str!("explicit-archive-15.json"),
    include_str!("explicit-archive-16.json"),
    include_str!("explicit-archive-17.json"),
];
const NAMES: [&str; 6] = [
    "EULER_EXPLICIT_I",
    "EULER_EXPLICIT_II",
    "EULER_SEMI_IMPLICIT",
    "RUNGE_KUTTA",
    "HEUN",
    "LEAPFROG",
];

fn initial() -> State<2> {
    State {
        position: [0.25, -0.5],
        velocity: [-1.2, 0.7],
        acceleration: [0.1, -0.3],
    }
}

#[test]
fn settings_state_last_acceleration_and_error_match_cpp() {
    let mut rows = include_str!("explicit-archive.csv").lines();
    for (id, text) in RECORDS.iter().enumerate() {
        let mut archive = ExplicitArchive::from_json(text).unwrap();
        let method = id / 3;
        let pointer = id % 2 == 1;
        assert_eq!(archive.object_id, pointer.then_some(1_000_000_001));
        assert_eq!(
            archive.penalty_id,
            (id % 3 != 0).then_some(1_000_000_001 + u32::from(pointer))
        );
        assert_eq!(archive.settings.method.name(), NAMES[method]);
        assert_eq!(archive.settings.lumping_error(), 0.);
        assert!(ImplicitArchive::from_json(text).is_none());
        let json = archive.to_json().unwrap();
        assert_eq!(ExplicitArchive::from_json(&json), Some(archive));
        if let Some(dir) = std::env::var_os("CHRONO_EXPLICIT_REWRITE_DIR") {
            std::fs::write(
                std::path::Path::new(&dir).join(format!("explicit-archive-{id}.json")),
                &json,
            )
            .unwrap();
        }
        let mut state = initial();
        let mut time = 0.;
        let mut calls = 0;
        let mut ck = 0.;
        let mut cr = 0.;
        for frame in 1..=16 {
            if frame == 9 {
                archive.settings.reset_lumping_error();
            }
            let dt = if frame <= 8 { 1. / 32. } else { 1. / 64. };
            state = archive
                .settings
                .step(time, state, dt, |t, x, v, p| {
                    calls += 1;
                    if let Some(p) = p {
                        ck = p.stiffness;
                        cr = p.damping;
                        p.error += 0.125;
                    }
                    Ok([
                        (1. + t.cos() - 3.5 * x[0] - 0.25 * v[0] + 0.75 * x[1]) / 2.,
                        (0.5 * t - 2. * x[1] - 0.125 * v[1] + 0.75 * x[0]) / 3.,
                    ])
                })
                .unwrap();
            time += dt;
            let r: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 14);
            assert_eq!(
                r[..8],
                [
                    id as f64,
                    frame as f64,
                    method as f64,
                    calls as f64,
                    time,
                    ck,
                    cr,
                    archive.settings.lumping_error()
                ]
            );
            let fields = state
                .position
                .into_iter()
                .chain(state.velocity)
                .chain(state.acceleration);
            for (i, (x, y)) in fields.zip(&r[8..]).enumerate() {
                assert!(
                    (x - y).abs() < 2e-14,
                    "case {id} frame {frame} field {i}: {x} vs {y}"
                );
            }
        }
        assert_eq!(archive.to_json(), Some(json));
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_callback_and_invalid_arguments_preserve_controls() {
    let mut stepper = ExplicitStepper {
        method: ExplicitMethod::RungeKutta,
        penalty: Some(ConstraintPenalty::default()),
    };
    let before = stepper;
    let mut calls = 0;
    let result = stepper.step(0., initial(), 0.1, |_, _, _, p| {
        calls += 1;
        p.unwrap().error = 1.;
        if calls == 3 {
            Err(LinearError::NoConvergence)
        } else {
            Ok([0., 0.])
        }
    });
    assert_eq!(result, Err(LinearError::NoConvergence));
    assert_eq!(calls, 3);
    assert_eq!(stepper, before);
    assert_eq!(
        stepper.step(0., initial(), 0.1, |_, _, _, _| Ok([0., f64::NAN])),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(
        stepper.set_constraints_as_penalty(Some((-1., 0.))),
        Err(LinearError::InvalidInput)
    );
    assert_eq!(stepper, before);
    stepper.set_constraints_as_penalty(None).unwrap();
    assert!(stepper.penalty.is_none());
    stepper
        .set_constraints_as_penalty(Some((175., 0.75)))
        .unwrap();
    assert_eq!(stepper.penalty.unwrap().stiffness, 175.);
}

#[test]
fn reject_unknown_classes_versions_references_and_duplicate_ids() {
    let archive = ExplicitArchive::from_json(RECORDS[1]).unwrap();
    let text = archive.to_json().unwrap();
    for (from, to) in [
        ("ChTimestepperEulerExplicitIorder", "ChTimestepperNewmark"),
        ("1000000002", "1000000001"),
        ("1000000001", "0"),
        (r#""_version":1"#, r#""_version":2"#),
        (r#""Ck_penalty":1000"#, r#""Ck_penalty":-1"#),
        (r#""c_penalty""#, r#""verbose":true,"c_penalty""#),
        ("Cr_penalty", "error"),
    ] {
        let invalid = text.replace(from, to);
        assert_ne!(invalid, text);
        assert!(ExplicitArchive::from_json(&invalid).is_none());
    }
    let invalid = ExplicitArchive::from_json(RECORDS[0])
        .unwrap()
        .to_json()
        .unwrap()
        .replace(r#""_reference_ID":0"#, r#""_reference_ID":1"#);
    assert!(ExplicitArchive::from_json(&invalid).is_none());
    assert!(ExplicitArchive {
        penalty_id: None,
        ..archive
    }
    .to_json()
    .is_none());
}
