//! ChTimestepperHHT value and shared pointer settings. Re-import files in
//! CHRONO_HHT_REWRITE_DIR with src/tests/rust/hht-archive.sh.
use chrono_rs::{
    chrono_archive::HhtArchive,
    constrained_hht::{
        AdaptiveHht, JacobianUpdate, SliderAssembly, SliderJoint, SliderPendulum, StepControl,
    },
    linear::LinearError,
};

const CASES: [&str; 6] = [
    include_str!("hht-archive-0.json"),
    include_str!("hht-archive-1.json"),
    include_str!("hht-archive-2.json"),
    include_str!("hht-archive-3.json"),
    include_str!("hht-archive-4.json"),
    include_str!("hht-archive-5.json"),
];

#[test]
fn restore_newton_controls_and_apply_to_both_joint_formulations() {
    let mut rows = include_str!("hht-archive.csv").lines();
    for (id, json) in CASES.into_iter().enumerate() {
        let a = HhtArchive::from_json(json).unwrap();
        assert_eq!(a.object_id, (id % 2 == 1).then_some(1_000_000_001));
        assert_eq!(a.settings.timestepper_type(), "HHT");
        if id == 0 {
            assert_eq!(a, HhtArchive::default());
        } else {
            assert_eq!(a.relative_tolerance, 1e-5);
            assert_eq!(a.settings.state_tolerance, 1e-8);
            assert_eq!(a.settings.multiplier_tolerance, 2e-8);
        }
        let rewrite = a.to_json().unwrap();
        assert_eq!(HhtArchive::from_json(&rewrite), Some(a));
        if let Some(dir) = std::env::var_os("CHRONO_HHT_REWRITE_DIR") {
            let path = std::path::Path::new(&dir).join(format!("hht-archive-{id}.json"));
            std::fs::write(path, rewrite).unwrap();
        }
        let (settings, mut control) = a.configuration().unwrap();
        assert_eq!(
            control,
            StepControl {
                relative_tolerance: a.relative_tolerance,
                ..Default::default()
            }
        );
        let joint = if id % 2 == 0 {
            SliderJoint::Lock
        } else {
            SliderJoint::Mate
        };
        let mut assembly =
            SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0., 0., false).unwrap();
        assert_eq!(assembly.jacobian_update(), JacobianUpdate::EveryStep);
        for frame in 1..=8 {
            let r: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 31);
            let mut original = AdaptiveHht::default();
            original.set_alpha(r[2]).unwrap();
            assert_eq!(original.alpha, settings.alpha);
            assert_eq!(original.coefficients(), settings.coefficients());
            let k = if (5..=6).contains(&frame) { 8000. } else { 10. };
            assembly
                .step_controlled(1. / 64., k, settings, &mut control)
                .unwrap();
            let counts = assembly.counts();
            let state = assembly.state();
            assert_eq!(
                r[..9],
                [
                    id as f64,
                    f64::from(frame),
                    r[2],
                    settings.alpha,
                    settings.max_iterations as f64,
                    counts.iterations as f64,
                    counts.setup_calls as f64,
                    counts.solve_calls as f64,
                    state.time
                ]
            );
            let planar = |v: [f64; 12]| [v[0], v[6], v[7], v[11]];
            let actual = planar(state.position)
                .into_iter()
                .chain(planar(state.velocity))
                .chain(planar(state.acceleration))
                .chain(state.multipliers);
            for (j, (x, y)) in actual.zip(&r[9..]).enumerate() {
                let limit = if j < 8 { 2e-12 } else { 2e-9 };
                assert!(
                    (x - y).abs() < limit,
                    "case {id} frame {frame} field {j}, {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn reject_bad_coefficients_versions_controls_and_transient_data() {
    let mut a = HhtArchive::from_json(CASES[1]).unwrap();
    let doc = a.to_json().unwrap();
    for (from, to) in [
        ("ChTimestepperHHT", "ChTimestepperNewmark"),
        ("1000000001", "0"),
        ("\"_version\":1", "\"_version\":0"),
        ("\"max_iters\":6", "\"max_iters\":6.0"),
        ("\"max_iters\":6", "\"max_iters\":0"),
        ("\"alpha\":-0.125", "\"alpha\":0.125"),
        ("\"beta\":0.31640625", "\"beta\":0.25"),
        ("\"gamma\":0.625", "\"gamma\":0.5"),
        ("\"reltol\"", "\"verbose\":true,\"reltol\""),
        ("\"reltol\"", "\"reltol\":1,\"reltol\""),
        ("\"reltol\"", "\"jacobian_update_method\":0,\"reltol\""),
    ] {
        let invalid = doc.replacen(from, to, 1);
        assert_ne!(invalid, doc);
        assert!(HhtArchive::from_json(&invalid).is_none());
    }
    let before = a;
    for invalid in [f64::INFINITY, f64::NEG_INFINITY, f64::NAN] {
        assert_eq!(
            a.settings.set_alpha(invalid),
            Err(LinearError::InvalidInput)
        );
        assert_eq!(a, before);
    }
    a.settings.set_alpha(-0.25).unwrap();
    assert_eq!(HhtArchive::from_json(&a.to_json().unwrap()), Some(a));
    for bad in [
        HhtArchive {
            object_id: Some(0),
            ..a
        },
        HhtArchive {
            relative_tolerance: -1.,
            ..a
        },
        HhtArchive {
            settings: AdaptiveHht {
                alpha: 1.,
                ..a.settings
            },
            ..a
        },
        HhtArchive {
            settings: AdaptiveHht {
                state_tolerance: 0.,
                ..a.settings
            },
            ..a
        },
    ] {
        assert!(bad.configuration().is_none());
        assert!(bad.to_json().is_none());
    }
}
