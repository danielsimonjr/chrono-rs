//! Generate with src/tests/rust/slider-assembly.sh BUILD OUT --checkpoint.
//! Set CHRONO_HHT_CHECKPOINT_DIR to export the records for C++ reload.
use chrono_rs::{
    constrained_hht::{AdaptiveHht, SliderAssembly, SliderJoint, SliderPendulum, StepControl},
    linear::LinearError,
};

fn slider(joint: SliderJoint) -> SliderAssembly {
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap()
}

fn checkpoint(kind: usize, frame: usize) -> &'static str {
    match frame {
        0 => [
            include_str!("hht-checkpoint/hht-0-0.txt"),
            include_str!("hht-checkpoint/hht-1-0.txt"),
        ][kind],
        8 => [
            include_str!("hht-checkpoint/hht-0-8.txt"),
            include_str!("hht-checkpoint/hht-1-8.txt"),
        ][kind],
        13 => [
            include_str!("hht-checkpoint/hht-0-13.txt"),
            include_str!("hht-checkpoint/hht-1-13.txt"),
        ][kind],
        _ => unreachable!(),
    }
}

fn numbers(text: &str) -> Vec<f64> {
    text.split_ascii_whitespace()
        .skip(1)
        .map(|s| s.parse().unwrap())
        .collect()
}

fn settings() -> AdaptiveHht {
    AdaptiveHht {
        state_tolerance: 1e-8,
        multiplier_tolerance: 1e-8,
        ..Default::default()
    }
}

#[test]
fn cpp_system_continuations_and_exact_record_rewrites() {
    let mut rows = include_str!("hht-checkpoint.csv").lines();
    assert_eq!(rows.clone().count(), 96);
    for start in [0, 8, 13] {
        for (kind, joint) in [SliderJoint::Lock, SliderJoint::Mate]
            .into_iter()
            .enumerate()
        {
            let mut assembly = slider(joint);
            let mut control = StepControl {
                relative_tolerance: 1e-5,
                ..Default::default()
            };
            let text = checkpoint(kind, start);
            assembly.load_checkpoint(text, &mut control).unwrap();
            let expected = match start {
                0 => [1e6, 0.],
                8 => [1. / 256., 0.],
                _ => [1. / 256., 8.],
            };
            assert_eq!(control.save_internal_state().unwrap(), expected);
            assert_eq!(control.relative_tolerance, 1e-5);
            let rewritten = assembly.save_checkpoint(&control).unwrap();
            assert_eq!(numbers(&rewritten), numbers(text));
            if let Some(dir) = std::env::var_os("CHRONO_HHT_CHECKPOINT_DIR") {
                std::fs::write(
                    std::path::Path::new(&dir).join(format!("hht-{kind}-{start}.txt")),
                    rewritten,
                )
                .unwrap();
            }
            for frame in start + 1..=start + 4 {
                let stiffness = if (7..=12).contains(&frame) {
                    8000.
                } else {
                    10.
                };
                let trace = assembly
                    .step_controlled(1. / 32., stiffness, settings(), &mut control)
                    .unwrap();
                let step = assembly.step_counts();
                let total = assembly.counts();
                for s in trace.substeps {
                    let r: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|v| v.parse().unwrap())
                        .collect();
                    assert_eq!(r.len(), 64);
                    assert_eq!(
                        r[..13],
                        [
                            start as f64,
                            kind as f64,
                            32.,
                            0.025,
                            1.,
                            frame as f64,
                            stiffness,
                            control.step_size,
                            control.successful_steps as f64,
                            trace.report.accepted as f64,
                            trace.report.rejected as f64,
                            trace.report.iterations as f64,
                            s.time
                        ]
                    );
                    assert_eq!(
                        r[59..],
                        [
                            step.setup_calls,
                            step.solve_calls,
                            total.iterations,
                            total.setup_calls,
                            total.solve_calls
                        ]
                        .map(|v| v as f64)
                    );
                    for (i, (x, y)) in s
                        .position
                        .into_iter()
                        .chain(s.velocity)
                        .chain(s.acceleration)
                        .chain(s.multipliers)
                        .zip(&r[13..59])
                        .enumerate()
                    {
                        assert!(
                            (x - y).abs() < if i < 24 { 2e-12 } else { 2e-9 },
                            "{joint:?} {start} at {} field {i}: {x} vs {y}",
                            s.time
                        );
                    }
                }
                let updated = assembly.save_checkpoint(&control).unwrap();
                let mut resumed = slider(joint);
                let mut stored = StepControl::default();
                resumed.load_checkpoint(&updated, &mut stored).unwrap();
                assert_eq!(stored.save_internal_state(), control.save_internal_state());
                assert_eq!(resumed.save_checkpoint(&stored).unwrap(), updated);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn fresh_system_writes_all_body_fields_and_derivatives() {
    for (kind, joint) in [SliderJoint::Lock, SliderJoint::Mate]
        .into_iter()
        .enumerate()
    {
        let mut assembly = slider(joint);
        let mut control = StepControl {
            relative_tolerance: 1e-5,
            ..Default::default()
        };
        for frame in 0..=13 {
            if frame > 0 {
                let k = if (7..=12).contains(&frame) {
                    8000.
                } else {
                    10.
                };
                assembly
                    .step_controlled(1. / 32., k, settings(), &mut control)
                    .unwrap();
            }
            if ![0, 8, 13].contains(&frame) {
                continue;
            }
            let saved = assembly.save_checkpoint(&control).unwrap();
            let expected = numbers(checkpoint(kind, frame));
            let actual = numbers(&saved);
            assert_eq!(actual.len(), 102);
            assert_eq!(expected.len(), 102);
            for (i, (x, y)) in actual.iter().zip(&expected).enumerate() {
                assert!(
                    (x - y).abs() < if i < 29 { 2e-12 } else { 2e-9 },
                    "{joint:?} frame {frame} field {i}: {x} vs {y}"
                );
            }
            assert_eq!(actual[98..], expected[98..]);
            if let Some(dir) = std::env::var_os("CHRONO_HHT_FRESH_DIR") {
                std::fs::write(
                    std::path::Path::new(&dir).join(format!("hht-{kind}-{frame}.txt")),
                    saved,
                )
                .unwrap();
            }
        }
    }
}

#[test]
fn bounded_and_atomic_for_invalid_input() {
    let mut control = StepControl::default();
    assert_eq!(control.save_internal_state(), Ok([1e6, 0.]));
    for entries in [
        &[][..],
        &[1.],
        &[1., 2., 3.],
        &[0., 0.],
        &[-1., 0.],
        &[f64::NAN, 0.],
        &[1., -1.],
        &[1., 2.5],
        &[1., 4294967296.],
    ] {
        assert_eq!(
            control.load_internal_state(entries),
            Err(LinearError::InvalidInput)
        );
        assert_eq!(control, StepControl::default());
    }
    let mut assembly = slider(SliderJoint::Mate);
    assembly
        .step_controlled(0.01, 10., settings(), &mut control)
        .unwrap();
    let original = assembly.save_checkpoint(&control).unwrap();
    let before = (*assembly.state(), assembly.counts(), control);
    let text = checkpoint(1, 8);
    for bad in [
        text.repeat(10),
        text.replace("SYSTEM", "COMPONENT"),
        text.replace("14 12", "18446744073709551615 12"),
        text.replace("72 12 1", "99999999999 12 1"),
        text.replace("41 4 0 8", "41 4 1 8"),
        text.replace("41 4 0 8", "41 4 0 18446744073709551615"),
        text.replace(" 10 1 ", " 10 2 "),
        text.replace(" 12 2 ", " 11 2 "),
        text.replace(" 12 2 ", " 12 0 "),
        text.replace("0.00390625", "NaN"),
        text.replace("0.00390625 0", "0.00390625 0.5"),
        text.replace("0.9982905622802366", "1.7"),
        text.replace("-0.46661966302351854", "0"),
        text.replace("0.00390625 0", "x00 0"),
        text[..text.len() - 3].to_string(),
        format!("{text}0\n"),
    ] {
        assert_ne!(bad, text);
        assert!(assembly.load_checkpoint(&bad, &mut control).is_err());
        assert_eq!((*assembly.state(), assembly.counts(), control), before);
        assert_eq!(assembly.save_checkpoint(&control).unwrap(), original);
    }
}
