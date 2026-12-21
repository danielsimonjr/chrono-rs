//! Shared scalar profiles saved, edited and stepped by ChArchiveInJSON.
use chrono_rs::chrono_archive::{SequenceArchive, SystemArchive};

const PROFILES: [&str; 5] = [
    include_str!("archive-profiles-0.json"),
    include_str!("archive-profiles-1.json"),
    include_str!("archive-profiles-2.json"),
    include_str!("archive-profiles-3.json"),
    include_str!("archive-profiles-4.json"),
];
const SEQUENCE: &str = include_str!("archive-profiles-5.json");
const DT: f64 = 1. / 128.;

fn near(expected: &[f64], actual: &[f64]) {
    assert_eq!(actual.len(), expected.len());
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        assert!((a - b).abs() < 1e-10, "field {i}: {a} vs {b}");
    }
}

#[test]
fn shared_profiles_match_cpp_before_and_after_edit() {
    let sequence = SequenceArchive::from_json(SEQUENCE).unwrap();
    let restored = SequenceArchive::from_json(&sequence.to_json().unwrap()).unwrap();
    let ids = restored.function_ids();
    assert_eq!(ids.len(), 6);
    assert_eq!(ids[0], ids[5]);
    let mut rows = include_str!("archive-profiles.csv").lines();
    for (profile, input) in PROFILES.into_iter().enumerate() {
        let mut model = SystemArchive::parse(input).unwrap();
        let operator = model.motor_ids(0).unwrap()[3];
        let id = model.motor_ids(1).unwrap()[3];
        assert_eq!(model.motor_ids(2).unwrap()[3], id);
        assert_ne!(id, operator);
        for edit in 0..2 {
            if edit == 1 {
                if profile == 0 {
                    assert!(model.set_polynomial(id, &[0., 0.125, -2.]));
                } else {
                    assert!(model.set_height(id, -0.03125));
                }
            }
            let json = model.to_json().unwrap();
            assert_eq!(json.matches(&format!(r#""_reference_ID":{id}"#)).count(), 2);
            let loaded = SystemArchive::parse(&json).unwrap();
            assert_eq!(loaded.to_json().unwrap(), json);
            let mut sim = loaded.simulation().unwrap();
            for step in 1..=18 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 20);
                let t = sim.time();
                assert_eq!(
                    row[..4],
                    [profile as f64, f64::from(edit), f64::from(step), t]
                );
                let sample = loaded.sample(id, t).unwrap();
                near(&row[4..8], &sample);
                near(
                    &[-2. * sample[0]],
                    &loaded.sample(operator, t).unwrap()[..1],
                );
                if edit == 0 {
                    near(
                        &row[4..7],
                        &restored.sample(0.25 * profile as f64 + t).unwrap()[..3],
                    );
                    if profile == 0 {
                        near(&row[4..7], &restored.sample(1.25 + t).unwrap()[..3]);
                    }
                }
                sim.step(DT).unwrap();
                for (i, body) in sim.bodies()[1..].iter().enumerate() {
                    let start = 8 + i * 4;
                    near(
                        &row[start..start + 4],
                        &[
                            body.orientation.w,
                            body.orientation.z,
                            body.angular_velocity.z,
                            sim.torque(i).unwrap(),
                        ],
                    );
                }
                if step == 8 {
                    let mut restart =
                        SystemArchive::from_checkpoint(&sim.checkpoint_json().unwrap()).unwrap();
                    assert!(!restart.set_height(id, 0.));
                    assert!(!restart.set_polynomial(id, &[0.]));
                    sim = restart.simulation().unwrap();
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_definition_or_edit_is_rejected_without_mutating_aliases() {
    for (i, input) in PROFILES.into_iter().enumerate() {
        let mut archive = SystemArchive::parse(input).unwrap();
        let original = archive.to_json().unwrap();
        let id = archive.motor_ids(1).unwrap()[3];
        let bad = match i {
            0 => original.replace(r#""m_coeffs":[0.0,-0.25,4.0,-8.0]"#, r#""m_coeffs":[]"#),
            1 => original.replace(r#""m_x_start":0.015625"#, r#""m_x_start":0.109375"#),
            2 => original.replace(r#""m_width":0.125"#, r#""m_width":0"#),
            3 => original.replace(
                r#""m_width":0.125"#,
                r#""m_width":0.125,"_version_ChFunctionCycloidal":0"#,
            ),
            _ => original.replace(r#""m_accel2_start":0.75"#, r#""m_accel2_start":0.125"#),
        };
        assert_ne!(original, bad);
        assert!(SystemArchive::parse(&bad).is_none());
        assert!(!archive.set_height(id, f64::NAN));
        assert!(!archive.set_polynomial(id, &[]));
        assert!(!archive.set_polynomial(id, &[0.; 65]));
        assert!(!archive.set_polynomial(id, &[f64::INFINITY]));
        assert!(!archive.set_constant(id, 1.));
        if i == 0 {
            assert!(!archive.set_height(id, 1.));
        } else {
            assert!(!archive.set_polynomial(id, &[1.]));
        }
        assert_eq!(archive.to_json().unwrap(), original);
    }
}

#[test]
fn polynomial_limits_and_constant_operand_edit() {
    let mut archive = SystemArchive::parse(PROFILES[0]).unwrap();
    let id = archive.motor_ids(1).unwrap()[3];
    let operator = archive.motor_ids(0).unwrap()[3];
    assert!(archive.set_polynomial(id, &[2.; 64]));
    assert_eq!(archive.sample(id, 1.).unwrap()[0], 128.);
    assert!(archive.set_constant(1_000_000_008, 0.25));
    assert_eq!(archive.sample(operator, 1.).unwrap()[0], 32.);
    assert!(archive.set_polynomial(id, &[3.]));
    assert_eq!(archive.sample(id, -1.), Some([3., 0., 0., 0.]));
}
