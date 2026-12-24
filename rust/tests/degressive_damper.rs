//! Replays degressive-damper.csv (src/tests/rust/degressive-damper.sh): DegressiveDamperForce from its four constructors,
//! through the JSON keys of [chrono_rs::tsda], and the `mbs_yaml` keys. The unit tests of `physics::checkpoint` cover the checkpoint record.
use chrono_rs::{
    mbs_yaml::description::{MbsDescription, TsdaForce},
    tsda::{ForceLaw, Response},
};

// Relative to max(1, |force|), declared before the comparison: both sides evaluate one closed formula.
const TOLERANCE: f64 = 1e-14;

#[test]
fn the_four_constructors_match_chrono() {
    let (mut worst, mut split) = (0_f64, 0);
    for line in include_str!("degressive-damper.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        let [id, c, e, dc, de, speed, force] = row[..] else {
            panic!("{line}")
        };
        let text = match id as usize {
            0 => format!(r#"{{"Damping Coefficient":{c}}}"#),
            1 => format!(
                r#"{{"Damping Coefficient Compression":{c},"Damping Coefficient Expansion":{e}}}"#
            ),
            2 => format!(
                r#"{{"Damping Coefficient":{c},"Degressivity Compression":{dc},"Degressivity Expansion":{de}}}"#
            ),
            _ => format!(
                r#"{{"Damping Coefficient Compression":{c},"Degressivity Compression":{dc},"Damping Coefficient Expansion":{e},"Degressivity Expansion":{de}}}"#
            ),
        };
        let law = ForceLaw::from_json(&text).unwrap();
        if id == 1. || id == 3. {
            split += 1;
            assert_eq!(
                law.damper,
                Response::Degressive {
                    coefficients: [c, e],
                    compression: dc,
                    expansion: de
                }
            );
        }
        let actual = law.force(1., speed);
        let error = (actual - force).abs() / force.abs().max(1.);
        assert!(error <= TOLERANCE, "{line}: {actual}");
        worst = worst.max(error);
    }
    assert_eq!(split, 44);
    eprintln!("largest relative error {worst:.2e}");
}

fn read(keys: &str) -> Option<MbsDescription> {
    let text = format!(
        "chrono-version: 11.0\nmodel:\n  bodies:\n    - name: a\n      location: [0, 0, 0]\n      fixed: true\n    - name: b\n      location: [1, 0, 0]\n      mass: 1\n      inertia:\n        moments: [1, 1, 1]\n  tsdas:\n    - name: shock\n      body1: a\n      body2: b\n      point1: [0, 0, 0]\n      point2: [1, 0, 0]\n{keys}"
    );
    let mut d = MbsDescription::default();
    d.read_model("model.yaml", &text, ".", &|_| false)
        .ok()
        .map(|()| d)
}

#[test]
fn yaml_takes_a_coefficient_per_stroke() {
    let force = |keys: &str| read(keys).map(|d| d.tsdas[0].1.force.clone());
    let law = |c, compression, expansion| {
        Some(Some(TsdaForce::DegressiveDamper {
            c,
            compression,
            expansion,
        }))
    };
    let split =
        "      damping_coefficient_compression: 12\n      damping_coefficient_expansion: 26\n";
    let degressive = "      degressivity_compression: 3\n      degressivity_expansion: 1\n";
    assert_eq!(
        force(&format!("{split}{degressive}")),
        law([12., 26.], 3., 1.)
    );
    assert_eq!(force(split), law([12., 26.], 0., 0.));
    assert_eq!(
        force(&format!("      damping_coefficient: 12\n{degressive}")),
        law([12.; 2], 3., 1.)
    );
    // One stroke alone selects no law, and a value that is no number is refused.
    assert_eq!(
        force("      damping_coefficient_compression: 12\n"),
        Some(None)
    );
    assert!(force(&split.replace("26", "soft")).is_none());
}
