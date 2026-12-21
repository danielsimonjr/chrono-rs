use chrono_rs::chrono_archive::SequenceArchive;

const JSON: &str = include_str!("sequence-edit.json");

#[test]
fn shared_ramp_edit_and_setup_match_cpp() {
    replay(
        JSON,
        include_str!("sequence-edit.csv"),
        1000000002,
        1000000001,
    );
}

const OPERATOR: &str = include_str!("sequence-operator.json");

#[test]
fn nested_shared_operator_matches_cpp() {
    replay(
        OPERATOR,
        include_str!("sequence-operator.csv"),
        1000000003,
        1000000003,
    );
}

fn replay(json: &str, csv: &str, middle: u32, ramp: u32) {
    let mut sequence = SequenceArchive::from_json(json).unwrap();
    let ids = sequence.function_ids().to_vec();
    assert_eq!(ids, [1000000001, middle, 1000000001]);
    assert_eq!(sequence.ramp_ids().collect::<Vec<_>>(), [ramp]);
    assert_eq!((sequence.start(), sequence.end()), (-0.5, 2.));
    let mut rows = csv.lines();
    for phase in 0..3 {
        if phase == 1 {
            assert!(sequence.set_ramp_slope(ramp, 3.25));
        } else if phase == 2 {
            assert!(sequence.setup());
        }
        let text = sequence.to_json().unwrap();
        let copy = SequenceArchive::from_json(&text).unwrap();
        assert_eq!(copy.function_ids(), ids);
        assert_eq!(copy.to_json().unwrap(), text);
        for _ in 0..17 {
            let r: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(r.len(), 7);
            assert_eq!(r[0], phase as f64);
            let x = r[1];
            assert_eq!(copy.weight(x), Some(r[6]));
            let sample = sequence.sample(x).unwrap();
            assert_eq!(copy.sample(x), Some(sample));
            for (i, v) in sample.into_iter().enumerate() {
                let tol = if i == 3 { 1e-8 } else { 1e-13 };
                assert!(
                    (v - r[i + 2]).abs() < tol,
                    "phase {phase}, x={x}, d{i}: {v} vs {}",
                    r[i + 2]
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn reject_bad_timeline_aliases_and_edits() {
    for bad in [
        JSON.replace("1000000002", "1000000001"),
        JSON.replace("_reference_ID", "_object_ID"),
        JSON.replace("_version_ChFunctionSequence", "_version_Unknown"),
        JSON.replacen("\"t_end\"", "\"invalid\"", 1),
        JSON.replace("ChFunctionSine", "ChFunctionUnknown"),
        OPERATOR.replace("MUL", "INVALID"),
        OPERATOR.replace("m_first_fun", "missing"),
        OPERATOR.replace("1000000004", "1000000002"),
    ] {
        assert!(SequenceArchive::from_json(&bad).is_none());
    }
    let mut sequence = SequenceArchive::from_json(JSON).unwrap();
    let before = sequence.to_json();
    assert!(!sequence.set_ramp_slope(0, 0.));
    assert!(!sequence.set_ramp_slope(1000000002, 0.));
    assert!(!sequence.set_ramp_slope(1000000001, f64::NAN));
    assert_eq!(sequence.to_json(), before);
    assert!(sequence.sample(f64::INFINITY).is_none());
}

#[test]
fn non_ramp_and_singular_operator_edits_roll_back() {
    // The shared ramp is also the denominator. A slope of -1.25 makes
    // the divisor zero at the first segment's endpoint.
    let mut sequence = SequenceArchive::from_json(&OPERATOR.replace("MUL", "DIV")).unwrap();
    let before = sequence.to_json();
    assert!(!sequence.set_ramp_slope(1000000001, 0.));
    assert!(!sequence.set_ramp_slope(1000000003, -1.25));
    assert_eq!(sequence.to_json(), before);
}
