use chrono_rs::{chrono_archive::SequenceArchive, math::Vec3};

const JSON: &str = include_str!("sequence-motion.json");
const RAMP: u32 = 1000000004;

#[test]
fn shared_angle_matches_cpp_at_edits_joins_and_reload() {
    let mut graph = SequenceArchive::from_json(JSON).unwrap();
    let mut rows = include_str!("sequence-motion.csv").lines();
    for phase in 0..4 {
        match phase {
            1 => assert!(graph.set_ramp_slope(RAMP, 3.25)),
            2 => assert!(graph.set_duration(1, 0.75)),
            3 => {
                let text = graph.to_json().unwrap();
                graph = SequenceArchive::from_json(&text).unwrap();
                assert_eq!(graph.to_json().unwrap(), text);
            }
            _ => {}
        }
        assert_eq!(graph.axes(), &[Vec3::Z, Vec3::new(0.6, -0.8, 0.)]);
        assert_eq!(graph.function_ids(), &[1000000003, RAMP, 1000000003]);
        assert_eq!(graph.ramp_ids().collect::<Vec<_>>(), [RAMP]);
        for _ in 0..16 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 31);
            assert_eq!(row[0], f64::from(phase));
            let t = row[1];
            assert_eq!(graph.event_times(), &row[2..6]);
            assert_eq!(graph.end(), row[5]);
            assert_eq!(graph.weight(t), Some(row[10]));
            let mut actual = graph.sample(t).unwrap().to_vec();
            actual.push(graph.weight(t).unwrap());
            for motion in graph.rotations(t).unwrap() {
                let q = motion.rotation;
                let v = motion.angular_velocity;
                let a = motion.angular_acceleration;
                actual.extend([q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]);
            }
            assert_eq!(actual.len(), 25);
            for (i, (&got, &expected)) in actual.iter().zip(&row[6..]).enumerate() {
                let tolerance = if i == 3 { 1e-8 } else { 1e-13 };
                assert!(
                    (got - expected).abs() < tolerance,
                    "phase {phase} at {t}, field {i}: {got} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_changes_preserve_both_commands() {
    let mut graph = SequenceArchive::from_json(JSON).unwrap();
    let before = graph.to_json().unwrap();
    for d in [
        0.,
        -1.,
        f64::NAN,
        f64::INFINITY,
        f64::MAX,
        f64::MIN_POSITIVE,
    ] {
        assert!(!graph.set_duration(1, d));
    }
    assert!(!graph.set_duration(3, 1.));
    assert!(!graph.set_ramp_slope(1000000002, 2.));
    assert!(graph.rotations(f64::NAN).is_none());
    assert_eq!(graph.to_json().unwrap(), before);
    for bad in [
        JSON.replace("0.6", "0.1"),
        JSON.replace("1000000005", "1000000001"),
        JSON.replace("_version_N6chrono18ChFunctionRotationE", "wrong_version"),
        JSON.replace(
            "\"_reference_ID\"\t: 1000000002",
            "\"_reference_ID\":1000000004",
        ),
    ] {
        assert_ne!(bad, JSON);
        assert!(SequenceArchive::from_json(&bad).is_none());
    }
}

#[test]
fn standalone_fillet_is_refitted_after_retiming() {
    let mut graph = SequenceArchive::from_json(include_str!("sequence-fillet.json")).unwrap();
    assert!(graph.axes().is_empty());
    assert!(graph.rotations(0.).unwrap().is_empty());
    let old = graph.event_times().to_vec();
    assert!(graph.set_duration(1, 0.875));
    assert_eq!(graph.event_times()[2], old[1] + 0.875);
    assert_ne!(graph.end(), old[3]);
    let copy = SequenceArchive::from_json(&graph.to_json().unwrap()).unwrap();
    assert_eq!(graph.event_times(), copy.event_times());
    assert_eq!(
        graph.sample(old[1] + 0.5).unwrap(),
        copy.sample(old[1] + 0.5).unwrap()
    );
}
