//! Mixed XYZ and angular commands with a shared sequence, ramp and product.
use chrono_rs::chrono_archive::SequenceArchive;
use chrono_rs::math::Vec3;

const JSON: &str = include_str!("sequence-xyz.json");
const SEQ: u32 = 1_000_000_002;
const SQUARE: u32 = 1_000_000_003;
const RAMP: u32 = 1_000_000_004;
const VERSION: &str = "_version_ChFunctionPositionXYZFunctions";

#[test]
fn shared_commands_before_and_after_setup_retiming_and_cpp_reload() {
    assert!(!JSON.contains(VERSION));
    let mut graph = SequenceArchive::from_json(JSON).unwrap();
    let mut rows = include_str!("sequence-xyz.csv").lines();
    for phase in 0..5 {
        match phase {
            1 => assert!(graph.set_ramp_slope(RAMP, -0.75)),
            2 => assert!(graph.setup()),
            3 => assert!(graph.set_duration(1, 0.75)),
            _ => {}
        }
        let text = graph.to_json().unwrap();
        assert_eq!(text.matches(VERSION).count(), 1);
        graph = SequenceArchive::from_json(&text).unwrap();
        assert_eq!(graph.to_json().unwrap(), text);
        assert_eq!(graph.axes(), &[Vec3::X, Vec3::new(0., 0.6, -0.8)]);
        assert_eq!(graph.function_ids(), &[SQUARE, RAMP, SQUARE]);
        assert_eq!(
            graph.position_ids(),
            &[
                [SEQ, RAMP, SQUARE],
                [SQUARE, SEQ, RAMP],
                [SEQ, RAMP, SQUARE]
            ]
        );
        assert_eq!(graph.ramp_ids().collect::<Vec<_>>(), [RAMP]);
        for _ in 0..16 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 58);
            assert_eq!(row[0], f64::from(phase));
            let t = row[1];
            assert_eq!(graph.event_times(), &row[2..6]);
            let mut actual = graph.sample(t).unwrap().to_vec();
            actual.push(graph.weight(t).unwrap());
            let positions = graph.positions(t).unwrap();
            assert_eq!(positions[0], positions[2]);
            for p in positions {
                for v in [p.position, p.velocity, p.acceleration] {
                    actual.extend([v.x, v.y, v.z]);
                }
            }
            for motion in graph.rotations(t).unwrap() {
                let q = motion.rotation;
                let v = motion.angular_velocity;
                let a = motion.angular_acceleration;
                actual.extend([q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]);
            }
            assert_eq!(actual.len(), 52);
            for (i, (got, expected)) in actual.iter().zip(&row[6..]).enumerate() {
                let tol = if i == 3 { 1e-8 } else { 1e-13 };
                assert!(
                    (got - expected).abs() < tol,
                    "phase {phase} at {t} field {i}: {got} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn malformed_versions_references_and_edits_are_atomic() {
    let mut graph = SequenceArchive::from_json(JSON).unwrap();
    let text = graph.to_json().unwrap();
    let initial = graph.positions(0.75).unwrap();
    for bad in [
        text.replace(&format!(r#""{VERSION}":0"#), &format!(r#""{VERSION}":1"#)),
        text.replace("_version_N6chrono18ChFunctionPositionE", "_bad"),
        text.replace("ChFunctionPositionXYZFunctions", "ChFunctionPositionLine"),
        text.replace(
            r#""_reference_ID":1000000001"#,
            r#""_reference_ID":1000000002"#,
        ),
        text.replace(
            r#""_reference_ID":1000000004"#,
            r#""_reference_ID":1000000011"#,
        ),
        text.replace(r#""py":"#, r#""bad":"#),
    ] {
        assert_ne!(bad, text);
        assert!(SequenceArchive::from_json(&bad).is_none());
    }
    assert!(graph.positions(f64::NAN).is_none());
    assert!(!graph.set_duration(0, 0.));
    assert!(!graph.set_ramp_slope(RAMP, f64::INFINITY));
    assert!(!graph.set_ramp_slope(SQUARE, 1.));
    assert_eq!(graph.positions(0.75).unwrap(), initial);
    assert_eq!(graph.to_json().unwrap(), text);
    let old = SequenceArchive::from_json(include_str!("sequence-motion.json")).unwrap();
    assert!(old.positions(0.).unwrap().is_empty());
    assert!(old.position_ids().is_empty());
}
