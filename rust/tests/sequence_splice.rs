//! C++ ChFunctionSequence edits under two ChFunctionRotationAxis commands.
use chrono_rs::chrono_archive::SequenceArchive;

const JSON: &str = include_str!("sequence-motion.json");
const SQUARE: u32 = 1000000003;
const RAMP: u32 = 1000000004;

fn reload(graph: &SequenceArchive) -> SequenceArchive {
    let text = graph.to_json().unwrap();
    let copy = SequenceArchive::from_json(&text).unwrap();
    assert_eq!(copy.to_json().unwrap(), text);
    copy
}

#[test]
fn edits_match_shared_commands_in_chrono() {
    let mut graph = SequenceArchive::from_json(JSON).unwrap();
    let mut rows = include_str!("sequence-splice.csv").lines();
    for phase in 0..12 {
        match phase {
            1 => assert!(graph.remove(0)),
            2 | 8 | 11 => graph = reload(&graph),
            3 => assert!(graph.insert_shared(0, SQUARE, 0.25, 3., [false; 3])),
            4 => assert!(graph.insert_shared(2, RAMP, 0.75, 0.25, [true; 3])),
            5 => assert!(graph.remove(1)),
            6 => assert!(graph.insert_shared(3, SQUARE, 0.375, 4., [true, false, true])),
            7 => {
                assert!(graph.set_ramp_slope(RAMP, 3.25));
                assert!(graph.remove(3));
            }
            9 => assert!(graph.setup()),
            10 => {
                assert!(graph.remove(0));
                assert!(graph.remove(1));
            }
            _ => {}
        }
        let copy = reload(&graph);
        assert_eq!(graph.ramp_ids().collect::<Vec<_>>(), [RAMP]);
        for _ in 0..14 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 41);
            assert_eq!(row[0], f64::from(phase));
            let t = row[1];
            assert_eq!(graph.start(), row[2]);
            let n = graph.function_ids().len();
            assert_eq!(n as f64, row[3]);
            let times = graph.event_times();
            assert_eq!(times.len(), n + 1);
            assert_eq!(graph.end(), times[n]);
            for (i, &id) in graph.function_ids().iter().enumerate() {
                let j = 4 + 3 * i;
                assert_eq!(id, if row[j] == 1. { SQUARE } else { RAMP });
                assert_eq!(times[i..=i + 1], row[j + 1..=j + 2]);
            }
            let mut actual = graph.sample(t).unwrap().to_vec();
            assert_eq!(graph.sample(t), copy.sample(t));
            actual.push(graph.weight(t).unwrap());
            for rotation in graph.rotations(t).unwrap() {
                let q = rotation.rotation;
                let v = rotation.angular_velocity;
                let a = rotation.angular_acceleration;
                actual.extend([q.w, q.x, q.y, q.z, v.x, v.y, v.z, a.x, a.y, a.z]);
            }
            assert_eq!(actual.len(), 25);
            for (i, (&v, &expected)) in actual.iter().zip(&row[16..]).enumerate() {
                let tol = if i == 3 { 1e-8 } else { 1e-13 };
                assert!(
                    (v - expected).abs() < tol,
                    "phase {phase} at {t}, field {i}: {v} vs {expected}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn promote_nested_operator_and_drop_unreachable_definitions() {
    let mut graph = SequenceArchive::from_json(include_str!("sequence-operator.json")).unwrap();
    // Move the nested sum ahead of its parent. The version tag must move too.
    assert!(graph.insert_shared(0, 1000000002, 0.25, 1., [false; 3]));
    let mut copy = reload(&graph);
    assert_eq!(copy.sample(-0.5).unwrap()[0], 1.625);
    assert!(copy.remove(0));
    assert!(copy.remove(0));
    assert!(copy.remove(1));
    assert_eq!(copy.function_ids(), &[1000000003]);
    assert_eq!(copy.event_times(), &[0.75, 1.25]);
    assert!(!copy.insert_shared(1, 1000000002, 1., 1., [false; 3]));
    assert!(!copy.remove(0));
    assert_eq!(copy.sample(0.).unwrap(), [0.; 4]);
    assert!(copy.setup());
    assert_eq!(copy.event_times(), &[-0.5, 0.]);
}

#[test]
fn failed_edits_leave_definitions_and_timing_unchanged() {
    let mut graph = SequenceArchive::from_json(&JSON.replace("MUL", "DIV")).unwrap();
    let before = graph.to_json().unwrap();
    // The shared ramp is zero at t=.625, so Setup would evaluate 0/0.
    for duration in [0.625, 0., -1., f64::MAX, f64::NAN, f64::INFINITY] {
        assert!(!graph.insert_shared(0, SQUARE, duration, 1., [false; 3]));
    }
    assert!(!graph.insert_shared(4, RAMP, 1., 1., [true; 3]));
    assert!(!graph.insert_shared(1, RAMP, 1., f64::INFINITY, [false; 3]));
    assert!(!graph.insert_shared(1, 0, 1., 1., [false; 3]));
    assert!(!graph.remove(usize::MAX));
    assert_eq!(graph.to_json().unwrap(), before);
}
