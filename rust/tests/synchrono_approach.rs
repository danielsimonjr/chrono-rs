//! SynApproachMessage sent alone, against synchrono-approach.sh: the bytes of
//! SynFlatBuffersManager, the fields of the class's ConvertFromFlatBuffers
//! and the SynMessageFactory refusal of `compiled_quirks`.
use chrono_rs::synchrono::messages::*;

fn cases() -> Vec<(String, Vec<u8>)> {
    include_str!("synchrono-approach.hex")
        .lines()
        .map(|line| {
            let (name, hex) = line.split_once(' ').unwrap();
            let bytes = (0..hex.len())
                .step_by(2)
                .map(|j| u8::from_str_radix(&hex[j..j + 2], 16).unwrap())
                .collect();
            (name.to_owned(), bytes)
        })
        .collect()
}

fn tokens(e: &Envelope) -> Vec<f64> {
    let k = |k: AgentKey| [k.node as f64, k.agent as f64];
    let mut out = [k(e.source), k(e.destination)].concat();
    match &e.payload {
        Payload::Approach(a) => {
            out.extend([a.time, a.lanes.len() as f64]);
            for lane in &a.lanes {
                out.extend([lane.width, lane.control_points.len() as f64]);
                out.extend(lane.control_points.iter().flatten());
            }
        }
        _ => out.extend([-1., -1.]),
    }
    out
}

fn lanes() -> ApproachState {
    ApproachState {
        time: 2.25,
        lanes: vec![
            ApproachLane {
                width: 3.5,
                control_points: vec![[0., 1., 2.], [-10.5, 0.125, -0.0], [1e-300, -7., 1e300]],
            },
            ApproachLane {
                width: -0.0,
                control_points: vec![],
            },
            ApproachLane {
                width: 2.75,
                control_points: vec![[4., 5., 6.]],
            },
        ],
    }
}

fn envelope(source: (i32, i32), destination: (i32, i32), payload: Payload) -> Envelope {
    Envelope {
        source: AgentKey::new(source.0, source.1),
        destination: AgentKey::new(destination.0, destination.1),
        payload,
    }
}

#[test]
fn approach_messages_match_the_cpp_class() {
    let csv: Vec<Vec<&str>> = include_str!("synchrono-approach.csv")
        .lines()
        .map(|l| l.split(',').collect())
        .collect();
    assert_eq!(csv.len(), 5);
    let built = [
        (
            "approach_lanes",
            vec![envelope((1, 2), (-1, -1), Payload::Approach(lanes()))],
        ),
        (
            "approach_empty",
            vec![envelope(
                (0, 0),
                (3, 4),
                Payload::Approach(ApproachState::default()),
            )],
        ),
        (
            "approach_batch",
            vec![
                envelope((1, 2), (0, 0), Payload::Simulation { quit: true }),
                envelope((1, 2), (-1, -1), Payload::Approach(lanes())),
                envelope((3, 4), (1, 2), Payload::Approach(ApproachState::default())),
            ],
        ),
    ];
    let cases = cases();
    assert_eq!(cases.len(), built.len());
    let mut rows = 0;
    for ((name, bytes), (built_name, list)) in cases.iter().zip(&built) {
        assert_eq!(name, built_name);
        // The bytes of SynApproachMessage::ConvertToFlatBuffers.
        assert_eq!(&encode_buffer(list).unwrap(), bytes, "{name}");
        // The fields of SynApproachMessage::ConvertFromFlatBuffers.
        let decoded = decode_buffer(bytes).unwrap();
        let expected: Vec<_> = csv.iter().filter(|r| r[0] == name).collect();
        assert_eq!(decoded.len(), expected.len());
        for (i, (e, row)) in decoded.iter().zip(&expected).enumerate() {
            assert_eq!(row[1], i.to_string());
            // The factory accepts none of these buffers.
            assert_eq!(row[2], "0");
            let want: Vec<f64> = row[3..].iter().map(|v| v.parse().unwrap()).collect();
            assert_eq!(tokens(e), want, "{name}[{i}]");
            rows += 1;
        }
        assert_eq!(
            decode_buffer_with(bytes, true),
            Err(MessageError::Unsupported)
        );
    }
    assert_eq!(rows, 5);
}

#[test]
fn approach_limits_and_damage() {
    let too_many = ApproachState {
        lanes: vec![ApproachLane::default(); 1 << 20],
        ..Default::default()
    };
    assert!(encode_buffer(&[envelope((0, 0), (0, 0), Payload::Approach(too_many))]).is_none());
    let (_, bytes) = &cases()[0];
    for len in 0..bytes.len() {
        assert!(decode_buffer(&bytes[..len]).is_err(), "cut at {len}");
    }
    for at in 0..bytes.len() {
        let mut damaged = bytes.clone();
        damaged[at] ^= 0xff;
        let _ = decode_buffer(&damaged);
    }
    // The JSON form carries the approach too.
    let list = decode_buffer(bytes).unwrap();
    let text = chrono_rs::synchrono::envelopes_to_json(&list);
    assert_eq!(
        chrono_rs::synchrono::envelopes_from_json(&text).unwrap(),
        list
    );
}
