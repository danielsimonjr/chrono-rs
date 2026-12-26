//! The checks of SynFlatBuffers_generated.h against the compiled header
//! (synchrono-schema.txt of src/tests/rust/synchrono-exchange.sh): the verdict
//! of VerifySizePrefixedBufferBuffer and VerifyBufferBuffer for every shorter
//! length and two changes of every byte of one buffer of each message,
//! VerifyTypeVector of the three unions, and message_as_* and description_as_*
//! of every agent union. Exact.
use chrono_rs::synchrono::messages::{
    agent_table, decode_buffer, decode_plain_buffer, encode_buffer, MessageError, Payload,
};
use chrono_rs::synchrono::schema::{verify_buffer, verify_types, SchemaEnum};

fn rows(kind: &str) -> Vec<Vec<&'static str>> {
    include_str!("synchrono-schema.txt")
        .lines()
        .map(|line| line.split('\t').collect::<Vec<_>>())
        .filter(|v| v[0] == kind)
        .map(|v| v[1..].to_vec())
        .collect()
}

fn bytes(hex: &str) -> Vec<u8> {
    (0..hex.len() / 2)
        .map(|k| u8::from_str_radix(&hex[2 * k..2 * k + 2], 16).unwrap())
        .collect()
}

#[test]
fn every_changed_buffer_gets_the_verdict_of_the_generated_check() {
    let mut checked = 0;
    let mut messages = Vec::new();
    let rows = rows("buffer");
    assert_eq!(rows.len(), 28);
    for row in rows {
        let (sized, name, data) = (row[0] == "1", row[1], bytes(row[2]));
        assert!(verify_buffer(&data, sized), "{name}");
        let mut verdict = |b: &[u8], want: u8, what: &str, at: usize| {
            assert_eq!(
                verify_buffer(b, sized),
                want == b'1',
                "{name} {sized} {what} {at}"
            );
            // The decoder is stricter: it never reads what the check refuses.
            let decoded = if sized {
                decode_buffer(b)
            } else {
                decode_plain_buffer(b)
            };
            assert!(
                want == b'1' || decoded.is_err(),
                "{name} {sized} {what} {at}"
            );
            checked += 1;
        };
        for (n, &want) in row[3].as_bytes().iter().enumerate() {
            let mut b = data[..n].to_vec();
            if sized && n >= 4 {
                b[..4].copy_from_slice(&(n as u32 - 4).to_le_bytes());
            }
            verdict(&b, want, "cut", n);
        }
        for (k, (&flip, &bump)) in (row[4].as_bytes().iter())
            .zip(row[5].as_bytes())
            .enumerate()
        {
            let mut b = data.clone();
            b[k] ^= 0xff;
            verdict(&b, flip, "flip", k);
            b[k] = data[k].wrapping_add(1);
            verdict(&b, bump, "bump", k);
        }
        // GetSizePrefixedBuffer and GetBuffer read the same messages from their two buffers.
        if sized {
            messages = decode_buffer(&data).unwrap();
        } else {
            assert_eq!(decode_plain_buffer(&data).unwrap(), messages, "{name}");
        }
    }
    println!("{checked} verdicts");
    assert!(checked > 20_000);
}

#[test]
fn a_vector_of_union_types_gets_the_verdict_of_the_generated_check() {
    let rows = rows("types");
    assert_eq!(rows.len(), 27);
    for (k, row) in rows.iter().enumerate() {
        let union = match row[0] {
            "message" => SchemaEnum::Message,
            "agent" => SchemaEnum::Agent,
            _ => SchemaEnum::Terrain,
        };
        assert_eq!(
            verify_types(&bytes(row[1]), union),
            row[2] == "1",
            "{k} {}",
            row[0]
        );
        assert!(!verify_types(&bytes(row[1]), SchemaEnum::Color));
    }
    assert!(!verify_types(&[], SchemaEnum::Message));
}

#[test]
fn the_agent_unions_read_every_type_in_both_tables() {
    let rows = rows("union");
    assert_eq!(rows.len(), 16);
    for row in rows {
        let (described, kind, data) = (row[0] == "1", row[1], bytes(row[2]));
        let payload = agent_table(&data, 0).unwrap();
        assert_eq!(payload.agent_type().to_string(), kind);
        let value = match &payload {
            Payload::WheeledState(s) => s.time,
            Payload::WheeledDescription(d) => d.num_wheels.into(),
            Payload::TrackedState(s) => s.time,
            Payload::TrackedDescription(d) => d.num_track_shoes.into(),
            Payload::Environment(e) => e.map.state.time,
            Payload::EnvironmentDescription => 0.,
            Payload::CopterState(s) => s.time,
            Payload::CopterDescription(d) => d.num_props.into(),
            other => panic!("{other:?}"),
        };
        assert_eq!(value, row[3].parse::<f64>().unwrap());
        // The factory takes a state only from a State and a description only from a Description.
        let own = matches!(kind, "2" | "4" | "6" | "8") == described;
        assert_eq!(decode_buffer(&data).is_ok(), own, "{described} {kind}");
        if own {
            // Rust writes the same message again, the environment description without fields too.
            let messages = decode_buffer(&data).unwrap();
            assert_eq!(messages[0].payload, payload);
            assert_eq!(
                decode_buffer(&encode_buffer(&messages).unwrap()),
                Ok(messages)
            );
        }
        assert!(agent_table(&data, 1).is_err());
        assert!(agent_table(&data[..data.len() - 1], 0).is_err());
    }
}

/// NONE passes the check of the library, as each type outside a union does,
/// and the decoder refuses it: the types of the message and of its agent state,
/// and the type of an SCM terrain.
#[test]
fn a_union_without_a_type_is_refused() {
    let state = bytes(rows("union")[0][2]);
    let scm = rows("buffer").into_iter().find(|r| r[..2] == ["1", "scm"]);
    for (data, types) in [(state, 2), (bytes(scm.unwrap()[2]), 1)] {
        let refused = (0..data.len()).filter(|&k| {
            let mut b = data.clone();
            b[k] = 0;
            data[k] == 1
                && verify_buffer(&b, true)
                && decode_buffer(&b) == Err(MessageError::Unsupported)
        });
        assert_eq!(refused.count(), types);
    }
}

/// A wheel list that uses one pose `count` times: a new list at the end of the
/// buffer of a wheeled state, and a copy of its first wheel pose behind it.
fn shared_pose(count: u32) -> Vec<u8> {
    let mut data = bytes(rows("buffer")[0][2]);
    let word = |k: usize| u32::from_le_bytes(data[k..k + 4].try_into().unwrap()) as usize;
    let size = data.len();
    // The list of the two wheels, the field that leads to it and the first pose.
    let list = (4..size - 12)
        .step_by(4)
        .find(|&k| word(k) == 2 && word(k + 4) > 100 && k + 8 + word(k + 8) < size)
        .unwrap();
    let field = (4..list).step_by(4).find(|&k| k + word(k) == list).unwrap();
    let pose = list + 4 + word(list + 4);
    let start = size;
    // The pose keeps its alignment to 8 bytes behind the size in front.
    let mut at = start + 4 + 4 * count as usize;
    at += (pose % 8 + 8 - at % 8) % 8;
    // The pose with all that lies behind it, its vectors and vtables, whose offsets are relative.
    let copy = data[pose..].to_vec();
    data.extend(count.to_le_bytes());
    for k in 0..count as usize {
        data.extend((at as u32 - (start + 4 + 4 * k) as u32).to_le_bytes());
    }
    data.resize(at, 0);
    data.extend(copy);
    data[field..field + 4].copy_from_slice(&((start - field) as u32).to_le_bytes());
    let size = data.len() as u32 - 4;
    data[..4].copy_from_slice(&size.to_le_bytes());
    data
}

/// The check of the library accepts one pose used many times. The decoder
/// refuses it, since 4 bytes would become a pose of 21 numbers.
#[test]
fn a_table_used_many_times_is_not_decoded() {
    let data = shared_pose(1);
    assert!(verify_buffer(&data, true));
    let wheels = |data: &[u8]| match &decode_buffer(data).unwrap()[0].payload {
        Payload::WheeledState(s) => s.wheels.clone(),
        other => panic!("{other:?}"),
    };
    let own = wheels(&bytes(rows("buffer")[0][2]));
    assert_eq!(wheels(&data), own[..1]);
    let data = shared_pose(2000);
    assert!(verify_buffer(&data, true));
    assert!(decode_buffer(&data).is_err());
}
