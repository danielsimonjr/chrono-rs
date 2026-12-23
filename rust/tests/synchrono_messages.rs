//! Every SynMessage class through the C++ SynFlatBuffersManager and
//! SynMessageFactory (synchrono-messages.sh). Declared tolerance: none. The
//! Rust encoder must write the same bytes as the C++ FlatBufferBuilder, and the
//! Rust decoder must read the same values as the C++ factory, bit for bit.
use chrono_rs::json::Value;
use chrono_rs::synchrono::messages::*;
use chrono_rs::synchrono::{
    decode_messages, encode_messages, envelopes_from_json, envelopes_to_json, Message,
};

fn cases() -> Vec<(String, Vec<u8>)> {
    include_str!("synchrono-messages.hex")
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

fn pose(t: &mut Vec<String>, p: &Pose) {
    for v in p
        .pos
        .iter()
        .chain(&p.rot)
        .chain(&p.pos_dt)
        .chain(&p.rot_dt)
        .chain(&p.pos_dt2)
        .chain(&p.rot_dt2)
    {
        t.push(v.to_string());
    }
}

fn key(t: &mut Vec<String>, k: AgentKey) {
    t.push(k.node.to_string());
    t.push(k.agent.to_string());
}

fn spat(t: &mut Vec<String>, s: &SpatState) {
    t.push(s.time.to_string());
    t.push(s.lanes.len().to_string());
    for l in &s.lanes {
        for v in [l.intersection, l.approach, l.lane, i32::from(l.color)] {
            t.push(v.to_string());
        }
    }
}

fn map(t: &mut Vec<String>, m: &MapState) {
    t.push(m.time.to_string());
    t.push(m.intersections.len().to_string());
    for approaches in &m.intersections {
        t.push(approaches.len().to_string());
        for a in approaches {
            t.push(a.time.to_string());
            t.push(a.lanes.len().to_string());
            for l in &a.lanes {
                t.push(l.width.to_string());
                t.push(l.control_points.len().to_string());
                t.extend(l.control_points.iter().flatten().map(f64::to_string));
            }
        }
    }
}

// The token list of dump() in synchrono-messages.sh.
fn tokens(e: &Envelope) -> Vec<String> {
    let mut t = Vec::new();
    let kind = match &e.payload {
        Payload::WheeledState(_) => "wheeled_state",
        Payload::TrackedState(_) => "tracked_state",
        Payload::CopterState(_) => "copter_state",
        Payload::WheeledDescription(_) => "wheeled_description",
        Payload::TrackedDescription(_) => "tracked_description",
        Payload::CopterDescription(_) => "copter_description",
        Payload::Scm(_) => "scm",
        Payload::Spat(_) => "spat",
        Payload::Map(_) => "map",
        Payload::Environment(_) => "environment",
        Payload::Simulation { .. } => "simulation",
        Payload::EnvironmentDescription => "environment_description",
        Payload::Approach(_) => "approach",
    };
    t.push(kind.to_owned());
    key(&mut t, e.source);
    key(&mut t, e.destination);
    match &e.payload {
        Payload::WheeledState(s) => {
            t.push(s.time.to_string());
            t.push(s.wheels.len().to_string());
            pose(&mut t, &s.chassis);
            s.wheels.iter().for_each(|p| pose(&mut t, p));
        }
        Payload::TrackedState(s) => {
            t.push(s.time.to_string());
            for list in [&s.track_shoes, &s.sprockets, &s.idlers, &s.road_wheels] {
                t.push(list.len().to_string());
            }
            pose(&mut t, &s.chassis);
            for list in [&s.track_shoes, &s.sprockets, &s.idlers, &s.road_wheels] {
                list.iter().for_each(|p| pose(&mut t, p));
            }
        }
        Payload::CopterState(s) => {
            t.push(s.time.to_string());
            t.push(s.propellers.len().to_string());
            pose(&mut t, &s.chassis);
            s.propellers.iter().for_each(|p| pose(&mut t, p));
        }
        Payload::WheeledDescription(d) => {
            t.extend(
                [
                    &d.json,
                    &d.chassis_vis_file,
                    &d.wheel_vis_file,
                    &d.tire_vis_file,
                ]
                .map(String::clone),
            );
            t.push(d.num_wheels.to_string());
        }
        Payload::TrackedDescription(d) => {
            t.extend(
                [
                    &d.json,
                    &d.chassis_vis_file,
                    &d.track_shoe_vis_file,
                    &d.left_sprocket_vis_file,
                    &d.right_sprocket_vis_file,
                    &d.left_idler_vis_file,
                    &d.right_idler_vis_file,
                    &d.left_road_wheel_vis_file,
                    &d.right_road_wheel_vis_file,
                ]
                .map(String::clone),
            );
            for n in [
                d.num_track_shoes,
                d.num_sprockets,
                d.num_idlers,
                d.num_road_wheels,
            ] {
                t.push(n.to_string());
            }
        }
        Payload::CopterDescription(d) => {
            t.extend([d.chassis_vis_file.clone(), d.propeller_vis_file.clone()]);
            t.push(d.num_props.to_string());
        }
        Payload::Scm(s) => {
            t.push(s.time.to_string());
            t.push(s.nodes.len().to_string());
            for n in &s.nodes {
                t.extend([n.x.to_string(), n.y.to_string(), n.level.to_string()]);
            }
        }
        Payload::Spat(s) => spat(&mut t, s),
        Payload::Map(m) => map(&mut t, m),
        // synchrono_approach.rs compares the top-level approach.
        Payload::Approach(_) => unreachable!("the factory refuses a top-level approach"),
        Payload::Environment(s) => {
            key(&mut t, s.map.source);
            key(&mut t, s.map.destination);
            map(&mut t, &s.map.state);
            key(&mut t, s.spat.source);
            key(&mut t, s.spat.destination);
            spat(&mut t, &s.spat.state);
        }
        Payload::Simulation { quit } => t.push(u8::from(*quit).to_string()),
        Payload::EnvironmentDescription => {}
    }
    t
}

fn same(a: &[String], b: &[&str]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| match (x.parse::<f64>(), y.parse::<f64>()) {
                (Ok(x), Ok(y)) => x == y,
                _ => x == y,
            })
}

#[test]
fn cpp_buffers_decode_to_the_cpp_values() {
    let csv = include_str!("synchrono-messages.csv");
    let cases = cases();
    assert_eq!(cases.len(), 25);
    let mut compared = 0;
    for (name, bytes) in &cases {
        let rows: Vec<Vec<&str>> = csv
            .lines()
            .map(|l| l.split(',').collect::<Vec<_>>())
            .filter(|r| r[0] == name)
            .collect();
        // The rows record SynMessageFactory, which throws for a top-level approach.
        let decoded = decode_buffer_with(bytes, true);
        match rows[0][2] {
            "error" => assert_eq!(decoded, Err(MessageError::Unsupported), "{name}"),
            "empty" => assert_eq!(decoded.unwrap().len(), 0, "{name}"),
            _ => {
                let decoded = decoded.unwrap();
                assert_eq!(decoded.len(), rows.len(), "{name}");
                for (index, (e, row)) in decoded.iter().zip(&rows).enumerate() {
                    assert_eq!(row[1], index.to_string());
                    assert!(
                        same(&tokens(e), &row[2..]),
                        "{name}: {:?} vs {:?}",
                        tokens(e),
                        &row[2..]
                    );
                    compared += 1;
                }
            }
        }
    }
    assert_eq!(compared, 26);
}

#[test]
fn rust_writes_the_bytes_of_the_cpp_builder() {
    let mut exact = 0;
    for (name, bytes) in cases() {
        let list = decode_buffer(&bytes).unwrap();
        let again = encode_buffer(&list).unwrap();
        if name.starts_with("deadbytes") {
            // The C++ buffer keeps the dead bytes of the constructor's empty buffer.
            assert!(again.len() < bytes.len());
            assert_eq!(decode_buffer(&again).unwrap(), list);
        } else {
            assert_eq!(again, bytes, "{name}");
            exact += 1;
        }
    }
    assert_eq!(exact, 24);
}

#[test]
fn json_form_round_trips_every_class() {
    for (name, bytes) in cases() {
        let Ok(list) = decode_buffer(&bytes) else {
            continue;
        };
        let text = envelopes_to_json(&list);
        assert_eq!(envelopes_from_json(&text).unwrap(), list, "{name}");
        assert!(Value::parse(&text).is_some());
    }
}

#[test]
fn truncated_and_damaged_buffers_are_rejected_without_a_panic() {
    for (name, bytes) in cases() {
        if name == "approach_toplevel" {
            continue;
        }
        for len in 0..bytes.len() {
            assert!(decode_buffer(&bytes[..len]).is_err(), "{name} cut at {len}");
        }
        // Every damaged byte must give a result, never a panic or a hang.
        for at in 0..bytes.len() {
            for mask in [0xffu8, 0x80, 0x01] {
                let mut damaged = bytes.clone();
                damaged[at] ^= mask;
                let _ = decode_buffer(&damaged);
            }
        }
    }
    let mut oversize = vec![0; 4];
    oversize.resize(2 * 1024 * 1024 + 8, 0);
    assert_eq!(decode_buffer(&oversize), Err(MessageError::Malformed));
    assert_eq!(decode_buffer(&[]), Err(MessageError::Malformed));
}

#[test]
fn simulation_message_without_quit_is_a_valid_continue() {
    // SynSimulationMessage(quit = false) omits the field. The old reader refused it.
    let (_, bytes) = cases()
        .into_iter()
        .find(|c| c.0 == "simulation_continue")
        .unwrap();
    assert!(decode_messages(&bytes).is_none(), "directed destination");
    let quit = encode_messages(&[Message::Quit, Message::Continue]).unwrap();
    assert_eq!(
        decode_messages(&quit).unwrap(),
        vec![Message::Quit, Message::Continue]
    );
}

#[test]
fn message_helpers_follow_the_cpp_classes() {
    // AgentKey::GetUniqueID, SynSPATMessage::SetColor and SynMAPMessage::AddLane.
    assert_eq!(AgentKey::new(3, 1).unique_id(), Some(13));
    assert_eq!(AgentKey::new(1, 3).unique_id(), Some(10));
    assert_eq!(AgentKey::new(46341, 0).unique_id(), None);
    assert_eq!(AgentKey::default().key_string(), "-1.-1");
    let mut spat = SpatState::default();
    spat.set_color(0, 1, 2, YELLOW);
    spat.set_color(0, 1, 2, RED);
    spat.set_color(1, 0, 0, GREEN);
    assert_eq!(spat.lanes.len(), 2);
    assert_eq!(spat.lanes[0].color, RED);
    let mut map = MapState::default();
    let lane = ApproachLane::default();
    assert_eq!(map.add_lane(2, 1, lane.clone()), Some(0));
    assert_eq!(map.add_lane(2, 1, lane), Some(1));
    assert_eq!(map.intersections.len(), 3);
    assert_eq!(map.intersections[2].len(), 2);
    assert!(map
        .add_lane(usize::MAX, 0, ApproachLane::default())
        .is_none());
}
