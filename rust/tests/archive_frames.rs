use chrono_rs::{
    chrono_archive::{FrameArchive, MathValue},
    math::Vec3,
};

const NAMES: &[&str] = &["links", "anchors"];
const JSON: &str = include_str!("archive-frames.json");

#[test]
fn pointers_survive_rewrite_and_edits() {
    let mut data = FrameArchive::parse(JSON, NAMES).unwrap();
    let written = data.to_json().unwrap();
    assert_eq!(FrameArchive::parse(&written, NAMES).unwrap(), data);
    if let Some(path) = std::env::var_os("CHRONO_FRAMES_OUT") {
        std::fs::write(path, written).unwrap();
    }
    assert_eq!(data.frames.len(), 3);
    assert_eq!(data.frames[0], data.frames[2]);
    let mut rows = include_str!("archive-frames.csv").lines();
    for i in 0..2 {
        if i == 1 {
            let index = data.groups[1].slots[4].unwrap();
            let MathValue::MovingFrame { position, .. } = &mut data.frames[index] else {
                panic!()
            };
            *position = Vec3::new(8., 9., 10.);
            let index = data.groups[0].slots[2].unwrap();
            let MathValue::MovingFrame { velocity, .. } = &mut data.frames[index] else {
                panic!()
            };
            *velocity = Vec3::new(0.25, -0.25, 0.75);
            assert_eq!(
                FrameArchive::parse(&data.to_json().unwrap(), NAMES).unwrap(),
                data
            );
        }
        for (g, group) in data.groups.iter().enumerate() {
            for (j, slot) in group.slots.iter().enumerate() {
                let expected: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                let mut actual = vec![
                    i as f64,
                    g as f64,
                    j as f64,
                    slot.map_or(0., |x| (x + 1) as f64),
                ];
                if let Some(id) = *slot {
                    let MathValue::MovingFrame {
                        position,
                        velocity,
                        acceleration,
                        rotation,
                    } = data.frames[id]
                    else {
                        panic!()
                    };
                    for (v, q) in [
                        (position, rotation.rotation()),
                        (velocity, rotation.dt()),
                        (acceleration, rotation.dt2()),
                    ] {
                        actual.extend([v.x, v.y, v.z, q.w, q.x, q.y, q.z]);
                    }
                } else {
                    actual.extend([0.; 21]);
                }
                assert_eq!(actual, expected);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn reject_lost_references_versions_and_invalid_values() {
    for names in [
        &["anchors", "links"][..],
        &["links", "links"],
        &["links"],
        &[],
    ] {
        assert!(FrameArchive::parse(JSON, names).is_none());
    }
    for invalid in [
        JSON.replacen("1000000001", "0", 1),
        JSON.replacen("1000000002", "1000000001", 1),
        JSON.replacen("1000000001", "1000000001.0", 1),
        JSON.replacen("ChFrameMoving", "ChFrame", 1),
        JSON.replacen("_reference_ID", "_external_ID", 1),
    ] {
        assert!(FrameArchive::parse(&invalid, NAMES).is_none());
    }
    let mut data = FrameArchive::parse(JSON, NAMES).unwrap();
    data.groups[0].slots[0] = Some(99);
    assert!(data.to_json().is_none());
    data.groups[0].slots[0] = None;
    data.frames.push(data.frames[2]);
    assert!(data.to_json().is_none());
}
