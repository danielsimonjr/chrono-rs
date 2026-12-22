//! Generate with distance-archive.sh and set CHRONO_DISTANCE_REWRITE_DIR
//! to write six documents for the original C++ reader.
use chrono_rs::{
    chrono_archive::DistanceArchive,
    joints::Mode,
    math::Vec3,
    physics::{Body, System},
};

const RECORDS: [&str; 6] = [
    include_str!("distance-archive-0.json"),
    include_str!("distance-archive-1.json"),
    include_str!("distance-archive-2.json"),
    include_str!("distance-archive-3.json"),
    include_str!("distance-archive-4.json"),
    include_str!("distance-archive-5.json"),
];

fn bodies() -> System {
    let mut sys = System::default();
    sys.add_body(Body::new(1., Vec3::new(-0.25, 0.5, 0.75)).unwrap());
    sys.add_body(Body::new(1., Vec3::new(1., 0.25, -0.125)).unwrap());
    sys
}

#[test]
fn rebind_external_distance_endpoints() {
    for (i, original) in RECORDS.into_iter().enumerate() {
        let link = DistanceArchive::from_json(original).unwrap();
        assert_eq!(link.object_id, (i % 2 == 1).then_some(1_000_000_001));
        assert_eq!(link.body_ids, [17, 42]);
        assert_eq!(link.name, format!("distance {i}"));
        assert_eq!(link.tag, i as i32 - 2);
        assert_eq!(link.time, i as f64 * 0.125);
        assert_eq!(
            (link.disabled, link.valid, link.broken),
            (i == 3, i != 5, i == 4)
        );
        assert_eq!(link.length, 1.75 + i as f64 * 0.125);
        assert_eq!(
            link.mode,
            [Mode::Rod, Mode::MaxDistance, Mode::MinDistance][i % 3]
        );
        assert_eq!(
            link.local,
            [Vec3::new(0.125, -0.25, 0.375), Vec3::new(-0.5, 0.625, 1.25)]
        );
        let output = link.to_json().unwrap();
        assert_eq!(DistanceArchive::from_json(&output).unwrap(), link);
        if let Some(dir) = std::env::var_os("CHRONO_DISTANCE_REWRITE_DIR") {
            std::fs::write(
                std::path::Path::new(&dir).join(format!("distance-archive-{i}.json")),
                output,
            )
            .unwrap();
        }
        let mut sys = bodies();
        let before = sys.state_gather().unwrap();
        let id = link.bind(&mut sys, [(42, 1), (17, 0)]);
        assert_eq!(before, sys.state_gather().unwrap());
        if i < 3 {
            assert_eq!(id, Some(0));
            let active = sys.distance_link(0).unwrap();
            assert_eq!(active.bodies, [0, 1]);
            assert_eq!(active.local(), link.local);
            assert_eq!(active.mode, link.mode);
            assert_eq!(
                active.absolute,
                [Vec3::new(-0.125, 0.25, 1.125), Vec3::new(0.5, 0.875, 1.125)]
            );
            let snapshot = DistanceArchive::capture(&sys, 0, [17, 42]).unwrap();
            assert_eq!(snapshot.length, link.length);
            assert_eq!(snapshot.local, link.local);
            assert_eq!(snapshot.time, 0.);
            assert_eq!(snapshot.tag, -1);
        } else {
            assert_eq!(id, None);
            assert!(sys.joints.is_empty());
        }
    }
}

#[test]
fn malformed_records_and_unresolved_bodies_fail_before_insertion() {
    let mut sys = bodies();
    let mut link = DistanceArchive::from_json(RECORDS[1]).unwrap();
    let original = link.to_json().unwrap();
    for (from, to) in [
        ("UNILATERAL_MAXDISTANCE", "UNKNOWN"),
        ("ChBody", "ChBodyAuxRef"),
        ("_external_ID", "_reference_ID"),
        ("\"_external_ID\":17", "\"_external_ID\":42"),
        ("\"_object_ID\":1000000001", "\"_object_ID\":0"),
        (
            "\"_version_ChLinkDistance\":0",
            "\"_version_ChLinkDistance\":1",
        ),
        ("\"m_tag\":-1", "\"m_tag\":-1.0"),
        ("\"cameras\":[]", "\"cameras\":[1]"),
        ("\"valid\":true", "\"valid\":true,\"other\":true"),
    ] {
        let invalid = original.replace(from, to);
        assert_ne!(invalid, original);
        assert!(DistanceArchive::from_json(&invalid).is_none(), "{invalid}");
    }
    for bindings in [[(17, 0), (42, 0)], [(17, 0), (17, 1)], [(42, 5), (17, 0)]] {
        assert!(link.bind(&mut sys, bindings).is_none());
        assert!(sys.joints.is_empty());
    }
    link.name = "joint \"π\"".into();
    assert_eq!(
        DistanceArchive::from_json(&link.to_json().unwrap()).unwrap(),
        link
    );
    link.length = f64::NAN;
    assert!(link.to_json().is_none());
}
