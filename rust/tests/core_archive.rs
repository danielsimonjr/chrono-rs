//! Replay the JSON archives saved and loaded by the C++ archive demo.
use chrono_rs::chrono_archive::SystemArchive;
const ARCHIVES: [&str; 3] = [
    include_str!("core-archive-0.json"),
    include_str!("core-archive-1.json"),
    include_str!("core-archive-2.json"),
];

#[test]
fn cpp_system_after_json_roundtrip() {
    let mut rows = include_str!("core-archive.csv").lines();
    for (case, src) in ARCHIVES.into_iter().enumerate() {
        let model = SystemArchive::parse(src).unwrap_or_else(|| panic!("read {case}"));
        let json = model.to_json().unwrap();
        let restored = SystemArchive::parse(&json).unwrap();
        assert_eq!(restored.to_json().unwrap(), json);
        assert_eq!(restored.body_ids(), model.body_ids());
        assert_eq!(model.motor_count(), if case == 2 { 2 } else { 1 });
        for i in 0..model.motor_count() {
            let ids = restored.motor_ids(i).unwrap();
            assert_eq!(model.motor_ids(i), Some(ids));
            assert_eq!(ids[1], model.body_ids()[0]);
            assert_eq!(ids[2], model.body_ids()[i + 1]);
            let speed = [std::f64::consts::PI, -1.75, 2.25][case];
            assert_eq!(restored.sample(ids[3], 0.5), Some([speed, 0., 0., 0.]));
        }
        let mut system = restored.simulation().unwrap();
        for step in 1..=8 {
            system.step(1. / 128.).unwrap();
            for (j, body) in system.bodies().iter().enumerate() {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 19);
                assert_eq!(
                    row[..4],
                    [case as f64, f64::from(step), j as f64, system.time()]
                );
                let p = body.position;
                let q = body.orientation;
                let v = body.velocity;
                let w = body.angular_velocity;
                let data = [
                    p.x,
                    p.y,
                    p.z,
                    q.w,
                    q.x,
                    q.y,
                    q.z,
                    v.x,
                    v.y,
                    v.z,
                    w.x,
                    w.y,
                    w.z,
                    system.torque(0).unwrap(),
                    system.torque(1).unwrap_or(0.),
                ];
                for (k, (a, b)) in data.iter().zip(&row[4..]).enumerate() {
                    assert!(
                        (a - b).abs() < 1e-10,
                        "case {case} step {step} body {j} field {k}: {a} vs {b}"
                    );
                }
            }
        }
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn edits_are_shared_and_independent_of_live_simulation() {
    let mut model = SystemArchive::parse(ARCHIVES[2]).unwrap();
    let [motor, base, first, id] = model.motor_ids(0).unwrap();
    assert_eq!(model.motor_ids(1).unwrap()[3], id);
    let before = model.to_json().unwrap();
    let mut original = model.simulation().unwrap();
    for bad in [motor, base, first, 0, u32::MAX] {
        assert!(!model.set_constant(bad, 1.));
    }
    assert!(!model.set_constant(id, f64::NAN));
    assert_eq!(before, model.to_json().unwrap());
    assert!(model.set_constant(id, -3.));
    let edited = SystemArchive::parse(&model.to_json().unwrap()).unwrap();
    let mut updated = edited.simulation().unwrap();
    original.step(1. / 128.).unwrap();
    updated.step(1. / 128.).unwrap();
    for i in 1..=2 {
        assert!((original.bodies()[i].angular_velocity.z + 2.25).abs() < 1e-12);
        assert!((updated.bodies()[i].angular_velocity.z - 3.).abs() < 1e-12);
    }
}

#[test]
fn reject_unsupported_versions_records_and_references() {
    let s = ARCHIVES[0].split_whitespace().collect::<String>();
    for (pattern, invalid) in [
        (r#""_version_ChSystemNSC":0"#, r#""_version_ChSystemNSC":1"#),
        (r#""_version_ChBody":0,"#, ""),
        ("_version_ChFunctionConst", "_version_UnknownLaw"),
        (r#""_object_ID":1000000002"#, r#""_object_ID":1000000001"#),
        (r#""_reference_ID":1000000001"#, r#""_reference_ID":123"#),
        (
            r#""_reference_ID":1000000001"#,
            r#""_reference_ID":1000000004"#,
        ),
        (
            r#""_reference_ID":1000000002"#,
            r#""_reference_ID":1000000001"#,
        ),
        (r#""collide":false"#, r#""collide":true"#),
        ("ChSolverPSOR", "ChSolverAPGD"),
        (r#""mass":1"#, r#""mass":-1"#),
        (r#""c_z":true"#, r#""c_z":false"#),
        (r#""m_constant":"#, r#""m_constant":1,"m_constant":"#),
        (r#""stepcount":0"#, r#""stepcount":1"#),
    ] {
        let broken = s.replacen(pattern, invalid, 1);
        assert_ne!(broken, s, "invalid test setup {pattern}");
        assert!(
            SystemArchive::parse(&broken).is_none(),
            "accepted {invalid}"
        );
    }
}

#[test]
fn require_versions_on_first_class_occurrence_and_bound_rewrites() {
    let src = ARCHIVES[0].split_whitespace().collect::<String>();
    let moved = src.replacen(r#""_version_ChBody":0,"#, "", 1).replacen(
        r#""sys":{"#,
        r#""sys":{"_version_ChBody":0,"#,
        1,
    );
    assert_ne!(moved, src);
    assert!(SystemArchive::parse(&moved).is_none());
    let oversized = src.replacen("_obj_1", &r"\n".repeat(800_000), 1);
    assert!(oversized.len() < 4 * 1024 * 1024);
    assert!(SystemArchive::parse(&oversized).is_none());
}
