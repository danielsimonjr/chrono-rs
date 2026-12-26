use chrono_rs::chrono_archive::{archive_class, inspect_archive, SequenceArchive, ARCHIVE_CLASSES};

const JSON: &str = include_str!("core-factory.json");

#[test]
fn registered_classes_and_traits_match_cpp() {
    let rows = include_str!("core-factory.csv").lines();
    assert_eq!(rows.clone().count(), ARCHIVE_CLASSES.len());
    for (row, class) in rows.zip(ARCHIVE_CLASSES) {
        let mut fields = row.split(',');
        let tag = fields.next().unwrap();
        let version = fields.next().unwrap().parse().unwrap();
        assert_eq!(archive_class(tag, None), Some(class));
        assert_eq!(archive_class(tag, Some(version)), Some(class));
        assert_eq!(archive_class(tag, Some(version + 1)), None);
        let traits = [
            class.polymorphic,
            class.default_constructible,
            class.is_abstract,
            class.archive_in_constructor,
            class.archive_in,
            class.archive_out_constructor,
            class.archive_out,
            class.get_tag,
            class.set_tag,
            class.archive_container_name,
        ];
        assert!(fields.eq(traits.map(|flag| if flag { "1" } else { "0" })));
    }
    for tag in ["ChFunction", "chbody", "ChBody\0", "chrono::ChBody", ""] {
        assert!(archive_class(tag, None).is_none());
    }
}

#[test]
fn factory_created_command_preserves_shared_identity() {
    let mut sequence = SequenceArchive::from_json(JSON).unwrap();
    let ids = sequence.function_ids();
    assert_eq!(ids.len(), 2);
    let ramp = ids[0];
    assert_eq!(ramp, ids[1]);
    let snapshot = sequence.to_json().unwrap();
    if let Some(path) = std::env::var_os("CHRONO_FACTORY_EXPORT") {
        std::fs::write(path, &snapshot).unwrap();
    }
    let uses = inspect_archive(JSON).unwrap();
    assert_eq!(inspect_archive(&snapshot).unwrap(), uses);
    assert_eq!(
        uses.iter()
            .map(|u| (u.class.name, u.definitions, u.references))
            .collect::<Vec<_>>(),
        [("ChFunctionRamp", 1, 1), ("ChFunctionSequence", 0, 0)]
    );
    let mut rows = include_str!("core-factory-samples.csv").lines();
    for phase in 0..2 {
        if phase == 1 {
            assert!(sequence.set_ramp_slope(ramp, 3.));
            assert!(sequence.setup());
        }
        for _ in 0..5 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row[0], phase as f64);
            assert_eq!(sequence.sample(row[1]).unwrap()[..2], row[2..]);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn version_exceptions_and_bad_tags() {
    for (json, tag, defs, refs) in [
        (include_str!("core-archive-0.json"), "ChBody", 2, 2),
        (include_str!("core-archive-0.json"), "ChSolverPSOR", 1, 0),
        (
            include_str!("archive-profiles-3.json"),
            "ChFunctionCycloidal",
            1,
            2,
        ),
    ] {
        let uses = inspect_archive(json).unwrap();
        let entry = uses.iter().find(|u| u.class.name == tag).unwrap();
        assert_eq!((entry.definitions, entry.references), (defs, refs));
    }
    assert!(inspect_archive(include_str!("sequence-xyz.json"))
        .unwrap()
        .iter()
        .any(|u| u.class.name == "ChFunctionPositionXYZFunctions"));
    for text in [
        "{}".to_owned(),
        JSON.replace("ChFunctionRamp", "ChFunction"),
        JSON.replace("ChFunctionRamp", "ChLinkMate"),
        JSON.replace("_version_ChFunctionRamp", "_version_ChFunctionConst"),
        JSON.replace(
            "_version_ChFunctionSequence\"\t: 0",
            "_version_ChFunctionSequence\"\t: 1",
        ),
        JSON.replacen("1000000001", "1000000002", 1),
        JSON.replace("_reference_ID", "_object_ID"),
        JSON.replace(
            "\"ChFunctionRamp\",\n\t\t\t\t\t\"_reference_ID\"",
            "\"ChBody\",\"_reference_ID\"",
        ),
    ] {
        assert_ne!(text, JSON);
        assert!(inspect_archive(&text).is_none(), "{text}");
        assert!(SequenceArchive::from_json(&text).is_none());
    }
}

#[test]
fn every_supported_tag_appears_in_a_real_document() {
    let seen: std::collections::BTreeSet<_> = [
        include_str!("archive-profiles-0.json"),
        include_str!("archive-profiles-5.json"),
        include_str!("archive-loads-1.json"),
        include_str!("archive-spring-2.json"),
        include_str!("archive-tsda-1.json"),
        include_str!("archive-smc-1.json"),
        include_str!("archive-auxref-1.json"),
        include_str!("archive-marker-1.json"),
        include_str!("archive-revolute-2.json"),
        include_str!("archive-lock-2.json"),
        include_str!("archive-slider-2.json"),
        include_str!("archive-spherical-2.json"),
        include_str!("archive-torque-1.json"),
        include_str!("sequence-xyz.json"),
        include_str!("sequence-edit.json"),
        include_str!("sequence-fillet.json"),
        include_str!("solver-archive-1.json"),
        include_str!("body-easy-archive-0.json"),
        include_str!("body-easy-archive-1.json"),
        include_str!("archive-settings-1.json"),
        include_str!("archive-settings-2.json"),
        include_str!("archive-settings-3.json"),
    ]
    .into_iter()
    .flat_map(|json| inspect_archive(json).unwrap())
    .map(|entry| entry.class.name)
    .collect();
    assert!(seen
        .into_iter()
        .eq(ARCHIVE_CLASSES.iter().map(|class| class.name)));
}
