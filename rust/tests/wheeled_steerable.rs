//! `SuspensionSpec::steerable` against `ChSuspension::IsSteerable` of each
//! template (the `final override` of every suspension header under
//! src/chrono_vehicle/wheeled_vehicle/suspension) for every suspension file
//! under data/vehicle that the port reads. `ApplyParkingBrake` locks the
//! spindles of the axles whose suspension is not steerable.
use chrono_rs::wheeled::SuspensionSpec;
use std::path::Path;

/// IsSteerable of each template, from the C++ headers.
const STEERABLE: &[(&str, bool)] = &[
    ("DeDionAxle", false),
    ("DoubleWishbone", true),
    ("DoubleWishboneReduced", true),
    ("HendricksonPRIMAXX", true),
    ("LeafspringAxle", false),
    ("MacPhersonStrut", true),
    ("MultiLink", true),
    ("PushPipeAxle", false),
    ("RigidPanhardAxle", false),
    ("RigidPinnedAxle", false),
    ("RigidSuspension", false),
    ("SAELeafspringAxle", false),
    ("SAEToeBarLeafspringAxle", true),
    ("SemiTrailingArm", false),
    ("SingleWishbone", true),
    ("SolidAxle", true),
    ("SolidBellcrankThreeLinkAxle", true),
    ("SolidThreeLinkAxle", false),
    ("ThreeLinkIRS", false),
    ("ToeBarDeDionAxle", true),
    ("ToeBarLeafspringAxle", true),
    ("ToeBarPushPipeAxle", true),
    ("ToeBarRigidPanhardAxle", true),
];

fn files(dir: &Path, out: &mut Vec<std::path::PathBuf>) {
    for entry in std::fs::read_dir(dir).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            files(&path, out);
        } else if path.extension().is_some_and(|e| e == "json") {
            out.push(path);
        }
    }
}

fn template(text: &str) -> Option<String> {
    let start = text.find("\"Template\"")?;
    let rest = &text[start + 10..];
    let open = rest.find('"')? + 1;
    let close = rest[open..].find('"')?;
    Some(rest[open..open + close].to_string())
}

#[test]
fn steerable_matches_is_steerable_of_each_template() {
    let mut all = Vec::new();
    files(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../data/vehicle"),
        &mut all,
    );
    let mut seen = std::collections::BTreeSet::new();
    for path in all {
        let text = std::fs::read_to_string(&path).unwrap();
        if !text.contains("\"Suspension\"") {
            continue;
        }
        let Some(name) = template(&text) else {
            continue;
        };
        let Some(spec) = SuspensionSpec::from_json(&text) else {
            continue;
        };
        let expected = match STEERABLE.iter().find(|(t, _)| *t == name) {
            Some(&(_, s)) => s,
            None if name == "GenericWheeledSuspension" => text
                .split_whitespace()
                .collect::<String>()
                .contains("\"Steerable\":true"),
            None => panic!(
                "{}: template {name} has no IsSteerable entry",
                path.display()
            ),
        };
        assert_eq!(spec.steerable(), expected, "{}", path.display());
        seen.insert(name);
    }
    // The shipped files cover both values of the families that decide by
    // their steering link.
    for name in [
        "LeafspringAxle",
        "ToeBarLeafspringAxle",
        "SolidThreeLinkAxle",
        "SolidBellcrankThreeLinkAxle",
        "ThreeLinkIRS",
        "DoubleWishbone",
    ] {
        assert!(seen.contains(name), "no file of {name} was read: {seen:?}");
    }
    eprintln!("templates read: {seen:?}");
}
