//! The classes Generic_RigidSuspension, Generic_RigidPinnedAxle, Generic_MacPhersonStrut, Generic_SolidAxle and
//! Generic_HendricksonPRIMAXX that `generic-suspension.tsv` of [chrono_rs::vehicle_models] describes, against the
//! compiled classes: each description is read, installed on a tilted chassis and compared with the class mounted in the
//! same way (bodies, cylinders, spring-dampers, rods, axle shafts), and each getter of the class headers is answered by
//! its C++ name. Generator: src/tests/rust/models-generic-suspension.sh.
#[path = "common/installed.rs"]
mod installed;
use chrono_rs::vehicle_models::{compiled_json, json};
use installed::{compare, dump, getters, stand, table};

/// The variants of the generator, with their numbers of getters.
const CLASSES: [(&str, usize); 5] = [
    ("Generic_RigidSuspension", 5),
    ("Generic_RigidPinnedAxle", 10),
    ("Generic_MacPhersonStrut", 19),
    ("Generic_SolidAxle", 35),
    ("Generic_HendricksonPRIMAXX", 26),
];
/// Relative to max(1, |value|), declared before the comparison: closed forms of the same numbers.
const TOLERANCE: f64 = 1e-13;

fn rows(variant: usize) -> Vec<(String, Vec<f64>)> {
    table(include_str!("models-generic-suspension.csv"), variant)
}

#[test]
fn installed_classes_match_cpp() {
    let mut count = 0;
    for (variant, (class, answers)) in CLASSES.into_iter().enumerate() {
        let expected = rows(variant);
        let names = getters(&expected);
        assert_eq!(names.len(), answers, "{class}");
        let text = json(class).unwrap();
        assert_eq!(compiled_json(class, true).unwrap(), text);
        let ours = dump(&stand(&text).unwrap(), &names);
        let error = compare(&ours, &expected, TOLERANCE).unwrap_or_else(|e| panic!("{class}: {e}"));
        eprintln!("{class}: {} rows, largest error {error:.1e}", ours.len());
        count += expected.len();
    }
    let lines = include_str!("models-generic-suspension.csv")
        .lines()
        .count();
    assert_eq!(count, lines);
}

/// Every number of a description reaches the comparison: with any one of them changed the replay fails, or the
/// description is refused.
#[test]
fn every_number_counts() {
    for (variant, (class, _)) in CLASSES.into_iter().enumerate() {
        let expected = rows(variant);
        let names = getters(&expected);
        let text = json(class).unwrap();
        let mut unused = Vec::new();
        for changed in installed::one_number_changed(&text) {
            let Some(stand) = stand(&changed.1) else {
                continue;
            };
            if compare(&dump(&stand, &names), &expected, TOLERANCE).is_ok() {
                unused.push(changed.0);
            }
        }
        assert_eq!(unused, Vec::<String>::new(), "{class}");
    }
}

#[test]
fn damaged_descriptions_are_refused() {
    for (class, _) in CLASSES {
        let text = json(class).unwrap();
        for (old, new) in [
            ("\"Mass\":", "\"Mass\":-"),
            ("\"Mass\":", "\"Weight\":"),
            ("\"Mass\":", "\"Mass\":1e400,\"Old\":"),
            ("\"Inertia\":[", "\"Inertia\":[-"),
            ("\"Template\":\"", "\"Template\":\"No"),
        ] {
            assert!(text.contains(old), "{class} {old}");
            assert!(
                stand(&text.replacen(old, new, 1)).is_none(),
                "{class} {new}"
            );
        }
    }
}
