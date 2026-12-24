//! Reference values for the wheeled and tracked brake files shipped with Chrono.
use chrono_rs::brake::{BrakeSpec, SimpleBrakeSpec};

// Keep the case-sensitive paths and expected model independent of JSON fields.
// A missing or renamed fixture is a compile-time error.
macro_rules! fixtures {
    ($(($path:literal, $torque:literal, $tracked:literal)),+ $(,)?) => {
        [$(($path, include_str!(concat!("../../data/vehicle/", $path)), $torque, $tracked)),+]
    };
}

type Fixture = (&'static str, &'static str, f64, bool);

const SIMPLE: [Fixture; 25] = fixtures![
    ("M113/brake/M113_TrackBrakeSimple.json", 10000., true),
    ("M113_RS/brake/M113_TrackBrakeSimple.json", 10000., true),
    ("MAN/brake/MAN_5t_BrakeSimple.json", 10000., false),
    ("Marder/brake/brake_simple.json", 30000., true),
    (
        "Nissan_Patrol/json/suv_BrakeSimple_Front.json",
        4000.,
        false
    ),
    ("Nissan_Patrol/json/suv_BrakeSimple_Rear.json", 4000., false),
    ("Polaris/Polaris_BrakeSimple.json", 820., false),
    ("VW_microbus/json/van_BrakeSimple_Front.json", 3000., false),
    ("VW_microbus/json/van_BrakeSimple_Rear.json", 3000., false),
    ("articulated_chassis/ACV_BrakeSimple.json", 4000., false),
    ("audi/json/audi_BrakeSimple.json", 900., false),
    ("citybus/brake/CityBus_BrakeSimple.json", 10000., false),
    ("fmi/wheeled_vehicle/BrakeSimple_Front.json", 4000., false),
    ("fmi/wheeled_vehicle/BrakeSimple_Rear.json", 4000., false),
    (
        "fmi/wheeled_vehicle_ptrain/BrakeSimple_Front.json",
        4000.,
        false
    ),
    (
        "fmi/wheeled_vehicle_ptrain/BrakeSimple_Rear.json",
        4000.,
        false
    ),
    ("gclass/brake/G500_BrakeSimple_Front.json", 1600., false),
    ("gclass/brake/G500_BrakeSimple_Rear.json", 1500., false),
    ("generic/brake/BrakeSimple.json", 4000., false),
    ("hmmwv/brake/HMMWV_BrakeSimple_Front.json", 4000., false),
    ("hmmwv/brake/HMMWV_BrakeSimple_Rear.json", 4000., false),
    ("sedan/brake/Sedan_BrakeSimple.json", 2000., false),
    ("truck/json/truck_BrakeSimple.json", 10000., false),
    ("uaz/brake/UAZBUS_BrakeSimple_Front.json", 3000., false),
    ("uaz/brake/UAZBUS_BrakeSimple_Rear.json", 3000., false),
];

const SHAFT: [Fixture; 20] = fixtures![
    ("M113/brake/M113_TrackBrakeShafts.json", 10000., true),
    ("M113_RS/brake/M113_TrackBrakeShafts.json", 10000., true),
    ("MAN/brake/MAN_5t_BrakeShafts.json", 10000., false),
    ("Marder/brake/brake_shafts.json", 30000., true),
    ("Polaris/Polaris_BrakeShafts.json", 2000., false),
    ("VW_microbus/json/van_BrakeShafts_Front.json", 3000., false),
    ("VW_microbus/json/van_BrakeShafts_Rear.json", 3000., false),
    ("audi/json/audi_BrakeShafts.json", 800., false),
    ("citybus/brake/CityBus_BrakeShafts.json", 10000., false),
    ("duro/brakes/duro_brake_shafts.json", 4000., false),
    ("gator/json/Gator_BrakeShafts.json", 800., false),
    ("gclass/brake/G500_BrakeShafts_Front.json", 1600., false),
    ("gclass/brake/G500_BrakeShafts_Rear.json", 1500., false),
    ("generic/brake/BrakeShafts.json", 4000., false),
    ("hmmwv/brake/HMMWV_BrakeShafts_Front.json", 4000., false),
    ("hmmwv/brake/HMMWV_BrakeShafts_Rear.json", 4000., false),
    ("mtv/brake/FMTV_BrakeShafts.json", 7500., false),
    ("sedan/brake/Sedan_BrakeShafts.json", 2000., false),
    ("uaz/brake/UAZBUS_BrakeShafts_Front.json", 3000., false),
    ("uaz/brake/UAZBUS_BrakeShafts_Rear.json", 3000., false),
];

#[test]
fn simple_files_preserve_vehicle_specific_torque_and_mount_type() {
    for (path, text, torque, tracked) in SIMPLE {
        let spec =
            SimpleBrakeSpec::from_json(text).unwrap_or_else(|| panic!("cannot parse {path}"));
        assert_eq!((spec.max_torque, spec.tracked), (torque, tracked), "{path}");
        assert!(BrakeSpec::from_json(text).is_none(), "{path}");
    }
}

#[test]
fn shaft_files_preserve_torque_inertia_and_mount_type() {
    for (path, text, torque, tracked) in SHAFT {
        let spec = BrakeSpec::from_json(text).unwrap_or_else(|| panic!("cannot parse {path}"));
        assert_eq!(
            (spec.max_torque, spec.inertia, spec.tracked),
            (torque, 0.4, tracked),
            "{path}"
        );
        assert!(SimpleBrakeSpec::from_json(text).is_none(), "{path}");
    }
}

#[test]
fn wheel_and_track_templates_must_match_the_part_type() {
    for (path, text, _, tracked) in SIMPLE.into_iter().chain(SHAFT) {
        let mismatched = if tracked {
            text.replace(r#""TrackBrake""#, r#""Brake""#)
        } else {
            text.replace(r#""Brake""#, r#""TrackBrake""#)
        };
        assert_ne!(text, mismatched, "{path}");
        assert!(SimpleBrakeSpec::from_json(&mismatched).is_none(), "{path}");
        assert!(BrakeSpec::from_json(&mismatched).is_none(), "{path}");
    }
}
