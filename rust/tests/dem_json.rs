//! ParseJSON of ChDemJsonParser.h on the settings files of data/dem and four
//! more files, against dem-json.csv. Values are copied or rounded once to
//! single precision, so they must agree exactly.
use chrono_rs::dem::json::{
    parse_json, parse_json_with, OutputMode, ParseError, SimulationParameters, MAX_TEXT,
};

const TABLE: &str = include_str!("dem-json.csv");
const EDGE: &str = r#"{
  // A comment, then members of the wrong type that ParseJSON skips.
  "sphere_radius": "1", "box_X": [1], "psi_T": 2.5, "psi_L": 3000000000, "cohesion_ratio": null,
  /* block */ "sphere_density": 0.1, "grav_Z": -9.81, "psi_R": 0.3333333333333333,
  "time_integrator": "chung", "friction_mode": "single_step", "rolling_mode": "schwartz",
  "run_mode": "one_step", "write_mode": "hdf5", "output_dir": "out", "checkpoint_file": "c.dat",
  "normalStiffS2M": 1.2345678901234567e9, "tangentDampS2W": 0.1, "verbose": 7
}"#;
const MODES: &str = r#"{"time_integrator": "centered_difference", "friction_mode": "frictionless", "rolling_mode": "no_resistance",
 "run_mode": "frictionless", "write_mode": "none", "psi_T": 16, "psi_L": 0, "verbose": -1, "step_size": 2e-6}"#;
const UNKNOWN: &str = r#"{"sphere_radius": 2, "time_integrator": "extended_taylor", "friction_mode": "two_step", "step_size": 1}"#;
const NEGATIVE: &str = r#"{"sphere_radius": 3, "psi_T": -1, "write_mode": "binary", "time_integrator": "forward_euler"}"#;

/// The files of the generator in its order.
fn files() -> [&'static str; 9] {
    [
        include_str!("../../data/dem/ballCosim.json"),
        include_str!("../../data/dem/fixedTerrain.json"),
        include_str!("../../data/dem/mixer.json"),
        include_str!("../../data/dem/movingBoundary.json"),
        include_str!("../../data/dem/repose.json"),
        EDGE,
        MODES,
        UNKNOWN,
        NEGATIVE,
    ]
}

#[test]
fn parse_json_matches_cpp() {
    let rows: Vec<Vec<f64>> = TABLE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 9);
    for (i, (text, row)) in files().iter().zip(&rows).enumerate() {
        assert_eq!(row[0], i as f64);
        let mut p = SimulationParameters::default();
        let result = parse_json(text, &mut p);
        match i {
            // C++ returns false after it wrote sphere_radius and the
            // integrator; the port leaves the parameters as they were.
            7 => {
                assert_eq!(row[1], 0.);
                assert_eq!(result, Err(ParseError::Invalid("friction_mode")));
                assert_eq!(p, SimulationParameters::default());
                assert_eq!(row[2], 2.);
            }
            // C++ wraps psi_T -1 into 4294967295 and returns true; the port
            // rejects it, and gives the C++ result with compiled_quirks.
            8 => {
                assert_eq!((row[1], row[38]), (1., 4294967295.));
                assert_eq!(result, Err(ParseError::Invalid("psi_T")));
                assert_eq!(p, SimulationParameters::default());
                assert_eq!(parse_json_with(text, &mut p, true), Ok(()));
                assert_eq!(p.values()[..], row[2..], "file {i}");
            }
            _ => {
                assert_eq!(row[1], 1.);
                assert_eq!(result, Ok(()));
                assert_eq!(p.values()[..], row[2..], "file {i}");
            }
        }
    }
}

#[test]
fn parse_json_keeps_strings_and_rejects_bad_text() {
    let mut p = SimulationParameters::default();
    parse_json(EDGE, &mut p).unwrap();
    assert_eq!(
        (p.output_dir.as_str(), p.checkpoint_file.as_str()),
        ("out", "c.dat")
    );
    assert_eq!(p.write_mode, OutputMode::Hdf5);
    // A second file changes only its own members.
    parse_json(r#"{"box_Y": 7}"#, &mut p).unwrap();
    assert_eq!((p.box_y, p.output_dir.as_str()), (7., "out"));
    let before = p.clone();
    for text in [
        "[1]",
        "{",
        "{\"a\": 1} x",
        "/* open",
        r#"{"verbose": true, "verbose": 7}"#,
    ] {
        assert_eq!(parse_json(text, &mut p), Err(ParseError::Syntax), "{text}");
        assert_eq!(p, before);
    }
    let long = format!("{{\"box_X\": 1{}}}", " ".repeat(MAX_TEXT));
    assert_eq!(parse_json(&long, &mut p), Err(ParseError::Syntax));
    let largest = format!("{{\"box_X\": 1{}}}", " ".repeat(MAX_TEXT - 12));
    assert_eq!(largest.len(), MAX_TEXT);
    assert_eq!(parse_json(&largest, &mut p), Ok(()));
    assert_eq!(p.box_x, 1.);
    for (text, key) in [
        (r#"{"box_Z": 4, "psi_L": -2}"#, "psi_L"),
        (r#"{"box_Z": 4, "write_mode": "HDF5"}"#, "write_mode"),
        (
            r#"{"box_Z": 4, "rolling_mode": "elastic_plastic"}"#,
            "rolling_mode",
        ),
        (r#"{"box_Z": 4, "run_mode": "multi"}"#, "run_mode"),
        (
            r#"{"box_Z": 4, "time_integrator": "rk4"}"#,
            "time_integrator",
        ),
    ] {
        let before = p.clone();
        assert_eq!(parse_json(text, &mut p), Err(ParseError::Invalid(key)));
        assert_eq!(p, before);
    }
}
