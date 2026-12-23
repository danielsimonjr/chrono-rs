//! ChVehicleCosimTerrainNodeChrono's static readers against
//! src/tests/rust/vehicle-cosim-terrain-types.sh: type names both ways, and the
//! type and patch size of every terrain specification of
//! data/vehicle/cosim/terrain plus inline texts (empty, not JSON, null, without
//! size or type, comments, a negative width, lower case). Names and codes are
//! compared exactly; sizes are decimal numbers of the file read by both
//! parsers, so they must agree to the last bit.
use chrono_rs::vehicle_cosim::{spec_size, spec_type, ChronoTerrainType, MAX_SPEC_BYTES};

const CSV: &str = include_str!("vehicle-cosim-terrain-types.csv");

fn unhex(h: &str) -> String {
    let bytes: Vec<u8> = (0..h.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap())
        .collect();
    String::from_utf8(bytes).unwrap()
}

fn text(source: &str) -> String {
    match source.strip_prefix("hex:") {
        Some(h) => unhex(h),
        None => {
            std::fs::read_to_string(format!("{}/../{source}", env!("CARGO_MANIFEST_DIR"))).unwrap()
        }
    }
}

fn by_code(code: i32) -> ChronoTerrainType {
    ChronoTerrainType::ALL
        .into_iter()
        .find(|t| t.code() == code)
        .unwrap()
}

#[test]
fn readers_match_the_compiled_class() {
    let (mut names, mut strings, mut files) = (0, 0, 0);
    for line in CSV.lines() {
        let f: Vec<&str> = line.split(',').collect();
        match f[0] {
            "N" => {
                assert_eq!(by_code(f[1].parse().unwrap()).as_str(), f[2], "{line}");
                names += 1;
            }
            "S" => {
                let want = by_code(f[2].parse().unwrap());
                assert_eq!(ChronoTerrainType::from_name(f[1]), want, "{line}");
                strings += 1;
            }
            "F" => {
                let t = text(f[1]);
                let want = by_code(f[2].parse().unwrap());
                assert_eq!(spec_type(&t), Ok(want), "{line}");
                let size: [f64; 2] = [f[3].parse().unwrap(), f[4].parse().unwrap()];
                assert_eq!(spec_size(&t).unwrap(), size, "{line}");
                files += 1;
            }
            _ => panic!("unknown row {line}"),
        }
    }
    assert_eq!((names, strings, files), (6, 11, 17));
}

#[test]
fn undefined_inputs_are_rejected() {
    // rapidjson's GetString and GetDouble have no defined result for these.
    assert!(spec_type(r#"{"Type": 3}"#).is_err());
    assert!(spec_size(r#"{"Patch dimensions": {"Length": 2}}"#).is_err());
    assert!(spec_size(r#"{"Patch dimensions": {"Length": "2", "Width": 1}}"#).is_err());
    // Largest accepted text and one byte more.
    let pad = |n: usize| format!("{{\"Type\": \"SCM\"}}{}", " ".repeat(n - 15));
    assert_eq!(spec_type(&pad(MAX_SPEC_BYTES)), Ok(ChronoTerrainType::Scm));
    assert!(spec_type(&pad(MAX_SPEC_BYTES + 1)).is_err());
    assert!(spec_size(&pad(MAX_SPEC_BYTES + 1)).is_err());
}
