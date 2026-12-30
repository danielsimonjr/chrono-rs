//! The CRM terrain of a WHEEL_RIG file (`LoadTerrainSPH`) against the compiled ChParserWheelRigYAML. Its sources are
//! compiled with CHRONO_CRM against stand-in headers of Chrono::FSI: they check the reader, and no fluid is computed.
//! The JavaScript twin is rig_crm_yaml.mjs.
use chrono_rs::mbs_yaml::rig::WheelRigParser;
use chrono_rs::mbs_yaml::vehicle::{RigOptions, TerrainType, WheelRigDescription};
use std::collections::BTreeMap;

const CSV: &str = include_str!("rig-crm-yaml.csv");
const SCENES: &str = include_str!("rig-crm-scenes.txt");
/// Relative tolerance of a number; the largest error is 0.
const TOLERANCE: f64 = 1e-15;
const COMPILED: RigOptions = RigOptions {
    crm: true,
    compiled_quirks: true,
};

fn text(name: &str) -> Option<String> {
    if let Some(name) = name.strip_prefix("scenes/") {
        let start = format!("=== {name}\n");
        let at = SCENES.find(&start)? + start.len();
        let end = SCENES[at..].find("=== ").map_or(SCENES.len(), |n| at + n);
        return Some(SCENES[at..end].to_owned());
    }
    std::fs::read_to_string(format!("{}/../{name}", env!("CARGO_MANIFEST_DIR"))).ok()
}

/// Read `file` with `change` applied to the texts of all its files.
fn load(
    file: &str,
    options: RigOptions,
    change: &dyn Fn(String) -> String,
) -> Result<WheelRigDescription, String> {
    let (folder, _) = file.rsplit_once('/').unwrap();
    let read = |name: &str| text(&format!("{folder}/{name}")).map(change);
    let exists = |name: &str| text(name).is_some();
    WheelRigDescription::load_with(&text(file).unwrap(), &read, folder, &exists, options)
        .map_err(|e| e.to_string())
}

fn reference() -> BTreeMap<&'static str, Vec<(&'static str, &'static str)>> {
    let mut out = BTreeMap::<_, Vec<_>>::new();
    for line in CSV.lines() {
        let (file, rest) = line.split_once(',').unwrap();
        out.entry(file)
            .or_default()
            .push(rest.split_once(',').unwrap());
    }
    out
}

/// The refusals of the compiled parser: the text of its exception, or an assertion without one.
fn refused(result: Result<WheelRigDescription, String>, theirs: &str, file: &str) {
    let ours = result.expect_err(file).to_lowercase();
    assert!(
        theirs == "assertion" || ours.contains(&theirs.to_lowercase()),
        "{file}: {ours} against {theirs}"
    );
}

#[test]
fn crm_terrain_matches_the_compiled_parser() {
    let same = |s: String| s;
    let (mut compared, mut errors, mut notes) = (0, 0, 0);
    for (file, rows) in reference() {
        let theirs: Vec<_> = rows.iter().filter(|r| r.0 != "without_crm").collect();
        for row in rows.iter().filter(|r| r.0 == "without_crm") {
            let plain = RigOptions {
                crm: false,
                ..COMPILED
            };
            refused(load(file, plain, &same), row.1, file);
            errors += 1;
        }
        if theirs[0].0 == "error" {
            refused(load(file, COMPILED, &same), theirs[0].1, file);
            errors += 1;
            continue;
        }
        let d = load(file, COMPILED, &same).unwrap();
        assert_eq!(d.terrain, TerrainType::Crm);
        let of_terrain = |p: &str| {
            p == "rig.terrain" || p.starts_with("rig.patch.") || p.starts_with("rig.crm.")
        };
        let ours: BTreeMap<_, _> = d
            .rows()
            .0
            .into_iter()
            .filter(|r| of_terrain(&r.0))
            .collect();
        assert_eq!(ours.len(), theirs.len(), "{file}");
        for (path, want) in theirs {
            let got = &ours[*path];
            let equal = match (got.parse::<f64>(), want.parse::<f64>()) {
                (Ok(a), Ok(b)) => (a - b).abs() <= TOLERANCE * b.abs(),
                _ => got == want,
            };
            assert!(equal, "{file} {path}: {got} against {want}");
            compared += 1;
            notes += usize::from(path.starts_with("rig.crm.note."));
        }
    }
    assert_eq!((errors, notes), (12, 4));
    assert!(compared > 300, "{compared}");
}

#[test]
fn files_load_with_the_documented_defaults() {
    let same = |s: String| s;
    let read = |file: &str| {
        let d = load(file, RigOptions::default(), &same).unwrap();
        *d.crm.unwrap()
    };
    // YAML_schema_fsisph_simulation.md: boundary markers are shown, with the map JET.
    let bare = read("scenes/rig_bare.yaml");
    assert!(bare.visual.bndry_bce_markers && bare.visual.color_map == "JET");
    // Every side but the top.
    assert_eq!(bare.sides, 0xffef);
    assert_eq!(read("scenes/rig_walls.yaml").sides, 0b10_0110);
    assert_eq!(read("scenes/rig_full.yaml").visual.color_map, "BROWN");
    read("data/yaml/vehicle/wheel_rig/wheel_rig_crm.yaml");
}

#[test]
fn bad_files_are_refused() {
    let file = "scenes/rig_bare.yaml";
    for (from, to) in [
        ("[2, 1, 0.25]", "[2, 1]"),
        ("[2, 1, 0.25]", "[2, .nan, 0.25]"),
        ("[2, 1, 0.25]", "[2, 0, 0.25]"),
        ("[2, 1, 0.25]", "[2, 1, 1e999]"),
        ("physics_problem: CRM", "physics_problem: SAND"),
        ("geometry_type", "geometry"),
        ("initial_spacing: 0.04", "initial_spacing: -1"),
        ("type: SPH", "type: MUD"),
        ("model:\n", "model: [\n"),
    ] {
        let change = |s: String| s.replace(from, to);
        assert!(load(file, RigOptions::default(), &change).is_err(), "{to}");
    }
    // A text of more than 1 MiB is refused, one of 1 MiB is read.
    for (size, ok) in [(1 << 20, true), ((1 << 20) + 1, false)] {
        let change = |s: String| {
            let pad = if s.contains("physics_problem") {
                size - s.len() - 2
            } else {
                0
            };
            if pad > 0 {
                format!("{s}\n#{}", "x".repeat(pad))
            } else {
                s
            }
        };
        assert_eq!(
            load(file, RigOptions::default(), &change).is_ok(),
            ok,
            "{size}"
        );
    }
    // This rigid tire has no contact mesh to sample for the SPH coupling.
    let d = load(file, RigOptions::default(), &|s| s).unwrap();
    let mut p = WheelRigParser::new(d, false).unwrap();
    p.description.custom = false;
    p.description.wheel_json = "data/vehicle/hmmwv/wheel/HMMWV_Wheel.json".into();
    p.description.tire_json = "data/vehicle/hmmwv/tire/HMMWV_RigidTire.json".into();
    let e = p.create_rig(&text).err().unwrap();
    assert!(
        e.reason
            .contains("requires a rigid mesh tire and a supported SPH patch"),
        "{e}"
    );
    assert!(p.rig().is_none());
}
