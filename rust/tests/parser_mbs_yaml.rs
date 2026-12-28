//! Typed description of the multibody YAML files against the members of the real
//! ChParserMbsYAML (rust/tests/parser-mbs-yaml.csv, made by src/tests/rust/parser-mbs-yaml.sh).
//!
//! Tolerance, declared before the comparison: text and counts are equal; numbers
//! are equal to 1e-15 absolute for values below one and 1e-15 relative above one.
//! Values copied from the file are bit-equal in practice; the bound is for the
//! rotations that the parser derives with trigonometric functions. The rotations of
//! cylinder shapes come from `ChMatrix33::GetQuaternion` without trigonometry and are
//! bit-equal.
use chrono_rs::mbs_yaml::description::MbsDescription;
use chrono_rs::mbs_yaml::fsi::{FluidModel, FsiDescription};
use chrono_rs::mbs_yaml::sph::ReadOptions;

const NO_CRM: RigOptions = RigOptions {
    crm: false,
    compiled_quirks: false,
};
const QUIRKS: ReadOptions = ReadOptions {
    compiled_quirks: true,
};
use chrono_rs::mbs_yaml::vehicle::{RigOptions, VehicleDescription, WheelRigDescription};
use std::collections::{BTreeMap, BTreeSet};

const CSV: &str = include_str!("parser-mbs-yaml.csv");

macro_rules! files {
    ($($label:literal => $path:literal),* $(,)?) => {
        const FILES: &[(&str, &str)] = &[$(($label, include_str!(concat!("../../", $path)))),*];
    };
}
files! {
    "data/yaml/mbs/mbs.yaml" => "data/yaml/mbs/mbs.yaml",
    "data/yaml/mbs/mbs_controller.yaml" => "data/yaml/mbs/mbs_controller.yaml",
    "data/yaml/fea/mbs.yaml" => "data/yaml/fea/mbs.yaml",
    "data/yaml/mbs/model_slider_crank.yaml" => "data/yaml/mbs/model_slider_crank.yaml",
    "data/yaml/mbs/model_slider_crank_reduced.yaml" => "data/yaml/mbs/model_slider_crank_reduced.yaml",
    "data/yaml/mbs/model_motors.yaml" => "data/yaml/mbs/model_motors.yaml",
    "data/yaml/mbs/model_bushing.yaml" => "data/yaml/mbs/model_bushing.yaml",
    "data/yaml/mbs/model_cylindrical_joint.yaml" => "data/yaml/mbs/model_cylindrical_joint.yaml",
    "data/yaml/mbs/model_inverted_pendulum_load.yaml" => "data/yaml/mbs/model_inverted_pendulum_load.yaml",
    "data/yaml/mbs/model_inverted_pendulum_motor.yaml" => "data/yaml/mbs/model_inverted_pendulum_motor.yaml",
    "data/yaml/fea/model_cables.yaml" => "data/yaml/fea/model_cables.yaml",
    "data/yaml/fea/model_beams.yaml" => "data/yaml/fea/model_beams.yaml",
    "data/yaml/mbs/solver_nonstiff.yaml" => "data/yaml/mbs/solver_nonstiff.yaml",
    "data/yaml/mbs/solver_stiff.yaml" => "data/yaml/mbs/solver_stiff.yaml",
    "data/yaml/fea/solver.yaml" => "data/yaml/fea/solver.yaml",
    "data/yaml/vehicle/vehicle.yaml" => "data/yaml/vehicle/vehicle.yaml",
    "data/yaml/vehicle/model_polaris.yaml" => "data/yaml/vehicle/model_polaris.yaml",
    "data/yaml/vehicle/solver.yaml" => "data/yaml/vehicle/solver.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_rig_rigid.yaml" => "data/yaml/vehicle/wheel_rig/wheel_rig_rigid.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_rig_scm.yaml" => "data/yaml/vehicle/wheel_rig/wheel_rig_scm.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_rig_granular.yaml" => "data/yaml/vehicle/wheel_rig/wheel_rig_granular.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_rig_crm.yaml" => "data/yaml/vehicle/wheel_rig/wheel_rig_crm.yaml",
    "data/yaml/vehicle/wheel_rig/viper_wheel_rig_crm.yaml" => "data/yaml/vehicle/wheel_rig/viper_wheel_rig_crm.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_suspension_rig_rigid.yaml" => "data/yaml/vehicle/wheel_rig/wheel_suspension_rig_rigid.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_suspension_rig_scm.yaml" => "data/yaml/vehicle/wheel_rig/wheel_suspension_rig_scm.yaml",
    "data/yaml/vehicle/wheel_rig/wheel_suspension_rig_crm.yaml" => "data/yaml/vehicle/wheel_rig/wheel_suspension_rig_crm.yaml",
    "data/yaml/vehicle/wheel_rig/rig_model_hmmwv_front_rigidmesh.yaml" => "data/yaml/vehicle/wheel_rig/rig_model_hmmwv_front_rigidmesh.yaml",
    "data/yaml/vehicle/wheel_rig/rig_model_hmmwv_front_tmeasy.yaml" => "data/yaml/vehicle/wheel_rig/rig_model_hmmwv_front_tmeasy.yaml",
    "data/yaml/vehicle/wheel_rig/rig_model_polaris_rigidmesh.yaml" => "data/yaml/vehicle/wheel_rig/rig_model_polaris_rigidmesh.yaml",
    "data/yaml/vehicle/wheel_rig/rig_model_polaris_tmeasy.yaml" => "data/yaml/vehicle/wheel_rig/rig_model_polaris_tmeasy.yaml",
    "data/yaml/vehicle/wheel_rig/rig_model_viper.yaml" => "data/yaml/vehicle/wheel_rig/rig_model_viper.yaml",
    "data/yaml/vehicle/wheel_rig/rig_solver.yaml" => "data/yaml/vehicle/wheel_rig/rig_solver.yaml",
    "data/yaml/vehicle/wheel_rig/terrain_rigid.yaml" => "data/yaml/vehicle/wheel_rig/terrain_rigid.yaml",
    "data/yaml/vehicle/wheel_rig/terrain_scm.yaml" => "data/yaml/vehicle/wheel_rig/terrain_scm.yaml",
    "data/yaml/vehicle/wheel_rig/terrain_granular.yaml" => "data/yaml/vehicle/wheel_rig/terrain_granular.yaml",
    "data/yaml/vehicle/wheel_rig/terrain_crm.yaml" => "data/yaml/vehicle/wheel_rig/terrain_crm.yaml",
    "rust/tests/parser-rig-sim.yaml" => "rust/tests/parser-rig-sim.yaml",
    "rust/tests/parser-rig-model.yaml" => "rust/tests/parser-rig-model.yaml",
    "rust/tests/parser-rig-terrain.yaml" => "rust/tests/parser-rig-terrain.yaml",
    "rust/tests/parser-vehicle-sim.yaml" => "rust/tests/parser-vehicle-sim.yaml",
    "rust/tests/parser-vehicle-model.yaml" => "rust/tests/parser-vehicle-model.yaml",
    "data/yaml/fsi/baffle_flow/mbs.yaml" => "data/yaml/fsi/baffle_flow/mbs.yaml",
    "data/yaml/fsi/baffle_flow/mbs_model.yaml" => "data/yaml/fsi/baffle_flow/mbs_model.yaml",
    "data/yaml/fsi/baffle_flow/mbs_solver.yaml" => "data/yaml/fsi/baffle_flow/mbs_solver.yaml",
    "data/yaml/fsi/cylinder_drop/mbs.yaml" => "data/yaml/fsi/cylinder_drop/mbs.yaml",
    "data/yaml/fsi/cylinder_drop/mbs_model.yaml" => "data/yaml/fsi/cylinder_drop/mbs_model.yaml",
    "data/yaml/fsi/cylinder_drop/mbs_solver.yaml" => "data/yaml/fsi/cylinder_drop/mbs_solver.yaml",
    "data/yaml/fsi/dam_break/mbs.yaml" => "data/yaml/fsi/dam_break/mbs.yaml",
    "data/yaml/fsi/dam_break/mbs_model.yaml" => "data/yaml/fsi/dam_break/mbs_model.yaml",
    "data/yaml/fsi/dam_break/mbs_solver.yaml" => "data/yaml/fsi/dam_break/mbs_solver.yaml",
    "data/yaml/fsi/flexible_cable/mbs.yaml" => "data/yaml/fsi/flexible_cable/mbs.yaml",
    "data/yaml/fsi/flexible_cable/mbs_model.yaml" => "data/yaml/fsi/flexible_cable/mbs_model.yaml",
    "data/yaml/fsi/flexible_cable/mbs_solver.yaml" => "data/yaml/fsi/flexible_cable/mbs_solver.yaml",
    "data/yaml/fsi/flexible_cable_shaking_tank/mbs.yaml" => "data/yaml/fsi/flexible_cable_shaking_tank/mbs.yaml",
    "data/yaml/fsi/flexible_cable_shaking_tank/mbs_model.yaml" => "data/yaml/fsi/flexible_cable_shaking_tank/mbs_model.yaml",
    "data/yaml/fsi/flexible_cable_shaking_tank/mbs_solver.yaml" => "data/yaml/fsi/flexible_cable_shaking_tank/mbs_solver.yaml",
    "data/yaml/fsi/sphere_decay/mbs.yaml" => "data/yaml/fsi/sphere_decay/mbs.yaml",
    "data/yaml/fsi/sphere_decay/mbs_model.yaml" => "data/yaml/fsi/sphere_decay/mbs_model.yaml",
    "data/yaml/fsi/sphere_decay/mbs_solver.yaml" => "data/yaml/fsi/sphere_decay/mbs_solver.yaml",
    "data/yaml/fsi/sphere_drop/mbs.yaml" => "data/yaml/fsi/sphere_drop/mbs.yaml",
    "data/yaml/fsi/sphere_drop/mbs_model.yaml" => "data/yaml/fsi/sphere_drop/mbs_model.yaml",
    "data/yaml/fsi/sphere_drop/mbs_solver.yaml" => "data/yaml/fsi/sphere_drop/mbs_solver.yaml",
    "data/yaml/fsi/sphere_regular_waves/mbs.yaml" => "data/yaml/fsi/sphere_regular_waves/mbs.yaml",
    "data/yaml/fsi/sphere_regular_waves/mbs_model.yaml" => "data/yaml/fsi/sphere_regular_waves/mbs_model.yaml",
    "data/yaml/fsi/sphere_regular_waves/mbs_solver.yaml" => "data/yaml/fsi/sphere_regular_waves/mbs_solver.yaml",
    "data/yaml/fsi/wave_tank/mbs.yaml" => "data/yaml/fsi/wave_tank/mbs.yaml",
    "data/yaml/fsi/wave_tank/mbs_model.yaml" => "data/yaml/fsi/wave_tank/mbs_model.yaml",
    "data/yaml/fsi/wave_tank/mbs_solver.yaml" => "data/yaml/fsi/wave_tank/mbs_solver.yaml",
    "data/yaml/fsi/baffle_flow/fsi_baffle_flow.yaml" => "data/yaml/fsi/baffle_flow/fsi_baffle_flow.yaml",
    "data/yaml/fsi/cylinder_drop/fsi_cylinder_drop.yaml" => "data/yaml/fsi/cylinder_drop/fsi_cylinder_drop.yaml",
    "data/yaml/fsi/dam_break/fsi_dam_break.yaml" => "data/yaml/fsi/dam_break/fsi_dam_break.yaml",
    "data/yaml/fsi/flexible_cable/fsi_flexible_cable_cfd.yaml" => "data/yaml/fsi/flexible_cable/fsi_flexible_cable_cfd.yaml",
    "data/yaml/fsi/flexible_cable/fsi_flexible_cable_crm.yaml" => "data/yaml/fsi/flexible_cable/fsi_flexible_cable_crm.yaml",
    "data/yaml/fsi/flexible_cable_shaking_tank/fsi_flexible_cable_shaking_tank.yaml" => "data/yaml/fsi/flexible_cable_shaking_tank/fsi_flexible_cable_shaking_tank.yaml",
    "data/yaml/fsi/sphere_decay/fsi_sphere_decay.yaml" => "data/yaml/fsi/sphere_decay/fsi_sphere_decay.yaml",
    "data/yaml/fsi/sphere_drop/fsi_sphere_drop.yaml" => "data/yaml/fsi/sphere_drop/fsi_sphere_drop.yaml",
    "data/yaml/fsi/sphere_regular_waves/fsi_sphere_regular_waves.yaml" => "data/yaml/fsi/sphere_regular_waves/fsi_sphere_regular_waves.yaml",
    "data/yaml/fsi/wave_tank/fsi_wave_tank.yaml" => "data/yaml/fsi/wave_tank/fsi_wave_tank.yaml",
    "rust/tests/parser-mbs-sim.yaml" => "rust/tests/parser-mbs-sim.yaml",
    "rust/tests/parser-mbs-model.yaml" => "rust/tests/parser-mbs-model.yaml",
    "rust/tests/parser-mbs-solver.yaml" => "rust/tests/parser-mbs-solver.yaml",
    "rust/tests/parser-mbs-solver-direct.yaml" => "rust/tests/parser-mbs-solver-direct.yaml",
    "rust/tests/parser-mbs-solver-pardiso.yaml" => "rust/tests/parser-mbs-solver-pardiso.yaml",
    "rust/tests/parser-mbs-solver-gmres.yaml" => "rust/tests/parser-mbs-solver-gmres.yaml",
    "rust/tests/parser-mbs-solver-bad.yaml" => "rust/tests/parser-mbs-solver-bad.yaml",
    "rust/tests/parser-mbs-model-bad.yaml" => "rust/tests/parser-mbs-model-bad.yaml",
    "rust/tests/parser-mbs-model-duplicate-point.yaml" => "rust/tests/parser-mbs-model-duplicate-point.yaml",
}

fn text(label: &str) -> &'static str {
    FILES.iter().find(|(l, _)| *l == label).expect("file").1
}

#[derive(Clone, Copy, PartialEq)]
enum Group {
    Sim,
    Solver,
    Model,
}

fn group(path: &str) -> Group {
    if path.starts_with("sim.contact_method")
        || path.starts_with("sim.solver.")
        || path.starts_with("sim.integrator.")
    {
        Group::Solver
    } else if path.starts_with("sim.")
        || path.starts_with("vis_type")
        || path.starts_with("visual.")
        || path.starts_with("output.")
    {
        Group::Sim
    } else {
        Group::Model
    }
}

/// The description of one file as the reference loads it: a wrapper with its two
/// files, or one model file, or one solver file.
fn describe(kind: &str, label: &str) -> Result<MbsDescription, String> {
    let folder = label.rsplit_once('/').map_or("", |(f, _)| f);
    let read = |name: &str| {
        FILES
            .iter()
            .find(|(l, _)| *l == format!("{folder}/{name}"))
            .map(|(_, t)| (*t).to_owned())
    };
    let mut d = MbsDescription::default();
    let result = match kind {
        "wrapper" => MbsDescription::load(text(label), &read, "<ref>", &|_| false),
        "model" => d
            .read_model(label, text(label), "<ref>", &|_| false)
            .map(|()| d.clone()),
        _ => d.read_solver(label, text(label)).map(|()| d.clone()),
    };
    result.map_err(|e| e.to_string())
}

/// The member rows of one file, for every kind of file the reference loads.
fn rows_of(kind: &str, label: &str) -> Result<Vec<(String, String)>, String> {
    let folder = label.rsplit_once('/').map_or("", |(f, _)| f);
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/..");
    // The caller reads the files: the YAML files of the same folder come from the
    // embedded list, the fluid files of an FSI wrapper and the JSON files of the data
    // folder from the disk.
    let read = |name: &str| {
        FILES
            .iter()
            .find(|(l, _)| *l == format!("{folder}/{name}"))
            .map(|(_, t)| (*t).to_owned())
            .or_else(|| std::fs::read_to_string(format!("{root}/{folder}/{name}")).ok())
            .or_else(|| std::fs::read_to_string(format!("{root}/{name}")).ok())
    };
    let exists = |name: &str| std::path::Path::new(&format!("{root}/{name}")).is_file();
    match kind {
        "vehicle" => VehicleDescription::load(text(label), &read, folder, &exists)
            .map(|d| d.rows().0)
            .map_err(|e| e.to_string()),
        // The reference build has no CRM terrain; rig_crm_yaml.rs replays the parser built with it.
        "wheelrig" => WheelRigDescription::load_with(text(label), &read, folder, &exists, NO_CRM)
            .map(|d| d.rows().0)
            .map_err(|e| e.to_string()),
        // Replay the archived FSI settings with the compatibility options used for the fluid files.
        "fsi" => FsiDescription::load_with(text(label), &read, folder, &exists, QUIRKS)
            .map(|d| d.rows().0)
            .map_err(|e| e.to_string()),
        _ => describe(kind, label).map(|d| d.rows().0),
    }
}

fn kind_of(label: &str) -> &'static str {
    let name = label.rsplit('/').next().unwrap();
    if name.starts_with("fsi_") {
        "fsi"
    } else if name == "vehicle.yaml" || name.starts_with("parser-vehicle-sim") {
        "vehicle"
    } else if name.contains("wheel_rig")
        || name.contains("wheel_suspension_rig")
        || name.starts_with("parser-rig-sim")
    {
        "wheelrig"
    } else if name.contains("solver") {
        "solver"
    } else if name.contains("model") {
        "model"
    } else {
        "wrapper"
    }
}

fn same(path: &str, a: &str, b: &str) -> bool {
    if path.contains("_cylinders.") && path.contains(".rot.") {
        return a == b || a.parse::<f64>().ok() == b.parse::<f64>().ok();
    }
    match (a.parse::<f64>(), b.parse::<f64>()) {
        (Ok(x), Ok(y)) => (x - y).abs() <= 1e-15 * x.abs().max(y.abs()).max(1.) || x == y,
        _ => a == b,
    }
}

fn reference() -> BTreeMap<&'static str, Vec<(&'static str, &'static str)>> {
    let mut out = BTreeMap::<_, Vec<_>>::new();
    for line in CSV.lines() {
        let mut part = line.splitn(3, ',');
        let (file, path, value) = (
            part.next().unwrap(),
            part.next().unwrap(),
            part.next().unwrap(),
        );
        out.entry(file).or_default().push((path, value));
    }
    out
}

#[test]
fn every_file_matches_the_members_of_the_cpp_parser() {
    let reference = reference();
    // Support files (rig models, terrains) are read through a wrapper and have no block.
    assert!(reference.keys().all(|l| FILES.iter().any(|(f, _)| f == l)));
    assert!(reference.len() > 60, "{} files", reference.len());
    let mut compared = 0;
    for (label, rows) in &reference {
        let kind = kind_of(label);
        if rows.len() == 1 && rows[0].0 == "error" {
            assert!(
                rows_of(kind, label).is_err(),
                "{label}: the C++ rejects the file"
            );
            continue;
        }
        let here = rows_of(kind, label).unwrap_or_else(|e| panic!("{label}: {e}"));
        let keep = |path: &str| match group(path) {
            Group::Sim => kind != "model" && kind != "solver",
            Group::Solver => kind != "model",
            Group::Model => {
                kind != "solver"
                    && (!matches!(kind, "vehicle" | "wheelrig")
                        || path.starts_with("vehicle.")
                        || path.starts_with("rig."))
            }
        };
        let mut ours: BTreeMap<String, String> =
            here.into_iter().filter(|(p, _)| keep(p)).collect();
        // The reference library has no HDF5 writer. The C++ reader then turns an HDF5
        // request into no output, with the default mode and rate. The description keeps
        // the request of the file; apply the same rule to compare.
        for prefix in ["", "fsi."] {
            if ours
                .get(&format!("{prefix}output.format"))
                .is_some_and(|f| f == "HDF5")
            {
                ours.insert(format!("{prefix}output.format"), "NONE".into());
                ours.insert(format!("{prefix}output.mode"), "FRAMES".into());
                ours.insert(format!("{prefix}output.fps"), "100".into());
            }
        }
        let theirs: BTreeMap<&str, &str> = rows.iter().copied().collect();
        assert_eq!(theirs.len(), rows.len(), "{label}: repeated row paths");
        let a: BTreeSet<&str> = ours.keys().map(String::as_str).collect();
        let b: BTreeSet<&str> = theirs.keys().copied().collect();
        let missing: Vec<_> = b.difference(&a).take(8).collect();
        let extra: Vec<_> = a.difference(&b).take(8).collect();
        assert!(
            missing.is_empty() && extra.is_empty(),
            "{label}: rows only in the C++ {missing:?}, rows only here {extra:?}"
        );
        for (path, value) in &theirs {
            assert!(
                same(path, &ours[*path], value),
                "{label}: {path}: here {} against C++ {value}",
                ours[*path]
            );
            compared += 1;
        }
    }
    assert!(compared > 3000, "compared {compared} values");
}

#[test]
fn files_that_the_cpp_rejects_are_rejected_here() {
    for label in [
        "rust/tests/parser-mbs-solver-bad.yaml",
        "rust/tests/parser-mbs-model-bad.yaml",
        "rust/tests/parser-mbs-model-duplicate-point.yaml",
    ] {
        let error = describe(kind_of(label), label).unwrap_err();
        assert!(!error.is_empty(), "{label}");
    }
    let error = describe("model", "rust/tests/parser-mbs-model-bad.yaml").unwrap_err();
    assert!(error.contains("mass"), "{error}");
}

/// ReadYamlFileType: the loader of each kind of wrapper takes the files of its own type only.
#[test]
fn a_wrapper_of_another_type_is_refused() {
    let wrapper = |kind: &str| format!("chrono-version: 11.0\ntype: {kind}\n");
    let (none, missing) = (|_: &str| None, |_: &str| false);
    type Load<'a> = Box<dyn Fn(&str) -> String + 'a>;
    let loaders: [(&str, Load); 4] = [
        (
            "MBS",
            Box::new(|t| {
                MbsDescription::load(t, &none, "", &missing)
                    .unwrap_err()
                    .to_string()
            }),
        ),
        (
            "VEHICLE",
            Box::new(|t| {
                VehicleDescription::load(t, &none, "", &missing)
                    .unwrap_err()
                    .to_string()
            }),
        ),
        (
            "WHEEL_RIG",
            Box::new(|t| {
                WheelRigDescription::load(t, &none, "", &missing)
                    .unwrap_err()
                    .to_string()
            }),
        ),
        (
            "FSI",
            Box::new(|t| {
                FsiDescription::load(t, &none, "", &missing)
                    .unwrap_err()
                    .to_string()
            }),
        ),
    ];
    for (own, load) in &loaders {
        for (kind, _) in &loaders {
            let error = load(&wrapper(kind));
            let refused = error.contains(&format!("the file is not of type {own}"));
            assert_eq!(refused, kind != own, "{own} loads {kind}: {error}");
        }
        assert!(load("chrono-version: 11.0\n").contains("type"));
    }
}

#[test]
fn keys_that_the_cpp_never_reads_are_reported_not_rejected() {
    let beams = describe("model", "data/yaml/fea/model_beams.yaml").unwrap();
    assert!(beams.fea_beams.is_empty());
    assert!(
        beams.ignored.iter().any(|k| k.ends_with("model.FEA_beams")),
        "{:?}",
        beams.ignored
    );
    let model = describe("model", "rust/tests/parser-mbs-model.yaml").unwrap();
    // A fixed body ignores its mass and inertia; the loader reports them.
    let crank = describe("model", "data/yaml/mbs/model_slider_crank.yaml").unwrap();
    assert!(!crank.bodies.is_empty());
    assert!(
        model
            .ignored
            .iter()
            .any(|k| k.ends_with("tsdas[8].free_length")),
        "{:?}",
        model.ignored
    );
    // The replaced and dropped values are listed too.
    for needle in [
        "unknown joint type",
        "repeated body name 'body_a'",
        "unsupported TSDA element",
        "unsupported RSDA element",
        "unknown collision shape type",
        "unknown actuation type",
        "unknown colormap",
        "composite constraints",
    ] {
        assert!(
            model.notes.iter().any(|n| n.contains(needle)),
            "{needle}: {:?}",
            model.notes
        );
    }
}

#[test]
fn fsi_wrappers_that_the_cpp_rejects_are_rejected_here() {
    let base =
        text("data/yaml/fsi/flexible_cable_shaking_tank/fsi_flexible_cable_shaking_tank.yaml");
    let folder = "data/yaml/fsi/flexible_cable_shaking_tank";
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/..");
    let fluid = std::cell::Cell::new("type: SPH\n");
    let read = |name: &str| match name {
        "bad_fluid.yaml" => Some(fluid.get().to_owned()),
        _ => std::fs::read_to_string(format!("{root}/{folder}/{name}")).ok(),
    };
    let load = |t: &str| FsiDescription::load(t, &read, folder, &|_| false);
    let accepted = load(base).expect("the wrapper as written");
    assert_eq!(accepted.meshes[0].bce_pattern_1d, "STAR");
    assert!(accepted.frame_acceleration.is_some());
    for (from, to, needle) in [
        ("type: FSI", "type: MBS", "not of type FSI"),
        (
            "bce_pattern_1D: STAR",
            "bce_pattern_1D: RING",
            "1-D BCE pattern",
        ),
        (
            "remove_center: false",
            "bce_pattern_2D: SIDE",
            "2-D BCE pattern",
        ),
        (
            "node_directions: NONE",
            "node_directions: SOME",
            "node directions",
        ),
        ("  time_step: 1e-4\n", "", "time_step"),
        ("chrono-version: 11.0", "chrono-version: 9.0", "version"),
        (
            "    - name: cable\n",
            "    - bce_pattern_2D: INWARD\n",
            "name",
        ),
    ] {
        assert!(base.contains(from), "{from}");
        let error = load(&base.replacen(from, to, 1)).unwrap_err().to_string();
        assert!(error.contains(needle), "{needle}: {error}");
    }
    // The fluid file is read by the reader of its type; an unknown type is refused.
    let FluidModel::Sph(sph) = &accepted.fluid_model else {
        panic!("an SPH fluid");
    };
    assert_eq!(sph.name, "Shaking tank");
    let wrapper = base.replacen("fluid: \"sph.yaml\"", "fluid: \"bad_fluid.yaml\"", 1);
    fluid.set("type: LBM\n");
    let error = load(&wrapper).unwrap_err().to_string();
    assert!(error.contains("not a known fluid"), "{error}");
    let missing = base.replacen("mbs:   \"mbs.yaml\"", "mbs:   \"none.yaml\"", 1);
    assert!(load(&missing).is_err());
    // The bundled wave tank selects diffusion. A typo in the fluid file rejects the wrapper.
    let folder = "data/yaml/fsi/wave_tank";
    let read = |name: &str| std::fs::read_to_string(format!("{root}/{folder}/{name}")).ok();
    let wave = text("data/yaml/fsi/wave_tank/fsi_wave_tank.yaml");
    let d = FsiDescription::load(wave, &read, folder, &|_| false).unwrap();
    let FluidModel::Sph(sph) = d.fluid_model else {
        panic!("Expected SPH")
    };
    assert_eq!(
        sph.sph.shifting_method,
        Some(chrono_rs::sph::shifting::Method::Diffusion)
    );
    assert_eq!(
        [
            sph.sph.shifting_diffusion_a,
            sph.sph.shifting_diffusion_afsm,
            sph.sph.shifting_diffusion_afst
        ],
        [1., 3., 2.]
    );
    let invalid = |name: &str| read(name).map(|s| s.replace("DIFFUSION", "DIFUSSION"));
    let error = FsiDescription::load(wave, &invalid, folder, &|_| false).unwrap_err();
    assert!(error.to_string().contains("DIFUSSION"), "{error}");
    assert!(FsiDescription::load_with(wave, &invalid, folder, &|_| false, QUIRKS).is_ok());
}
