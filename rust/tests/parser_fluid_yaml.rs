//! Typed description of the SPH and TDPF fluid YAML files against the members of the real
//! ChParserSphYAML and ChParserTdpfYAML (rust/tests/parser-fluid-yaml.csv, made by
//! src/tests/rust/parser-fluid-yaml.sh).
//!
//! Tolerance, declared before the comparison: text, flags and counts are equal; numbers
//! are equal to 1e-15 relative (absolute below one). Values copied from the files are
//! bit-equal; the bound is for the values that the parsers derive: angular rates
//! (2π f, 2π / T), half heights, and angles converted between degrees and radians.
//!
//! Every file has a mode in rust/tests/parser-fluid-yaml.list: `ok` files give the C++
//! rows with and without `compiled_quirks`; `quirks` files give them with it and are
//! rejected or read differently without it; `error` files are rejected by both. The plugin
//! settings of an SPH file that names no `bndry_bce_markers` or color `map` have the defaults
//! of the documentation without `compiled_quirks` in every mode: see [documented].
use chrono_rs::mbs_yaml::fsi::FsiDescription;
use chrono_rs::mbs_yaml::sph::{cyl_side, ReadOptions, SphDescription, MAX_PROFILE_POINTS};
use chrono_rs::mbs_yaml::tdpf::{TdpfDescription, MAX_REFERENCE_POINTS};
use chrono_rs::mbs_yaml::utils::Rows;
use chrono_rs::mbs_yaml::Part;
use chrono_rs::tdpf::{Heave, HeaveConfig, HeaveModel};
use std::collections::BTreeMap;

const CSV: &str = include_str!("parser-fluid-yaml.csv");
const LIST: &str = include_str!("parser-fluid-yaml.list");
const TOLERANCE: f64 = 1e-15;

/// The shipped files: (kind, mode, path from the repository root).
const SHIPPED: [(&str, &str, &str); 10] = [
    ("sph", "ok", "data/yaml/fsi/baffle_flow/sph.yaml"),
    ("sph", "ok", "data/yaml/fsi/cylinder_drop/sph.yaml"),
    ("sph", "ok", "data/yaml/fsi/dam_break/sph.yaml"),
    ("sph", "ok", "data/yaml/fsi/flexible_cable/sph_cfd.yaml"),
    ("sph", "ok", "data/yaml/fsi/flexible_cable/sph_crm.yaml"),
    (
        "sph",
        "ok",
        "data/yaml/fsi/flexible_cable_shaking_tank/sph.yaml",
    ),
    ("sph", "ok", "data/yaml/fsi/sphere_drop/sph.yaml"),
    ("sph", "ok", "data/yaml/fsi/wave_tank/sph.yaml"),
    ("tdpf", "ok", "data/yaml/fsi/sphere_decay/tdpf.yaml"),
    ("tdpf", "ok", "data/yaml/fsi/sphere_regular_waves/tdpf.yaml"),
];

fn root() -> String {
    concat!(env!("CARGO_MANIFEST_DIR"), "/..").to_owned()
}

fn cases() -> Vec<(String, String, String)> {
    let mut out: Vec<_> = SHIPPED
        .iter()
        .map(|(k, m, p)| (k.to_string(), m.to_string(), p.to_string()))
        .collect();
    for line in LIST.lines().filter(|l| !l.trim().is_empty()) {
        let mut w = line.split_whitespace();
        let (kind, mode, name) = (w.next().unwrap(), w.next().unwrap(), w.next().unwrap());
        out.push((kind.into(), mode.into(), format!("rust/tests/{name}")));
    }
    out
}

fn load(kind: &str, label: &str, quirks: bool) -> Result<Vec<(String, String)>, String> {
    let root = root();
    let folder = label.rsplit_once('/').map_or("", |(f, _)| f).to_owned();
    let text = std::fs::read_to_string(format!("{root}/{label}")).expect("file");
    let read = |name: &str| std::fs::read_to_string(format!("{root}/{folder}/{name}")).ok();
    let options = ReadOptions {
        compiled_quirks: quirks,
    };
    let mut rows = Rows::default();
    let result = match kind {
        "sph" => SphDescription::load(label, &text, &read, options)
            .map(|d| d.rows(&mut rows, "sph"))
            .map_err(|e| e.to_string()),
        _ => TdpfDescription::load(label, &text, &read, options)
            .map(|d| d.rows(&mut rows, "tdpf"))
            .map_err(|e| e.to_string()),
    };
    result?;
    // The reference build has no HDF5 (CH_ENABLE_HDF5=OFF): ChOutput::Settings then turns
    // an HDF5 output into NONE and skips mode and fps (ChOutput.cpp:320).
    let mut out = rows.0;
    let hdf5 = out
        .iter()
        .any(|(p, v)| p.ends_with(".output.format") && v == "HDF5");
    for (path, value) in &mut out {
        match path.rsplit('.').next() {
            Some("format") if hdf5 && path.contains(".output.") => *value = "NONE".into(),
            Some("mode") if hdf5 && path.contains(".output.") => *value = "FRAMES".into(),
            Some("fps") if hdf5 && path.contains(".output.") => *value = "100.0".into(),
            _ => {}
        }
    }
    Ok(out)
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

/// The difference of two values (0 for equal text), or `None` when they differ in kind.
fn error(a: &str, b: &str) -> Option<f64> {
    if a == b {
        return Some(0.);
    }
    let (x, y) = (a.parse::<f64>().ok()?, b.parse::<f64>().ok()?);
    if x.is_nan() && y.is_nan() || x == y {
        return Some(0.);
    }
    Some((x - y).abs() / x.abs().max(y.abs()).max(1.))
}

/// The largest error of `rows` against the C++ rows, or a message for the first mismatch.
fn compare(rows: &[(String, String)], expected: &[(&str, &str)]) -> Result<f64, String> {
    if rows.len() != expected.len() {
        let first = rows
            .iter()
            .zip(expected)
            .find(|(r, e)| r.0 != e.0)
            .map(|(r, e)| format!("{} vs {}", r.0, e.0));
        return Err(format!(
            "{} rows, expected {} (first difference: {first:?})",
            rows.len(),
            expected.len()
        ));
    }
    let mut worst: f64 = 0.;
    for ((path, value), (ref_path, ref_value)) in rows.iter().zip(expected) {
        if path != ref_path {
            return Err(format!("path {path}, expected {ref_path}"));
        }
        match error(value, ref_value) {
            Some(e) if e <= TOLERANCE => worst = worst.max(e),
            _ => return Err(format!("{path} = {value}, expected {ref_value}")),
        }
    }
    Ok(worst)
}

/// The compiled rows with the defaults of YAML_schema_fsisph_simulation.md for the two settings
/// that the constructor of the compiled ones sets otherwise (ChSphVisualizationVSG.cpp:998).
fn documented(label: &str, rows: &[(String, String)]) -> Vec<(String, String)> {
    let text = std::fs::read_to_string(format!("{}/{label}", root())).unwrap();
    let mut out = rows.to_vec();
    for (path, key, value) in [
        (
            "sph.sph_visual.bndry_bce_markers",
            "bndry_bce_markers:",
            "1",
        ),
        ("sph.sph_visual.color_map", " map:", "JET"),
    ] {
        if text.contains(key) {
            continue;
        }
        if let Some(row) = out.iter_mut().find(|r| r.0 == path) {
            assert!(row.1 != value, "{label}: no quirk");
            row.1 = value.into();
        }
    }
    out
}

#[test]
fn every_file_matches_the_cpp_parsers() {
    let reference = reference();
    let cases = cases();
    assert_eq!(reference.len(), cases.len(), "files in the reference table");
    let (mut worst, mut values): (f64, usize) = (0., 0);
    for (kind, mode, label) in &cases {
        let expected = &reference[label.as_str()];
        let rejected = expected == &[("error", "1")];
        assert_eq!(rejected, mode == "error", "{label}: mode {mode}");
        let quirks = load(kind, label, true);
        let strict = load(kind, label, false);
        if rejected {
            assert!(
                quirks.is_err() && strict.is_err(),
                "{label} must be rejected"
            );
            continue;
        }
        let rows = quirks.unwrap_or_else(|e| panic!("{label}: {e}"));
        worst = worst.max(compare(&rows, expected).unwrap_or_else(|e| panic!("{label}: {e}")));
        values += rows.len();
        match (mode.as_str(), strict) {
            ("ok", Ok(s)) => assert_eq!(
                s,
                documented(label, &rows),
                "{label}: the strict reading differs"
            ),
            ("ok", Err(e)) => panic!("{label}: rejected without quirks: {e}"),
            (_, Ok(s)) => assert!(compare(&s, expected).is_err(), "{label}: no quirk"),
            (_, Err(_)) => {}
        }
    }
    println!("{values} values, largest relative error {worst:e}");
    assert!(values > 1500);
}

/// GetSphVisualizationSettings and GetTdpfVisualizationSettings without a `visualization` block.
#[test]
fn plugin_settings_have_the_documented_defaults() {
    let d = sph(BOX, "", false).unwrap().sph_visual;
    assert_eq!((d.bndry_bce_markers, d.color_map), (true, "JET"));
    let d = sph(BOX, "", true).unwrap().sph_visual;
    assert_eq!((d.bndry_bce_markers, d.color_map), (false, "FAST"));
    let d = TdpfDescription::default().tdpf_visual;
    assert_eq!(
        (d.update_fps, d.color_type, d.color_map),
        (30., "NONE", "FAST")
    );
    assert_eq!(d.range, [-1., 1.]);
}

fn sph(model: &str, solver: &str, quirks: bool) -> Result<SphDescription, String> {
    let sim = "chrono-version: 11.0\ntype: SPH\nmodel: m.yaml\nsolver: s.yaml\n";
    let read = |name: &str| match name {
        "m.yaml" => Some(format!("chrono-version: 11.0\n{model}")),
        "s.yaml" => Some(format!("chrono-version: 11.0\n{solver}")),
        _ => None,
    };
    let options = ReadOptions {
        compiled_quirks: quirks,
    };
    SphDescription::load("x/sim.yaml", sim, &read, options).map_err(|e| e.to_string())
}

const BOX: &str = "model:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n  fluid_domain:\n    dimensions: [1, 1, 1]\n";

#[test]
fn shifting_names_defaults_and_rejections() {
    use chrono_rs::sph::shifting::Method;

    let read = |solver: &str| sph(BOX, solver, false).map(|d| d.sph.shifting_method);
    assert_eq!(read("").unwrap(), Some(Method::Xsph));
    for (name, expected) in [
        ("none", None),
        ("PPST", Some(Method::Ppst)),
        ("Xsph", Some(Method::Xsph)),
        ("PPST_XSPH", Some(Method::PpstXsph)),
        ("Diffusion", Some(Method::Diffusion)),
        ("diffusion_xsph", Some(Method::DiffusionXsph)),
    ] {
        let solver = format!("particle_shifting:\n  shifting_method: {name}\n");
        assert_eq!(read(&solver).unwrap(), expected);
    }
    let typo = include_str!("parser-fluid-sph-shifting-invalid.yaml");
    for method in ["DIFUSSION", "typo"] {
        let solver = typo.replace("DIFUSSION", method);
        let error = read(&solver).unwrap_err();
        assert!(
            error.contains("particle_shifting.shifting_method"),
            "{error}"
        );
        assert!(error.contains(&format!("unknown value '{method}'; valid values: NONE, PPST, XSPH, PPST_XSPH, DIFFUSION, DIFFUSION_XSPH")), "{error}");
    }
    assert_eq!(
        sph(BOX, typo, true).unwrap().sph.shifting_method,
        Some(Method::Xsph)
    );
}

#[test]
fn cylindrical_bottom_and_top_walls_use_the_cylinder_bits() {
    let model = "model:\n  physics_problem: CFD\n  geometry_type: CYLINDRICAL\n  fluid_domain:\n    inner_radius: 0\n    outer_radius: 1\n    height: 1\n    cyl_walls:\n      side: [false, true]\n      z: [true, true]\n";
    let code = |quirks| match sph(model, "", quirks).unwrap().fluid_domain {
        Some(d) => d.wall_code(),
        None => panic!("no domain"),
    };
    // Documented: the bottom and top walls of the annulus.
    assert_eq!(
        code(false),
        cyl_side::SIDE_EXT | cyl_side::Z_NEG | cyl_side::Z_POS
    );
    // Compiled: BoxSide::Z_NEG | BoxSide::Z_POS, bits that CylSide does not know.
    assert_eq!(code(true), cyl_side::SIDE_EXT | (1 << 5) | (1 << 4));
}

#[test]
fn unknown_keys_and_names_are_rejected_unless_quirks() {
    let extra = format!("{BOX}    colour: blue\n");
    let e = sph(&extra, "", false).unwrap_err();
    assert!(
        e.contains("fluid_domain.colour") && e.contains("unknown key"),
        "{e}"
    );
    let d = sph(&extra, "", true).unwrap();
    assert_eq!(
        d.ignored,
        vec!["x/m.yaml.model.fluid_domain.colour".to_owned()]
    );
    let solver = "kernel:\n  kernel_type: GAUSS\n";
    assert!(sph(BOX, solver, false).unwrap_err().contains("GAUSS"));
    let d = sph(BOX, solver, true).unwrap();
    assert_eq!(d.notes.len(), 1);
    assert_eq!(d.sph.kernel_type, chrono_rs::sph::Kernel::CubicSpline);
    // Schema ranges.
    for bad in [
        "boundary_conditions:\n  num_bce_layers: 0\n",
        "kernel:\n  initial_spacing: -0.1\n",
        "particle_shifting:\n  shifting_diffusion_A: 7\n",
        "integration:\n  time_step: -1\n",
    ] {
        assert!(sph(BOX, bad, false).is_err(), "{bad}");
    }
}

#[test]
fn a_wave_tank_accepts_the_domains_of_the_schema() {
    // The schema allows the domains beside a wave tank; the C++ does not read them.
    let model = "model:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n  wave_tank:\n    type: PISTON\n    tank_dimensions: [1, 1, 1]\n    water_depth: 0.5\n    actuation_function:\n      type: CONSTANT\n      value: 0\n  fluid_domain:\n    dimensions: [1, 1, 1]\n    box_walls:\n      x: [true, true]\n      y: [true, true]\n      z: [true, false]\n  computational_domain:\n    aabb_min: [0, 0, 0]\n    aabb_max: [1, 1, 1]\n";
    for quirks in [false, true] {
        let d = sph(model, "", quirks).unwrap();
        assert!(d.wave_tank.is_some() && d.fluid_domain.is_none());
        assert!(d.computational_domain.is_none());
        assert_eq!(d.notes.len(), 2, "{:?}", d.notes);
    }
}

#[test]
fn profile_size_is_limited() {
    let tank = |n: usize| {
        let points: Vec<String> = (0..n).map(|i| format!("[{i}, 0]")).collect();
        format!("model:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n  wave_tank:\n    type: PISTON\n    tank_dimensions: [1, 1, 1]\n    water_depth: 0.5\n    profile: [{}]\n    actuation_function:\n      type: CONSTANT\n      value: 0\n", points.join(", "))
    };
    let d = sph(&tank(MAX_PROFILE_POINTS), "", false).unwrap();
    assert_eq!(
        d.wave_tank.unwrap().profile.unwrap().len(),
        MAX_PROFILE_POINTS
    );
    assert!(sph(&tank(MAX_PROFILE_POINTS + 1), "", false)
        .unwrap_err()
        .contains("more than"));
}

fn tdpf(model: &str, solver: &str, quirks: bool) -> Result<TdpfDescription, String> {
    let sim = "chrono-version: 11.0\ntype: TDPF\nmodel: m.yaml\nsolver: s.yaml\n";
    let read = |name: &str| match name {
        "m.yaml" => Some(format!(
            "chrono-version: 11.0\nmodel:\n  h5_file: a.h5\n{model}"
        )),
        "s.yaml" => Some(format!("chrono-version: 11.0\n{solver}")),
        _ => None,
    };
    let options = ReadOptions {
        compiled_quirks: quirks,
    };
    TdpfDescription::load("sim.yaml", sim, &read, options).map_err(|e| e.to_string())
}

#[test]
fn tdpf_ranges_and_limits() {
    let zero = "  waves:\n    type: REGULAR\n    height: 1\n    period: 0\n";
    assert!(tdpf(zero, "", false).unwrap_err().contains("positive"));
    assert_eq!(tdpf(zero, "", true).unwrap().sea_state.omega, f64::INFINITY);
    let window = "radiation:\n  smoothing:\n    type: SG\n    window_length: 2\n";
    assert!(tdpf("", window, false).is_err());
    assert_eq!(
        tdpf("", window, true).unwrap().radiation.smoothing_window,
        3
    );
    let even = "radiation:\n  smoothing:\n    type: SG\n    window_length: 6\n";
    assert_eq!(tdpf("", even, false).unwrap().radiation.smoothing_window, 7);
    let bins = |n: i32| {
        format!("  waves:\n    type: IRREGULAR\n    height: 1\n    period: 5\n    discretization:\n      n_omega: {n}\n      n_theta: 4\n")
    };
    assert!(tdpf(&bins(1 << 18), "", false).is_ok());
    assert!(tdpf(&bins((1 << 18) + 1), "", false)
        .unwrap_err()
        .contains("bins"));
    // The schema allows height, period, phase and stretching for every wave type; the C++
    // reads them only for some types. Such a key is accepted with a note.
    let mixed = "  waves:\n    type: NONE\n    height: 1\n    period: 5\n    phase: 0.5\n    stretching: false\n";
    for quirks in [false, true] {
        let d = tdpf(mixed, "", quirks).unwrap();
        assert_eq!(d.sea_state.amplitude, 0.);
        assert_eq!(d.notes.len(), 4, "{:?}", d.notes);
    }
    let irregular = "  waves:\n    type: IRREGULAR\n    height: 1\n    period: 5\n    phase: 0.5\n";
    assert_eq!(tdpf(irregular, "", false).unwrap().sea_state.phase_rad, 0.);
    // A key outside the schema of another wave type stays an error.
    let other = "  waves:\n    type: NONE\n    gamma: 2\n";
    assert!(tdpf(other, "", false).unwrap_err().contains("unknown key"));
    let fraction = "radiation:\n  taper:\n    start_fraction: 1.5\n";
    assert!(tdpf("", fraction, false).is_err());
}

/// A model text, a solver text, the value read and the value expected.
type Case<'a, T> = (&'a str, &'a str, &'a dyn Fn(&T) -> f64, f64);

#[test]
fn quirks_keep_the_values_outside_the_schema_ranges() {
    // The C++ readers check no range: with compiled_quirks every value is kept.
    let sph_cases: [Case<SphDescription>; 9] = [
        ("", "boundary_conditions:\n  num_bce_layers: 0\n", &|d| f64::from(d.sph.num_bce_layers), 0.),
        ("", "kernel:\n  initial_spacing: -0.1\n", &|d| d.sph.initial_spacing, -0.1),
        ("", "integration:\n  time_step: -1\n", &|d| d.time_step, -1.),
        ("", "sph:\n  density_reinit_steps: -5\n", &|d| f64::from(d.sph.density_reinit_steps), -5.),
        ("", "proximity_search:\n  num_proximity_search_steps: 0\n", &|d| f64::from(d.sph.num_proximity_search_steps), 0.),
        ("", "viscosity:\n  artificial_viscosity: -0.5\n", &|d| d.sph.artificial_viscosity, -0.5),
        ("  fluid_properties:\n    density: -1\n", "", &|d| d.fluid_props.density, -1.),
        ("  soil_properties:\n    Young_modulus: -2\n", "", &|d| d.soil_props.young_modulus, -2.),
        ("  wave_tank:\n    type: PISTON\n    tank_dimensions: [1, 1, 1]\n    water_depth: -0.5\n    actuation_function:\n      type: CONSTANT\n      value: 0\n", "", &|d| d.wave_tank.as_ref().unwrap().depth, -0.5),
    ];
    for (model, solver, value, expected) in sph_cases {
        let model = if model.contains("wave_tank") {
            format!("model:\n  physics_problem: CFD\n  geometry_type: CARTESIAN\n{model}")
        } else {
            format!("{BOX}{model}")
        };
        assert!(sph(&model, solver, false).is_err(), "{model}{solver}");
        let d = sph(&model, solver, true).unwrap_or_else(|e| panic!("{model}{solver}: {e}"));
        assert_eq!(value(&d), expected, "{model}{solver}");
    }
    let tdpf_cases: [Case<TdpfDescription>; 9] = [
        (
            "",
            "radiation:\n  taper:\n    start_fraction: 1.5\n",
            &|d| d.radiation.taper_start_fraction,
            1.5,
        ),
        (
            "",
            "radiation:\n  truncation_time: -1\n",
            &|d| d.radiation.truncation_time,
            -1.,
        ),
        (
            "",
            "radiation:\n  state_space:\n    r2_threshold: 2\n",
            &|d| d.radiation.r2_threshold,
            2.,
        ),
        (
            "",
            "radiation:\n  state_space:\n    max_order: 0\n",
            &|d| f64::from(d.radiation.max_order),
            0.,
        ),
        (
            "",
            "excitation:\n  truncation_time: -2\n",
            &|d| d.excitation_truncation_time,
            -2.,
        ),
        (
            "  waves:\n    type: REGULAR\n    height: -1\n    period: 5\n",
            "",
            &|d| d.sea_state.amplitude,
            -0.5,
        ),
        (
            "  waves:\n    type: REGULAR\n    height: 1\n    period: -5\n",
            "",
            &|d| d.sea_state.omega,
            -std::f64::consts::TAU / 5.,
        ),
        (
            "  waves:\n    type: NONE\n    depth: -3\n",
            "",
            &|d| d.sea_state.depth,
            -3.,
        ),
        (
            "  waves:\n    type: IRREGULAR\n    height: 1\n    period: 5\n    nfrequencies: 0\n",
            "",
            &|d| f64::from(d.sea_state.n_omega),
            0.,
        ),
    ];
    for (model, solver, value, expected) in tdpf_cases {
        assert!(tdpf(model, solver, false).is_err(), "{model}{solver}");
        let d = tdpf(model, solver, true).unwrap_or_else(|e| panic!("{model}{solver}: {e}"));
        assert_eq!(value(&d), expected, "{model}{solver}");
    }
}

/// Load an FSI wrapper of data/yaml/fsi, with `edit` applied to the text of each file.
fn fsi(dir: &str, file: &str, edit: &dyn Fn(&str, String) -> String) -> FsiDescription {
    let folder = format!("data/yaml/fsi/{dir}");
    let root = root();
    let read = |name: &str| {
        std::fs::read_to_string(format!("{root}/{folder}/{name}"))
            .ok()
            .map(|t| edit(name, t))
    };
    let text = read(file).expect("wrapper");
    FsiDescription::load(&text, &read, &folder, &|_| false).expect("wrapper")
}

#[test]
fn tdpf_wrapper_builds_the_heave_model() {
    let same = |_: &str, t: String| t;
    let d = fsi(
        "sphere_regular_waves",
        "fsi_sphere_regular_waves.yaml",
        &same,
    );
    let c = d.heave_config().expect("heave settings");
    // Body1 of mbs_model.yaml at z = -1 with 261800 kg, a wave of height 3 m and
    // period 5 s, the FSI gravity of -9.8 m/s², and the TSDA of zero coefficients.
    let expected = HeaveConfig {
        mass: 261800.,
        gravity: -9.8,
        position: -1.,
        velocity: 0.,
        damping: 0.,
        amplitude: 1.5,
        period: 5.,
        phase: 0.,
        ramp_duration: 0.,
    };
    let values = |c: &HeaveConfig| {
        [
            c.mass,
            c.gravity,
            c.position,
            c.velocity,
            c.damping,
            c.amplitude,
            c.period,
            c.phase,
            c.ramp_duration,
        ]
    };
    assert_eq!(values(&c), values(&expected));
    let mut built = d.heave().unwrap();
    // The hydrostatic loads scale from the 9.81 m/s² of the HDF5 file to the FSI gravity.
    let mut model = HeaveModel::sphere_5m();
    model.buoyancy *= 9.8 / 9.81;
    model.stiffness *= 9.8 / 9.81;
    let mut by_hand = Heave::new(model, expected).unwrap();
    for _ in 0..300 {
        assert_eq!(built.step(d.step), by_hand.step(d.step));
    }
    assert!(built.state().position != -1.);
    // A damper of the TSDA becomes the damping to ground; a spring is refused.
    let damped = fsi(
        "sphere_regular_waves",
        "fsi_sphere_regular_waves.yaml",
        &|n, t| {
            if n == "mbs_model.yaml" {
                t.replace("damping_coefficient: 0.0", "damping_coefficient: 2.5e4")
            } else {
                t
            }
        },
    );
    assert_eq!(damped.heave_config().unwrap().damping, 2.5e4);
    for (file, from, to, part) in [
        (
            "mbs_model.yaml",
            "spring_coefficient: 0.0",
            "spring_coefficient: 10.0",
            Part::Tsda,
        ),
        (
            "mbs_model.yaml",
            "axis: [0, 0, 1]",
            "axis: [0, 1, 0]",
            Part::Joint,
        ),
        (
            "tdpf_model.yaml",
            "direction: 0.0",
            "direction: 30.0",
            Part::Fluid,
        ),
        ("tdpf_model.yaml", "sphere_5.0", "sphere_0.12", Part::Fluid),
        (
            "tdpf_solver.yaml",
            "truncation_time: 0",
            "truncation_time: 5",
            Part::Fluid,
        ),
        (
            "tdpf_solver.yaml",
            "interpolation: CARTESIAN",
            "interpolation: POLAR",
            Part::Fluid,
        ),
        (
            "fsi_sphere_regular_waves.yaml",
            "gravity: [0, 0, -9.8]",
            "gravity: [0.1, 0, -9.8]",
            Part::Fluid,
        ),
    ] {
        let d = fsi(
            "sphere_regular_waves",
            "fsi_sphere_regular_waves.yaml",
            &|n, t| {
                if n == file {
                    assert!(t.contains(from), "{from}");
                    t.replacen(from, to, 1)
                } else {
                    t
                }
            },
        );
        let e = d.heave().unwrap_err();
        assert_eq!(e.part, part, "{to}: {e}");
    }
    // The decay test names the 0.12 m sphere, which is not embedded; SPH is no TDPF.
    let decay = fsi("sphere_decay", "fsi_sphere_decay.yaml", &same);
    assert!(decay.heave().unwrap_err().reason.contains("sphere_5.0"));
    let sph = fsi("dam_break", "fsi_dam_break.yaml", &same);
    assert!(sph.heave().unwrap_err().reason.contains("TDPF"));
}

/// The regular-wave sphere wrapper with every `(file, from, to)` edit applied once.
fn edited(edits: &[(&str, &str, &str)]) -> FsiDescription {
    fsi(
        "sphere_regular_waves",
        "fsi_sphere_regular_waves.yaml",
        &|n, mut t| {
            for (file, from, to) in edits {
                if n == *file {
                    assert!(t.contains(from), "{from}");
                    t = t.replacen(from, to, 1);
                }
            }
            t
        },
    )
}

#[test]
fn heave_hydrostatics_follow_the_fsi_gravity() {
    // SEA-Stack HydrostaticsComponent: buoyancy rho (-g) V and stiffness rho |g| A with
    // the FSI gravity g; the excitation keeps the rho g of the HDF5 file.
    let file = HeaveModel::sphere_5m();
    let (rho, volume, area) = (1000., 261.724, 78.531);
    assert!((file.buoyancy - rho * 9.81 * volume).abs() <= 1e-9);
    for g in [9.8, 4.905, 0.] {
        let gravity = format!("gravity: [0, 0, {}]", -g);
        let d = edited(&[(
            "fsi_sphere_regular_waves.yaml",
            "gravity: [0, 0, -9.8]",
            &gravity,
        )]);
        let m = d.heave_model().expect("heave model");
        assert!((m.buoyancy - rho * g * volume).abs() <= 1e-9 * rho * volume);
        assert!((m.stiffness - rho * g * area).abs() <= 1e-9 * rho * area);
        assert_eq!(m.excitation, file.excitation);
        assert_eq!(m.radiation, file.radiation);
        assert_eq!(m.added_mass, file.added_mass);
        assert_eq!(m.reference_z, file.reference_z);
    }
    // A sphere of the displaced mass, at the reference height in still water, stays at
    // rest whatever the gravity.
    let d = edited(&[
        (
            "fsi_sphere_regular_waves.yaml",
            "gravity: [0, 0, -9.8]",
            "gravity: [0, 0, -4.905]",
        ),
        (
            "mbs_model.yaml",
            "location: [0, 0, -1.0]",
            "location: [0, 0, -2.0]",
        ),
        ("mbs_model.yaml", "mass: 261800", "mass: 261724"),
        ("tdpf_model.yaml", "height: 3.0", "height: 0.0"),
    ]);
    let mut h = d.heave().unwrap();
    for _ in 0..200 {
        h.step(d.step).unwrap();
    }
    assert!((h.state().position + 2.).abs() < 1e-9, "{:?}", h.state());
    // Upward gravity would turn the buoyancy downward: refused.
    let up = edited(&[(
        "fsi_sphere_regular_waves.yaml",
        "gravity: [0, 0, -9.8]",
        "gravity: [0, 0, 9.8]",
    )]);
    assert_eq!(up.heave().unwrap_err().part, Part::Fluid);
}

#[test]
fn heave_refuses_the_settings_it_does_not_represent() {
    // The prismatic guide removes a velocity across Z, an angular velocity and a rotation
    // of the FSI body from the C++ run, and the hydrostatics depend on the rotation: the
    // heave model refuses them instead of dropping them.
    let body = "      fixed: false\n";
    for (file, from, to, part) in [
        (
            "mbs_model.yaml",
            body,
            "      fixed: false\n      initial_linear_velocity: [0.5, 0, 0]\n",
            Part::Body,
        ),
        (
            "mbs_model.yaml",
            body,
            "      fixed: false\n      initial_angular_velocity: [0, 0, 0.1]\n",
            Part::Body,
        ),
        (
            "mbs_model.yaml",
            body,
            "      fixed: false\n      orientation: [0.3, 0, 0]\n",
            Part::Body,
        ),
        (
            "fsi_sphere_regular_waves.yaml",
            "time_step: 1e-2",
            "time_step: 0",
            Part::Fluid,
        ),
        (
            "fsi_sphere_regular_waves.yaml",
            "time_step: 1e-2",
            "time_step: -1e-2",
            Part::Fluid,
        ),
    ] {
        let d = edited(&[(file, from, to)]);
        let e = d.heave().unwrap_err();
        assert_eq!(e.part, part, "{to}: {e}");
    }
    // A vertical initial velocity is used.
    let rising = edited(&[(
        "mbs_model.yaml",
        body,
        "      fixed: false\n      initial_linear_velocity: [0, 0, 0.5]\n",
    )]);
    assert_eq!(rising.heave_config().unwrap().velocity, 0.5);
}

#[test]
fn heave_reads_the_phase_ramp_and_center_of_mass() {
    let d = edited(&[
        (
            "tdpf_model.yaml",
            "phase: 0.0",
            "phase: 0.5\n    ramp_duration: 2.0",
        ),
        (
            "mbs_model.yaml",
            "      com:\n        location: [0, 0, 0]",
            "      com:\n        location: [0, 0, 0.5]",
        ),
    ]);
    let c = d.heave_config().unwrap();
    assert_eq!((c.phase, c.ramp_duration, c.position), (0.5, 2., -0.5));
    // More parts than the heave model represents.
    let second = "  tsdas:\n    - name: second\n      type: TSDA\n      body1: ground\n      body2: body1\n      point1: [0, 0, 0]\n      point2: [0, 0, -1]\n      spring_coefficient: 0.0\n      damping_coefficient: 1.0\n      free_length: 0.0\n";
    for (file, from, to, part) in [
        (
            "tdpf_model.yaml",
            "  h5_file: fsi-tdpf/sphere_5.0/sphere.h5",
            "  h5_file: fsi-tdpf/sphere_5.0/sphere.h5\n  h5_reference_points: [[0, 0, 0]]",
            Part::Fluid,
        ),
        (
            "tdpf_model.yaml",
            "phase: 0.0",
            "phase: 0.0\n    depth: 100.0",
            Part::Fluid,
        ),
        ("mbs_model.yaml", "  tsdas:\n", second, Part::Body),
        (
            "mbs_model.yaml",
            "point2: [0, 0, -1]",
            "point2: [0, 0, 0]",
            Part::Tsda,
        ),
    ] {
        let e = edited(&[(file, from, to)]).heave().unwrap_err();
        assert_eq!(e.part, part, "{to}: {e}");
    }
}

#[test]
fn sph_step_defaults_to_that_of_the_cpp() {
    // ChParserSphYAML::SimParams: time_step(1e-4) when the solver has no integration block.
    assert_eq!(sph(BOX, "", false).unwrap().time_step, 1e-4);
}

#[test]
fn reference_points_are_limited() {
    // About 130,000 points fit in 1 MiB; their rows took 80 MiB of Wasm memory in one call.
    let points = |n: usize| {
        format!(
            "  h5_reference_points: [{}]\n",
            vec!["[0, 0, 1]"; n].join(", ")
        )
    };
    for quirks in [false, true] {
        let d = tdpf(&points(MAX_REFERENCE_POINTS), "", quirks).unwrap();
        assert_eq!(d.h5_reference_points.len(), MAX_REFERENCE_POINTS);
        let e = tdpf(&points(MAX_REFERENCE_POINTS + 1), "", quirks).unwrap_err();
        assert!(e.contains("more than"), "{e}");
    }
}
