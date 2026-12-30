//! The wheel test rig of a YAML file (`WheelRigParser`) against the real ChParserWheelRigYAML of
//! src/tests/rust/wheel-rig-yaml.sh: CreateRig, WriteOutput and GeneratePlots in nine cases.
use chrono_rs::mbs_yaml::rig::{WheelRigParser, MAX_FACTORIES, MAX_PLOT_FRAMES};
use chrono_rs::mbs_yaml::vehicle::WheelRigDescription;
use chrono_rs::mbs_yaml::BuildError;
use chrono_rs::wheel::WheelAssembly;
use std::collections::BTreeMap;

const SCENES: &str = include_str!("wheel-rig-yaml-scenes.txt");
const CSV: &str = include_str!("wheel-rig-yaml.csv");
const TEXT: &str = include_str!("wheel-rig-yaml.txt");

/// The named sections of a text file.
fn sections(text: &'static str) -> BTreeMap<&'static str, String> {
    let mut out = BTreeMap::new();
    let mut name = "";
    for line in text.lines() {
        match line.strip_prefix("=== ") {
            Some(n) => {
                name = n;
                out.insert(n, String::new());
            }
            None => {
                let text: &mut String = out.get_mut(name).unwrap();
                text.push_str(line);
                text.push('\n');
            }
        }
    }
    out
}

/// A file of data/, or the mesh that a tire file names relative to data/vehicle.
fn data(name: &str) -> Option<String> {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../data/");
    std::fs::read_to_string(format!("{root}{name}"))
        .or_else(|_| std::fs::read_to_string(format!("{root}vehicle/{name}")))
        .ok()
}

fn load(wrapper: &str, scenes: &BTreeMap<&str, String>) -> WheelRigParser {
    let read = |name: &str| scenes.get(name).cloned();
    let exists = |name: &str| data(name).is_some();
    let d = WheelRigDescription::load(wrapper, &read, "", &exists).unwrap();
    WheelRigParser::new(d, true).unwrap()
}

fn parser(scene: usize) -> WheelRigParser {
    let scenes = sections(SCENES);
    load(&scenes[format!("{scene}.yaml").as_str()], &scenes)
}

/// The factory of the reference: an assembly of the vehicle files that the parameters name.
fn json_files(parameters: &[(String, String)]) -> Option<WheelAssembly> {
    let file = |key: &str| data(&parameters.iter().find(|(k, _)| k == key)?.1);
    let (wheel, tire, suspension) = (file("wheel")?, file("tire")?, file("suspension")?);
    WheelAssembly::from_json(&wheel, &tire, Some(&suspension), data, true)
}

fn wheel_only(_: &[(String, String)]) -> Option<WheelAssembly> {
    let wheel = data("hmmwv/wheel/HMMWV_Wheel.json")?;
    WheelAssembly::from_json(
        &wheel,
        &data("hmmwv/tire/HMMWV_TMeasyTire.json")?,
        None,
        data,
        true,
    )
}

fn rows(kind: f64, case: usize) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .filter(|r: &Vec<f64>| r[0] == kind && r[1] == case as f64)
        .collect()
}

const STEPS: [(usize, usize); 9] = [
    (60, 4),
    (60, 4),
    (60, 6),
    (60, 4),
    (10, 5),
    (1, 1),
    (1, 1),
    (1, 1),
    (10, 5),
];

/// Run a case as the reference does; the visitor gets each frame.
fn run(
    case: usize,
    mut frame: impl FnMut(usize, &WheelRigParser),
) -> Result<WheelRigParser, BuildError> {
    let mut p = parser(if case == 8 { 5 } else { case });
    p.parser_mut().set_output_dir("OUT", |_| true).unwrap();
    assert!(!p.write_output(0, 0.)?);
    assert!(p.rig().is_none());
    if case == 8 {
        assert!(p.register_wheel_assembly("nobody", Box::new(|_| None)));
        assert!(p.register_wheel_assembly("nobody", Box::new(wheel_only)));
    }
    if case != 5 {
        assert!(p.register_wheel_assembly("json_files", Box::new(json_files)));
    }
    p.create_rig(&data)?;
    let (steps, every) = STEPS[case];
    let step = p.rig_step();
    for i in 0..=steps {
        if i % every == 0 {
            let time = p.rig().unwrap().system().time();
            assert!(p.write_output((i / every) as i32, time)?);
            frame(i, &p);
        }
        p.rig_mut().unwrap().advance(step).unwrap();
    }
    Ok(p)
}

/// Tolerances in the order of [NAMES] for cases 0 to 3, at most ten times the measured error of the row above and not below
/// 1e-12. The cases with a suspension repeat the sparse QR solution to the tolerance of the iterative solver; the mesh tire
/// on SCM soil adds the rounding of single precision contact points. The cases 4 and 8 hold the wheel still and use 1e-12.
const TOLERANCES: [[f64; 7]; 4] = [
    // measured 0.0e0, 1.3e-12, 4.6e-7, 5.8e-7, 2.5e-12, 1.6e-13, 4.8e-15
    [1e-12, 1e-11, 4e-6, 5e-6, 2e-11, 1e-12, 1e-12],
    // measured 0.0e0, 6.3e-9, 1.3e-4, 1.1e-5, 2.5e-12, 1.7e-10, 0.0e0
    [1e-12, 5e-8, 1e-3, 1e-4, 2e-11, 1e-9, 1e-12],
    // measured 0.0e0, 1.0e-14, 9.9e-4, 4.8e-5, 2.7e-10, 2.3e-10, 2.7e-5
    [1e-12, 1e-12, 8e-3, 4e-4, 2e-9, 2e-9, 2e-4],
    // measured 0.0e0, 1.8e-10, 3.7e-6, 2.0e-7, 4.5e-13, 7.1e-11, 0.0e0
    [1e-12, 1e-9, 3e-5, 1e-6, 4e-12, 6e-10, 1e-12],
];

/// What each tolerance covers: time and the counts, slips and angles, forces, moments, speeds, positions, and the texts
/// ([text_error]).
const NAMES: [&str; 7] = [
    "exact", "angle", "force", "moment", "speed", "position", "text",
];

fn group(channel: &str) -> usize {
    match channel {
        "measuring" => 0,
        "long_slip" | "slip_angle" | "camber_angle" | "steering_angle" => 1,
        "wheel_force_x" | "wheel_force_y" | "wheel_force_z" | "drawbar_pull" => 2,
        "wheel_moment_x" | "wheel_moment_y" | "wheel_moment_z" | "drive_torque" => 3,
        "wheel_angular_speed" | "carrier_speed" => 4,
        _ => 5,
    }
}

/// The largest error of the numbers of two texts, relative to one plus their size; all other words must be equal. Both
/// writers print six places.
fn text_error(name: &str, here: &str, there: &str) -> f64 {
    let (a, b): (Vec<_>, Vec<_>) = (here.lines().collect(), there.lines().collect());
    assert_eq!(a.len(), b.len(), "{name}: count of lines");
    let mut worst = 0_f64;
    for (n, (a, b)) in a.iter().zip(&b).enumerate() {
        let (x, y): (Vec<_>, Vec<_>) = (a.split(' ').collect(), b.split(' ').collect());
        assert_eq!(x.len(), y.len(), "{name} line {n}: {a:.80} | {b:.80}");
        for (x, y) in x.iter().zip(&y).filter(|(x, y)| x != y) {
            let (Ok(x), Ok(y)) = (x.parse::<f64>(), y.parse::<f64>()) else {
                panic!("{name} line {n}: {x} against {y}");
            };
            assert!((x - y).is_finite(), "{name} line {n}");
            worst = worst.max((x - y).abs() / (1. + y.abs()));
        }
    }
    worst
}

#[test]
fn rig_of_the_file_against_the_compiled_parser() {
    let texts = sections(TEXT);
    let mut used = 0;
    let mut measured = [[0_f64; 7]; 4];
    for case in [0, 1, 2, 3, 4, 8] {
        let reference = rows(1., case);
        let mut seen = 0;
        let mut p = run(case, |i, p| {
            let r = &reference[seen];
            seen += 1;
            assert_eq!(r[2], i as f64);
            let m = p.rig().unwrap();
            let channels = m
                .rig()
                .output_channels(&m.hub().unwrap(), &m.outputs().unwrap());
            assert_eq!(channels.len(), if matches!(case, 1 | 3) { 22 } else { 21 });
            assert!((m.system().time() - r[3]).abs() <= 1e-12);
            for (&(name, _, value), want) in channels.iter().zip(&r[4..]) {
                let (g, error) = (group(name), (value - want).abs());
                if case < 4 {
                    measured[case][g] = measured[case][g].max(error);
                } else {
                    assert!(
                        error <= 1e-12,
                        "case {case} step {i} {name}: {value} {want}"
                    );
                }
            }
        })
        .unwrap();
        assert_eq!(seen, reference.len());

        let s = &rows(0., case)[0];
        let flags = [p.output_enabled(), p.plots_enabled()].map(|b| f64::from(u8::from(b)));
        assert_eq!(flags, [s[2], s[3]], "case {case}");
        assert_eq!(
            [p.rig_step(), p.rig().unwrap().rig().normal_load()],
            [s[6], s[7]]
        );

        let made = p.generate_plots().unwrap();
        let warnings: String = made.warnings.iter().map(|w| format!("{w}\n")).collect();
        assert_eq!(warnings, texts[format!("warnings {case}").as_str()]);
        let mut files: Vec<(String, String)> = Vec::new();
        for run in made.plots {
            let persist = if case == 3 { " -persist" } else { "" };
            assert_eq!(run.command, format!("gnuplot \"{}\"{persist} &", run.file));
            files.push((run.file, run.script));
        }
        if let Some((name, bytes)) = p.parser_mut().output_file().unwrap() {
            files.push((name, String::from_utf8(bytes).unwrap()));
        }
        let prefix = format!("{case}/");
        let expected = texts.keys().filter(|k| k.starts_with(&prefix)).count();
        assert_eq!(files.len(), expected, "case {case}: files");
        for (name, text) in files {
            let key = name.replace("OUT/", &prefix);
            let error = text_error(&key, &text, &texts[key.as_str()]);
            if case < 4 {
                measured[case][6] = measured[case][6].max(error);
            } else {
                assert!(error <= 1e-12, "{key}: {error:e}");
            }
            used += 1;
        }
    }
    assert_eq!(used, 10);
    for (case, m) in measured.iter().enumerate() {
        let list: Vec<_> = m.iter().map(|w| format!("{w:.1e}")).collect();
        println!("case {case}: {}", list.join(", "));
    }
    for (case, (m, t)) in measured.iter().zip(&TOLERANCES).enumerate() {
        for ((m, t), name) in m.iter().zip(t).zip(NAMES) {
            assert!(m <= t, "case {case} {name}: {m:e} above {t:e}");
        }
    }
}

#[test]
fn create_rig_refuses_what_the_compiled_parser_refuses() {
    for (case, message) in [
        (5, "Unregistered custom wheel assembly"),
        (6, "Incompatible tire and terrain"),
        (7, "Incompatible tire and terrain"),
    ] {
        let code = rows(2., case)[0][2];
        assert_eq!(code, if case == 5 { 1. } else { 2. });
        let e = run(case, |_, _| unreachable!()).err().unwrap();
        assert!(e.reason.contains(message), "{e}");
    }
}

#[test]
fn a_refused_call_keeps_the_parser() {
    let mut p = parser(4);
    p.create_rig(&data).unwrap();
    assert!(p.write_output(0, 0.).unwrap());
    let before = p.rig().unwrap().hub();
    // A missing file, a file that is no tire, a time that is not finite.
    assert!(p.create_rig(&|_| None).is_err());
    let wrong = |name: &str| {
        data(if name.contains("TMeasy") {
            "hmmwv/wheel/HMMWV_Wheel.json"
        } else {
            name
        })
    };
    assert!(p.create_rig(&wrong).is_err());
    for time in [f64::NAN, f64::INFINITY] {
        assert!(p.write_output(1, time).is_err());
    }
    assert_eq!(p.rig().unwrap().hub(), before);
    // Numbers that the rig does not take.
    for change in [
        |d: &mut WheelRigDescription| d.normal_load = f64::NAN,
        |d: &mut WheelRigDescription| d.camber_angle = 2.,
        |d: &mut WheelRigDescription| d.patch.length = f64::INFINITY,
        |d: &mut WheelRigDescription| d.patch.width = -1.,
        |d: &mut WheelRigDescription| d.test.time_delay = f64::NAN,
        |d: &mut WheelRigDescription| d.test.drop_speed = f64::NAN,
        |d: &mut WheelRigDescription| d.test.long_slip = Some((f64::NAN, 1.)),
    ] {
        let kept = p.description.clone();
        change(&mut p.description);
        assert!(p.create_rig(&data).is_err());
        p.description = kept;
        assert_eq!(p.rig().unwrap().hub(), before);
    }
    // The 3 x 1 x 0.24 m bed in wheel_rig_granular.yaml exceeds the 4096-particle limit.
    p.description.terrain = chrono_rs::mbs_yaml::vehicle::TerrainType::Granular;
    p.description.tire_json = "vehicle/hmmwv/tire/HMMWV_RigidTire.json".into();
    p.description.patch.length = 3.;
    p.description.patch.width = 1.;
    p.description.patch.depth = 0.24;
    let e = p.create_rig(&data).err().unwrap();
    assert!(e.reason.contains("4096 particles"), "{e}");
    assert_eq!(p.rig().unwrap().hub(), before);
    // The recorded frame is still there: SUSPEND never measures.
    assert_eq!(p.generate_plots().unwrap().warnings.len(), 1);
}

#[test]
fn factories_and_recorded_frames_have_limits() {
    let mut p = parser(4);
    for i in 0..MAX_FACTORIES {
        assert!(p.register_wheel_assembly(&format!("f{i}"), Box::new(|_| None)));
    }
    assert!(!p.register_wheel_assembly("one more", Box::new(|_| None)));
    assert!(p.register_wheel_assembly("f0", Box::new(wheel_only)));
    // A factory without a result is refused.
    p.description.custom = true;
    p.description.assembly = "f1".into();
    assert!(p.create_rig(&data).is_err());
    p.description.assembly = "f0".into();
    p.create_rig(&data).unwrap();
    for i in 0..MAX_PLOT_FRAMES {
        assert!(p.write_output(i as i32, 0.).unwrap());
    }
    assert!(p.write_output(0, 0.).is_err());
    p.description.plot_measuring_only = false;
    assert_eq!(p.generate_plots().unwrap().plots.len(), 1);
    // A directory that a script cannot name.
    p.parser_mut().set_output_dir("a$b", |_| true).unwrap();
    assert!(p.generate_plots().is_err());
}

/// Each soil parameter of the file changes the force on a wheel that slips on SCM soil.
#[test]
fn soil_parameters_reach_the_terrain() {
    use chrono_rs::mbs_yaml::utils::FunctionSpec;
    use chrono_rs::mbs_yaml::vehicle::{RigFunction, ScmTerrain};
    let force = |edit: &dyn Fn(&mut ScmTerrain)| {
        let mut p = parser(2);
        edit(&mut p.description.scm);
        // A constant slip of the file starts at 1 s: give the speeds instead.
        let speed = |v: f64| {
            Some(RigFunction {
                function: FunctionSpec::Constant(v),
                scaled: false,
            })
        };
        let test = &mut p.description.test;
        (test.long_slip, test.long_speed, test.ang_speed) = (None, speed(1.5), speed(5.));
        p.create_rig(&data).unwrap();
        // The wheel drops for some 20 steps; then it slips.
        for _ in 0..50 {
            let step = p.rig_step();
            p.rig_mut().unwrap().advance(step).unwrap();
        }
        let m = p.rig().unwrap();
        let all = m
            .rig()
            .output_channels(&m.hub().unwrap(), &m.outputs().unwrap());
        let at = |name: &str| all.iter().find(|c| c.0 == name).unwrap().2;
        ["wheel_force_x", "wheel_force_z", "drive_torque"].map(at)
    };
    let base = force(&|_| {});
    println!("{base:?}");
    type Edit = fn(&mut ScmTerrain);
    let edits: [(&str, Edit); 6] = [
        ("Bekker_Kphi", |s| s.bekker_kphi *= 1.2),
        ("Bekker_Kc", |s| s.bekker_kc += 1e5),
        ("Bekker_n", |s| s.bekker_n *= 1.1),
        ("Mohr_cohesion", |s| s.mohr_cohesion *= 1.2),
        ("Mohr_friction", |s| s.mohr_friction *= 0.8),
        ("Janosi_shear", |s| s.janosi_shear *= 1.2),
    ];
    for (name, edit) in edits {
        let changed = force(&edit);
        let d = (0..3)
            .map(|i| (changed[i] - base[i]).abs())
            .fold(0., f64::max);
        println!("{name}: {d:e}");
        assert!(d > 1e-3, "{name}: {d:e}");
    }
}

#[test]
fn granular_yaml_with_a_rigid_tire() {
    let mut scenes = sections(SCENES);
    let wrapper = scenes["7.yaml"].replace("rig_wheel.yaml", "rig_mesh.yaml");
    scenes.insert(
        "terrain_granular.yaml",
        "chrono-version: 11.0
type: GRANULAR
patch:
  length: 1.6
  width: 0.35
  depth: 0.1
granular:
  radius: 0.05
"
        .into(),
    );
    let smc = scenes["solver_smc.yaml"].clone();
    let nsc = scenes["solver_nsc.yaml"].replace("SPARSE_QR", "PSOR");
    for solver in [smc, nsc] {
        scenes.insert("solver_smc.yaml", solver);
        let mut p = load(&wrapper, &scenes);
        let m = p.create_rig(&data).unwrap();
        let patch = m.granular_patch().unwrap();
        assert_eq!(patch.particle_count(), 57);
        assert!((patch.patch_bottom() - (m.rig().terrain_location().0 - 0.2)).abs() < 1e-14);
        p.rig_mut().unwrap().advance(1e-4).unwrap();
        assert!(p.rig().unwrap().granular_patch().unwrap().patch_moved());
    }
}

// Maximum component changes in the C++ host run for ±1 and ±2 ulps of the
// wheel offset, rounded up at each sampled step (N, N m). Reproduce with
// wheel-rig-crm.sh BUILD OUT --sensitivity. The Wasm test reads this table.
const CRM_LOAD_BOUNDS: [[f64; 2]; 3] = [
    [2.5e-5, 8e-6],   // 56
    [1.2e-4, 3.2e-5], // 57
    [1.1e-3, 1.3e-4], // 60
];

#[test]
fn crm_steps_a_rigid_mesh_spindle() {
    let mut scenes = sections(SCENES);
    for name in [
        "terrain_crm.yaml",
        "terrain_crm_model.yaml",
        "terrain_crm_solver.yaml",
    ] {
        let file = data(&format!("yaml/vehicle/wheel_rig/{name}"))
            .unwrap()
            .replace("[10, 1, 0.2]", "[1.6, 0.4, 0.2]")
            .replace("initial_spacing: 0.02", "initial_spacing: 0.1");
        scenes.insert(name, file);
    }
    let wrapper = scenes["7.yaml"]
        .replace("terrain_granular.yaml", "terrain_crm.yaml")
        .replace(
            "mode: SUSPEND",
            "mode: TEST\n  settling_time: 0\n  drop_speed: 2.0",
        );
    assert!(load(&wrapper, &scenes).create_rig(&data).is_err());
    let wrapper = wrapper.replace("rig_wheel.yaml", "rig_mesh.yaml");
    // An explicit box takes full side lengths. AUTO follows the physical
    // radius and width. The spindle stays coupled to the shaft speed drive.
    for (domain, expected) in [
        ("AUTO", [2.5 * 0.4699, 1.25 * 0.254, 2.5 * 0.4699]),
        ("BOX\n      size: [1.6, 0.5, 1]", [0.8, 0.25, 0.5]),
    ] {
        let trial = wrapper.replace(
            "settling_time: 0",
            "settling_time: 0.01\n  angular_speed:\n    type: CONSTANT\n    value: 4",
        );
        let trial =
            format!("{trial}\ncoupling:\n  crm:\n    active_domain:\n      type: {domain}\n");
        let mut p = load(&trial, &scenes);
        let rig = p.create_rig(&data).unwrap();
        let patch = rig.crm_patch().unwrap();
        assert_eq!(patch.fluid().free_flow_duration(), 0.01);
        let limits = patch.fluid().active_boxes()[0].bounds;
        assert_eq!(limits.min, -limits.max);
        assert_eq!([limits.max.x, limits.max.y, limits.max.z], expected);
        let m = p.rig_mut().unwrap();
        m.advance(0.0015).unwrap();
        assert!((m.system().time() - 0.0015).abs() < 1e-14);
        assert!((m.crm_patch().unwrap().fluid().time() - 0.0015).abs() < 1e-14);
    }
    let mut parser = load(&wrapper, &scenes);
    // The direct constructor uses the multibody step when the CRM step is
    // zero and computes initial pressure from the installed patch surface.
    {
        use chrono_rs::{
            physics::System,
            wheel::{TerrainPatchSize, WheelRigMode, WheelRigModel, WheelRigTerrain, WheelTestRig},
        };
        let assembly = WheelAssembly::from_json(
            &data("vehicle/hmmwv/wheel/HMMWV_Wheel.json").unwrap(),
            &data("vehicle/hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json").unwrap(),
            None,
            data,
            true,
        )
        .unwrap();
        let mut rig = WheelTestRig::new(true);
        rig.normal_load = 3500.;
        rig.step_size = 1e-3;
        assert!(rig.set_terrain(
            WheelRigTerrain::Crm,
            TerrainPatchSize {
                length: 1.6,
                width: 0.4,
                depth: 0.2
            }
        ));
        let mut patch = parser.description.crm.clone().unwrap();
        patch.depth_based_pressure = true;
        patch.step = 0.;
        let model = WheelRigModel::new_crm(
            System::default(),
            rig,
            &assembly,
            &patch,
            WheelRigMode::Suspend,
            0.,
        )
        .unwrap();
        let fsi = model.crm_patch().unwrap();
        assert_eq!(fsi.step_sizes(), (1e-3, 1e-3));
        let state = fsi.fluid().state();
        let height = model.rig().terrain_location().0;
        for i in 0..fsi.fluid().num_fluid() {
            let pressure = patch.soil.density * 9.8 * (height - state.position[i].z);
            assert!((state.rho_pres_mu[i][1] - pressure).abs() < 1e-9);
        }
    }
    let rig = parser.create_rig(&data).unwrap();
    let patch = rig.crm_patch().unwrap();
    assert_eq!(patch.step_sizes(), (2e-4, 1e-3));
    assert_eq!(patch.fluid().num_fluid(), 17 * 5 * 3);
    assert!(patch.fluid().num_body_markers(0).unwrap() > 0);
    let rig = parser.rig_mut().unwrap();
    let mut reference = include_str!("wheel-rig-crm.csv").lines();
    for step in 0..=60 {
        if step != 0 {
            rig.advance(1e-3).unwrap();
        }
        let hub = rig.hub().unwrap();
        let (height, offset) = rig.rig().terrain_location();
        let patch = rig.crm_patch().unwrap();
        let fluid = patch.fluid();
        let bounds = rig.terrain_sph_bounds().unwrap();
        assert!((patch.time() - rig.system().time()).abs() < 1e-14);
        assert!((fluid.time() - patch.time()).abs() < 1e-14);
        let force = rig.tire_force();
        let wheel = rig.report_wheel_force();
        let mut values = vec![
            step as f64,
            rig.system().time(),
            height,
            offset,
            bounds.min.x,
            bounds.min.y,
            bounds.min.z,
            bounds.max.x,
            bounds.max.y,
            bounds.max.z,
            fluid.num_fluid() as f64,
            fluid.num_wall() as f64,
            fluid.num_body_markers(0).unwrap() as f64,
            hub.pos.z,
            hub.lin_vel.z,
        ];
        for v in [force.force, force.moment, wheel.force, wheel.moment] {
            values.extend([v.x, v.y, v.z]);
        }
        if step < 56 {
            assert_eq!(&values[15..21], &[0.; 6]);
        } else {
            assert!(force.force.x < 0. && force.force.z > 0.);
        }
        assert_eq!(&values[21..], &[0.; 6]);
        if matches!(step, 0 | 1 | 2 | 5 | 10 | 55 | 56 | 57 | 60) {
            let expected: Vec<f64> = reference
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(expected.len(), 27);
            for (j, (v, want)) in values.into_iter().zip(expected).enumerate() {
                let bound = match j {
                    0 | 10..=12 | 21..=26 => 0.,
                    15..=20 if step < 56 => 0.,
                    15..=20 => {
                        let k = [56, 57, 60].iter().position(|&i| i == step).unwrap();
                        CRM_LOAD_BOUNDS[k][usize::from(j >= 18)]
                    }
                    _ => 1e-11,
                };
                assert!(
                    (v - want).abs() <= bound,
                    "step {step} field {j}: {v} vs {want}"
                );
            }
        }
    }
    assert!(reference.next().is_none());
    let time = rig.system().time();
    assert!(rig.advance(5.).is_none());
    assert_eq!(rig.system().time(), time);
    assert_eq!(rig.crm_patch().unwrap().time(), time);
}
