//! The parsers of fluid files and FSI wrappers (`mbs_yaml::fluid`) against the calls that the real ChParserSphYAML,
//! ChParserTdpfYAML and ChParserFsiYAML make on stand-in Chrono::FSI headers (rust/tests/parser-fsi-yaml.csv, made by
//! src/tests/rust/parser-fsi-yaml.sh). For coupled potential flow, parser-fsi-sea.csv comes from the real
//! ChParserFsiYAML and SEA-Stack solving both the fluid and the multibody system (parser-fsi-sea.sh).
//!
//! Tolerances, declared before the comparison: text, flags, counts, frames and output lines are equal; numbers are equal to
//! 1e-15 relative (absolute below one), as in parser_fluid_yaml.rs. The state of a marker is linear in its height, and is
//! compared to 1e-12 of the first recorded particle with the line through two of them. The rate of the wave maker is a difference quotient
//! over 4e-6 s in both programs, in which the rounding of the value gives 1e-10: 1e-9.
use chrono_rs::functions::{Interpolator, ScalarFunction};
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::fluid::{CoupledSystem, FluidParser, FluidRef, FluidSystem, FsiParser};
use chrono_rs::mbs_yaml::fsi::{FluidModel, FluidType};
use chrono_rs::mbs_yaml::sph::{GeometryType, ReadOptions, SphDescription};
use chrono_rs::mbs_yaml::utils::Rows;
use chrono_rs::sph::problem::Problem;
use std::collections::BTreeMap;

const CSV: &str = include_str!("parser-fsi-yaml.csv");
const SCENES: &str = include_str!("parser-fsi-scenes.txt");
const TOLERANCE: f64 = 1e-15;
const COMPILED: ReadOptions = ReadOptions {
    compiled_quirks: true,
};
const DOCUMENTED: ReadOptions = ReadOptions {
    compiled_quirks: false,
};
/// The times of the calls of Output.
const TIMES: [f64; 13] = [
    0., 0., 0.02, 0.04, 0.05, 0.1, 0.35, 0.35, 0.36, 0.2, 1., 1., 1.,
];

type Args = BTreeMap<String, String>;

fn root() -> String {
    concat!(env!("CARGO_MANIFEST_DIR"), "/..").to_owned()
}

fn scene(name: &str) -> Option<String> {
    let start = SCENES.find(&format!("=== {name}\n"))? + name.len() + 5;
    let end = SCENES[start..].find("\n=== ").map(|e| start + e + 1);
    Some(SCENES[start..end.unwrap_or(SCENES.len())].to_owned())
}

fn file(label: &str) -> Option<String> {
    match label.strip_prefix("scenes/") {
        Some(name) => scene(name),
        None => std::fs::read_to_string(format!("{}/{label}", root())).ok(),
    }
}

fn folder(label: &str) -> &str {
    label.rsplit_once('/').unwrap().0
}

fn reader(label: &str) -> impl Fn(&str) -> Option<String> + '_ {
    move |name| file(&format!("{}/{name}", folder(label)))
}

fn wrapper(label: &str, options: ReadOptions) -> Result<FsiParser, String> {
    let text = file(label).unwrap();
    FsiParser::load(&text, &reader(label), folder(label), &|_| true, options)
        .map_err(|e| e.to_string())
}

fn fluid(label: &str, options: ReadOptions) -> Result<FluidParser, String> {
    let text = file(label).ok_or("no such file")?;
    FluidParser::load(label, &text, &reader(label), options).map_err(|e| e.to_string())
}

/// The hydrodynamic data of the scenes: the sphere of 0.12 m of the shipped decay test.
fn sphere(name: &str) -> Option<Vec<u8>> {
    let file = match name {
        "sphere.h5" => "fsi-tdpf/sphere_0.12/sphere.h5",
        name => name,
    };
    std::fs::read(format!("{}/data/{file}", root())).ok()
}

/// The rows of one file.
fn reference(label: &str) -> Vec<(&'static str, &'static str)> {
    CSV.lines()
        .filter_map(|l| {
            let (name, rest) = l.split_once(',')?;
            (name == label).then(|| rest.split_once(',').unwrap())
        })
        .collect()
}

fn labels() -> Vec<&'static str> {
    let mut all: Vec<_> = CSV.lines().map(|l| l.split(',').next().unwrap()).collect();
    all.dedup();
    all.sort_unstable();
    all.dedup();
    all
}

/// The recorded calls in their order.
fn record(rows: &[(&str, &str)]) -> Vec<(String, Args)> {
    let mut calls: Vec<(String, Args)> = Vec::new();
    for (path, value) in rows {
        let Some(path) = path.strip_prefix("calls.") else {
            continue;
        };
        if path == "error" {
            continue;
        }
        let (number, path) = path.split_once('.').unwrap();
        let (name, arg) = path.split_once('.').unwrap_or((path, ""));
        if arg.is_empty() {
            assert_eq!(number.parse::<usize>().unwrap(), calls.len());
            calls.push((name.to_owned(), Args::new()));
        } else {
            let (last, args) = calls.last_mut().unwrap();
            assert_eq!(last, name);
            args.insert(arg.to_owned(), (*value).to_owned());
        }
    }
    calls
}

/// The rows below `from`, with `to` for it.
fn below(rows: &Rows, from: &str, to: &str) -> Args {
    let rest = |p: &str, v: &str| Some((format!("{to}{}", p.strip_prefix(from)?), v.to_owned()));
    rows.0.iter().filter_map(|(p, v)| rest(p, v)).collect()
}

fn args(f: impl FnOnce(&mut Rows)) -> Args {
    let mut rows = Rows::default();
    f(&mut rows);
    rows.0.into_iter().collect()
}

fn call(name: &str, args: Args) -> (String, Args) {
    (name.to_owned(), args)
}

/// The calls of CreateFsiProblemSPH before Initialize.
fn sph_calls(d: &SphDescription) -> Vec<(String, Args)> {
    let mut rows = Rows::default();
    d.rows(&mut rows, "sph");
    let has = |key: &str| {
        rows.0
            .iter()
            .any(|(p, v)| *p == format!("sph.{key}") && v == "1")
    };
    let get = |from: &str, to: &str| below(&rows, &format!("sph.{from}"), to);
    let mut calls = vec![
        call(
            match (&d.wave_tank, d.geometry_type) {
                (Some(_), _) => "ChFsiProblemWavetank",
                (None, GeometryType::Cartesian) => "ChFsiProblemCartesian",
                (None, GeometryType::Cylindrical) => "ChFsiProblemCylindrical",
            },
            args(|o| o.num("initial_spacing", d.sph.initial_spacing)),
        ),
        call("SetVerbose", args(|o| o.flag("verbose", false))),
        call(
            "SetGravitationalAcceleration",
            args(|o| o.vec3("gravity", d.gravity)),
        ),
        call("SetStepSizeCFD", args(|o| o.num("step", d.time_step))),
        call("SetSPHParameters", get("sph.", "sph.")),
        match d.physics_problem.name() {
            "CFD" => call("SetCfdSPH", get("fluid.", "fluid.")),
            _ => call("SetCrmSPH", get("soil.", "soil.")),
        },
    ];
    if d.depth_based_pressure || d.initial_velocity.is_some() {
        calls.push(call("RegisterParticlePropertiesCallback", Args::new()));
    }
    if let Some(tank) = &d.wave_tank {
        if let Some(points) = &tank.profile {
            let points = points.iter().map(|p| (p[0], p[1])).collect();
            let bed = Interpolator::new(points, false).unwrap();
            let mut a = get("wavetank.end_wall", "wavetank.end_wall");
            a.extend(args(|o| {
                for i in 0..6 {
                    let height = bed.get_val(-1. + 1.7 * f64::from(i));
                    o.num(&format!("height.{i}"), height);
                }
            }));
            calls.push(call("SetProfile", a));
        }
        // The law of the motor that the port gives the wave maker.
        let (mut problem, _) = Problem::from_description(d).unwrap();
        let mut system = chrono_rs::physics::System::new(Vec3::ZERO);
        let mut ground = chrono_rs::physics::Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        let ground = system.add_body(ground);
        let law = |t: f64, law: &dyn ScalarFunction| (law.value(t), law.first(t));
        let mut a = Args::new();
        for key in ["type", "origin", "dimensions", "depth"] {
            a.extend(get(&format!("wavetank.{key}"), &format!("wavetank.{key}")));
        }
        let (_, motor) = problem
            .add_wavemaker(&mut system, ground, &mut Vec::new())
            .unwrap()
            .unwrap();
        a.extend(args(|o| {
            for i in 0..6 {
                let (value, rate) = law(0.35 * f64::from(i), &*motor.law);
                o.num(&format!("actuation.{i}"), value);
                o.num(&format!("actuation_rate.{i}"), rate);
            }
        }));
        calls.push(call("ConstructWaveTank", a));
        return calls;
    }
    if has("has_fluid_domain") {
        calls.push(call("Construct", get("fluid_domain.", "domain.")));
    }
    if has("has_container") {
        let name = match d.geometry_type {
            GeometryType::Cartesian => "AddBoxContainer",
            GeometryType::Cylindrical => "AddCylindricalContainer",
        };
        calls.push(call(name, get("container.", "domain.")));
    }
    if has("has_computational_domain") {
        let domain = get("computational_domain.", "domain.");
        calls.push(call("SetComputationalDomain", domain));
    }
    calls
}

/// Initialize, with the state of three particles under the gravity of the fluid system.
fn initialize(d: &SphDescription, gravity: Vec3) -> (String, Args) {
    let (_, mut props) = Problem::from_description(d).unwrap();
    props.gravity = gravity;
    call(
        "Initialize",
        args(|o| {
            for (i, z) in [-0.5, 0.25, 30.].into_iter().enumerate() {
                let s = props.state(Vec3::new(0.1, -0.2, z)).unwrap();
                let p = format!("particle.{i}");
                o.num(&format!("{p}.p0"), s.pressure);
                o.num(&format!("{p}.rho0"), s.density);
                o.num(&format!("{p}.mu0"), s.viscosity);
                o.vec3(&format!("{p}.v0"), s.velocity);
                let tau = Vec3::new(s.tau_diag, s.tau_diag, s.tau_diag);
                o.vec3(&format!("{p}.tau_diag"), tau);
                o.vec3(&format!("{p}.tau_offdiag"), Vec3::ZERO);
                let consolidation = s.consolidation_pressure;
                o.num(&format!("{p}.consolidation_pressure"), consolidation);
            }
        }),
    )
}

/// The calls of CreateFsiSystemTDPF before Initialize.
fn tdpf_calls(d: &chrono_rs::mbs_yaml::tdpf::TdpfDescription) -> Vec<(String, Args)> {
    let mut rows = Rows::default();
    d.rows(&mut rows, "tdpf");
    let get = |key: &str| below(&rows, &format!("tdpf.{key}"), key);
    let mut kernel = get("radiation.");
    for key in ["method", "truncation_time"] {
        kernel.remove(&format!("radiation.{key}")).unwrap();
    }
    let state_space = |p: &String| {
        [
            "max_order",
            "r2_threshold",
            "max_hankel_size",
            "r2_num_samples",
        ]
        .iter()
        .any(|k| p.ends_with(k))
    };
    let space = kernel.extract_if(.., |p, _| state_space(p)).collect();
    let mut calls = vec![
        call("SetHydroFilename", get("h5_file")),
        call("SetHydroReferencePoints", get("h5_reference_points.")),
        call(
            "ChFsiFluidSystem::SetGravitationalAcceleration",
            get("gravity."),
        ),
        call("SetSeaState", get("sea_state.")),
    ];
    if d.ramp_duration > 0. {
        calls.push(call("SetRampDuration", get("ramp_duration")));
    }
    calls.push(call("SetRadiationMethod", get("radiation.method")));
    calls.push(call("SetRadiationKernelProcessing", kernel));
    calls.push(call("SetStateSpaceOptions", space));
    calls.push(call("SetExcitationMethod", get("excitation.method")));
    let interpolation = get("excitation.interpolation");
    calls.push(call("SetExcitationInterpolation", interpolation));
    if d.radiation.truncation_time > 0. {
        let time = get("radiation.truncation_time");
        calls.push(call("SetRadiationTruncationTime", time));
    }
    if d.excitation_truncation_time > 0. {
        let time = get("excitation.truncation_time");
        calls.push(call("SetExcitationTruncationTime", time));
    }
    if !d.diagnostics_output_dir.is_empty() {
        let dir = get("diagnostics_output_dir");
        calls.push(call("SetDiagnosticsOutputDir", dir));
    }
    let made = args(|o| {
        o.flag("has_multibody_system", false);
        o.flag("has_fluid_system", true);
    });
    let verbose = args(|o| o.flag("verbose", false));
    calls.push(call("ChFsiSystemTDPF", made));
    calls.push(call("ChFsiSystem::SetVerbose", verbose));
    calls.push(call(
        "ChFsiSystem::SetStepSizeCFD",
        args(|o| o.num("step", 1.)),
    ));
    calls
}

/// The calls of CreateFsiSystem.
fn wrapper_calls(p: &FsiParser) -> Vec<(String, Args)> {
    let d = p.description();
    let rows = d.rows();
    let gravity = || args(|o| o.vec3("gravity", d.gravity));
    let sph = p.cfd_parser().kind() == FluidType::Sph;
    let on = |name: &str| {
        if sph {
            name.to_owned()
        } else {
            format!("ChFsiSystem::{name}")
        }
    };
    let mut calls = match &d.fluid_model {
        FluidModel::Sph(f) => sph_calls(f),
        FluidModel::Tdpf(f) => tdpf_calls(f),
    };
    if !sph && (!d.meshes.is_empty() || d.frame_acceleration.is_some()) {
        return calls;
    }
    let depth = d.fluid_model.clone();
    if matches!(depth, FluidModel::Sph(f) if f.depth_based_pressure && f.zero_height.is_none()) {
        calls.truncate(6);
        return calls;
    }
    calls.push(call(
        if sph {
            "SetGravitationalAcceleration"
        } else {
            "ChFsiFluidSystem::SetGravitationalAcceleration"
        },
        gravity(),
    ));
    let mut attach = gravity();
    attach.extend(args(|o| o.num("bodies", d.mbs.bodies.len() as f64)));
    calls.push(call(&on("AttachMultibodySystem"), attach));
    for (i, (name, _)) in d.bodies.iter().enumerate() {
        let Some((_, body)) = d.mbs.bodies.iter().find(|b| b.0 == *name) else {
            continue;
        };
        let geometry = format!("fsi.bodies[{i}].geometry");
        let mut a = below(&rows, &geometry, "geometry");
        a.extend(args(|o| {
            o.text("name", name);
            o.vec3("pos", body.pos);
            o.flag("check_embedded", true);
        }));
        calls.push(call(&on("AddRigidBody"), a));
    }
    if !d.meshes.is_empty() {
        let mode = args(|o| o.text("mode", d.node_directions.name()));
        calls.push(call("UseNodeDirections", mode));
    }
    for m in &d.meshes {
        for (name, pattern) in [
            ("SetBcePattern1D", &m.bce_pattern_1d),
            ("SetBcePattern2D", &m.bce_pattern_2d),
        ] {
            let set = args(|o| {
                o.text("pattern", pattern);
                o.flag("remove_center", m.remove_center);
            });
            calls.push(call(name, set));
        }
        let beams = d.mbs.fea_beams.iter().filter(|b| b.0 == m.name);
        for (name, beam) in beams {
            let mesh = args(|o| {
                o.text("name", name);
                o.num("nodes", f64::from(beam.num_elements + 1));
                o.flag("check_embedded", m.check_embedded);
            });
            calls.push(call("AddFeaMesh", mesh));
        }
    }
    calls.push(match &d.fluid_model {
        FluidModel::Sph(f) => initialize(f, d.gravity),
        FluidModel::Tdpf(_) => call("ChFsiSystem::Initialize", Args::new()),
    });
    if d.frame_acceleration.is_some() {
        let frame = below(&rows, "fsi.sim.frame_acceleration.", "");
        calls.push(call("ChFsiSystem::SetFrameAcceleration", frame));
    }
    calls
}

fn error(a: &str, b: &str) -> f64 {
    match (a.parse::<f64>(), b.parse::<f64>()) {
        _ if a == b => 0.,
        (Ok(x), Ok(y)) if x == y => 0.,
        (Ok(x), Ok(y)) => (x - y).abs() / x.abs().max(y.abs()).max(1.),
        _ => f64::INFINITY,
    }
}

/// The largest error of a value and of a rate of the wave maker.
fn compare(
    label: &str,
    port: &[(String, Args)],
    cpp: &[(String, Args)],
) -> Result<[f64; 2], String> {
    let names = |c: &[(String, Args)]| c.iter().map(|c| c.0.clone()).collect::<Vec<_>>();
    if names(port) != names(cpp) {
        return Err(format!(
            "{label}: {:?}, expected {:?}",
            names(port),
            names(cpp)
        ));
    }
    let mut worst = [0f64; 2];
    for (p, c) in port.iter().zip(cpp) {
        if !p.1.keys().eq(c.1.keys()) {
            let (a, b): (Vec<_>, Vec<_>) = (p.1.keys().collect(), c.1.keys().collect());
            return Err(format!("{label} {}: {a:?}, expected {b:?}", p.0));
        }
        for ((key, value), expected) in p.1.iter().zip(c.1.values()) {
            // The compiled parser gives the name below the folder of its file handler.
            let same = key == "h5_file" && expected.ends_with(value.as_str()) && !value.is_empty();
            let e = if same { 0. } else { error(value, expected) };
            let rate = usize::from(key.starts_with("actuation_rate"));
            if e.is_nan() || e > [TOLERANCE, 1e-9][rate] {
                return Err(format!(
                    "{label} {}.{key} = {value}, expected {expected}",
                    p.0
                ));
            }
            worst[rate] = worst[rate].max(e);
        }
    }
    Ok(worst)
}

/// The calls that the port makes for a file.
fn port_calls(label: &str) -> Vec<(String, Args)> {
    if file(label).unwrap().contains("type: FSI") {
        return wrapper_calls(&wrapper(label, COMPILED).unwrap());
    }
    match fluid(label, COMPILED).unwrap().model() {
        FluidModel::Sph(d) if d.depth_based_pressure && d.zero_height.is_none() => {
            sph_calls(d)[..6].to_vec()
        }
        FluidModel::Sph(d) => {
            let mut calls = sph_calls(d);
            calls.push(initialize(d, d.gravity));
            calls
        }
        FluidModel::Tdpf(d) => {
            let mut calls = tdpf_calls(d);
            calls.push(call("ChFsiSystem::Initialize", Args::new()));
            calls
        }
    }
}

#[test]
fn parsers_make_the_recorded_calls() {
    let (mut worst, mut files, mut values) = ([0f64; 2], 0, 0);
    for label in labels() {
        let rows = reference(label);
        let cpp = record(&rows);
        if cpp.is_empty() {
            continue;
        }
        let e = compare(label, &port_calls(label), &cpp).unwrap();
        worst = [worst[0].max(e[0]), worst[1].max(e[1])];
        files += 1;
        values += cpp.iter().map(|c| c.1.len()).sum::<usize>();
        // The getters of the compiled parsers give the objects of these calls.
        let mut get = rows.iter().filter(|r| r.0.starts_with("get."));
        assert!(get.all(|r| r.1 == "1"), "{label}");
    }
    println!("{files} files, {values} arguments, largest error {worst:?}");
    assert_eq!(files, 45);
    assert!(values > 2500);
    // The comparison sees a changed argument, a missing call and another order.
    let label = "scenes/both.yaml";
    let (port, cpp) = (port_calls(label), record(&reference(label)));
    let mut other = port.clone();
    let depth = other[7].1.get_mut("domain.dimensions.z").unwrap();
    *depth = "0.4000000000000012".into();
    assert!(compare(label, &other, &cpp).is_err());
    other = port.clone();
    other.swap(2, 3);
    assert!(compare(label, &other, &cpp).is_err());
    assert!(compare(label, &port[1..], &cpp).is_err());
}

/// The SPH parameters and the soil that a configuration of the fluid step holds, under the names of the recorded calls.
fn configured(c: &chrono_rs::sph::run::Config, d: &SphDescription) -> Args {
    use chrono_rs::mbs_yaml::sph::IntegrationScheme;
    use chrono_rs::sph::run::Integrator;
    let mut p = d.sph;
    p.integration_scheme = match c.integrator {
        Integrator::Euler => IntegrationScheme::Euler,
        Integrator::Rk2 => IntegrationScheme::Rk2,
        Integrator::Symplectic => IntegrationScheme::Symplectic,
        Integrator::Implicit(i) => {
            p.shifting_beta_implicit = i.shifting_beta;
            p.shifting_xsph_eps = i.xsph_eps;
            p.use_density_based_projection = i.density_projection;
            IntegrationScheme::ImplicitSph
        }
    };
    p.eos_type = c.eos;
    p.viscosity_method = c.viscosity;
    p.boundary_method = c.boundary_method;
    p.kernel_type = c.kernel;
    p.shifting_method = c.shifting.map(|s| s.0);
    if let Some((_, [eps, push, pull, a, afsm, afst])) = c.shifting {
        p.shifting_xsph_eps = eps;
        (p.shifting_ppst_push, p.shifting_ppst_pull) = (push, pull);
        p.shifting_diffusion_a = a;
        (p.shifting_diffusion_afsm, p.shifting_diffusion_afst) = (afsm, afst);
    }
    p.initial_spacing = c.d0;
    p.d0_multiplier = c.h / c.d0;
    p.min_distance_coefficient = c.eps_min_dis;
    p.density_reinit_steps = c.density_reinit_steps as i32;
    p.use_consistent_gradient_discretization = c.consistent_gradient;
    p.use_consistent_laplacian_discretization = c.consistent_laplacian;
    p.artificial_viscosity = c.artificial_viscosity;
    p.use_delta_sph = c.use_delta_sph;
    p.delta_sph_coefficient = c.density_delta;
    p.free_surface_threshold = c.free_surface_threshold;
    p.num_proximity_search_steps = c.proximity_search_steps as i32;
    p.use_variable_time_step = c.variable_time_step;
    let mut all = args(|o| {
        if c.problem.name() == "CFD" {
            // ChFsiFluidSystemSPH::SetSPHParameters: the speed of sound is ten times the largest velocity.
            p.max_velocity = c.sound_speed / 10.;
            o.num("fluid.density", c.rho0);
            o.num("fluid.viscosity", c.mu0);
            return;
        }
        let g = &c.granular;
        o.num("soil.density", c.rho0);
        o.num("soil.Young_modulus", g.young_modulus);
        o.num("soil.Poisson_ratio", g.poisson_ratio);
        o.num("soil.mu_I0", g.mu_i0);
        o.num("soil.mu_fric_s", g.mu_fric_s);
        o.num("soil.mu_fric_2", g.mu_fric_2);
        o.num("soil.average_diam", g.average_diameter);
        o.num("soil.cohesion_coeff", g.cohesion);
        o.num("soil.mcc_M", g.mcc_m);
        o.num("soil.mcc_kappa", g.mcc_kappa);
        o.num("soil.mcc_lambda", g.mcc_lambda);
        o.num("soil.mcc_v_lambda", g.mcc_v_lambda);
    });
    all.extend(args(|o| p.rows("sph", o)));
    all
}

/// The configuration of the fluid step and the options of the hydrodynamic model hold the arguments of the recorded calls:
/// the calls above come from the description, this is the way from there to the system.
#[test]
fn the_systems_take_the_recorded_settings() {
    use chrono_rs::mbs_yaml::sph::IntegrationScheme;
    use chrono_rs::sph::crm::Viscosity;
    use chrono_rs::sph::run::Config;
    use chrono_rs::tdpf::hydro::HydroOptions;
    let (mut fluids, mut tdpf) = (0, 0);
    // The values that each setting has in the files, to see that a setting with one value alone cannot hide.
    let mut seen: BTreeMap<String, std::collections::BTreeSet<String>> = BTreeMap::new();
    for label in labels() {
        let cpp = record(&reference(label));
        if cpp.is_empty() {
            continue;
        }
        let model = match file(label).unwrap().contains("type: FSI") {
            true => wrapper(label, COMPILED)
                .unwrap()
                .description()
                .fluid_model
                .clone(),
            false => fluid(label, COMPILED).unwrap().model().clone(),
        };
        let recorded: Args = cpp.iter().flat_map(|c| c.1.clone()).collect();
        match model {
            FluidModel::Sph(d) => {
                let Ok((_, props)) = Problem::from_description(&d) else {
                    continue;
                };
                // The step refuses a Verlet scheme, and the bilateral viscosity in a fluid as the compiled one does: the
                // other settings of such a file are seen with those of the other files.
                let mut taken = d.clone();
                let mut replaced = Vec::new();
                if d.sph.integration_scheme == IntegrationScheme::Verlet {
                    assert!(Config::from_description(&taken, &props).is_err());
                    taken.sph.integration_scheme = IntegrationScheme::Rk2;
                    replaced.push("sph.integration_scheme");
                }
                if d.physics_problem.name() == "CFD"
                    && d.sph.viscosity_method == Viscosity::ArtificialBilateral
                {
                    assert!(Config::from_description(&taken, &props).is_err());
                    taken.sph.viscosity_method = Viscosity::ArtificialUnilateral;
                    replaced.push("sph.viscosity_method");
                }
                let config = Config::from_description(&taken, &props).expect(label);
                for (key, value) in configured(&config, &d) {
                    if replaced.contains(&key.as_str()) {
                        continue;
                    }
                    let expected = &recorded[&key];
                    let e = error(&value, expected);
                    assert!(e < 1e-15, "{label} {key} = {value}, expected {expected}");
                    seen.entry(key).or_default().insert(value);
                }
                // The files give the two consistent operators together: here one alone.
                let gradient = !taken.sph.use_consistent_gradient_discretization;
                taken.sph.use_consistent_gradient_discretization = gradient;
                let one = Config::from_description(&taken, &props).expect(label);
                assert_eq!(one.consistent_gradient, gradient);
                assert_eq!(one.consistent_laplacian, config.consistent_laplacian);
                fluids += 1;
            }
            FluidModel::Tdpf(d) => {
                let o = HydroOptions::from_description(&d);
                let mut taken = d.clone();
                taken.sea_state = o.sea_state;
                taken.radiation = o.radiation;
                taken.excitation_method = o.excitation_method;
                taken.excitation_interpolation = o.excitation_interpolation;
                taken.ramp_duration = o.ramp_duration;
                taken.excitation_truncation_time = o.excitation_truncation_time;
                taken.gravity = o.gravity;
                let calls = tdpf_calls(&taken);
                compare(label, &calls, &cpp[..calls.len()]).unwrap();
                tdpf += 1;
            }
        }
    }
    println!("{fluids} fluid steps, {tdpf} hydrodynamic models");
    assert!(fluids > 0 && tdpf > 0);
    for (key, values) in seen {
        assert!(values.len() > 1, "{key} is {values:?} in every file");
    }
}

#[test]
fn types_of_fluid_files() {
    for label in labels() {
        let rows = reference(label);
        let Some((_, cpp)) = rows.iter().find(|r| r.0 == "type") else {
            continue;
        };
        let text = file(label).unwrap_or_default();
        let kind = chrono_rs::mbs_yaml::fsi::read_fluid_type(label, &text);
        match *cpp {
            "refused" => assert!(kind.is_err(), "{label}"),
            cpp => {
                let kind = kind.unwrap();
                assert_eq!(kind == FluidType::Tdpf, cpp == "1", "{label}");
                if label != "scenes/lower_case.yaml" {
                    // GetType, and GetFluidSystemType of a wrapper with this file.
                    assert_eq!(fluid(label, COMPILED).unwrap().kind(), kind, "{label}");
                }
            }
        }
    }
    for (label, kind) in [("both", FluidType::Sph), ("fluid_only", FluidType::Tdpf)] {
        let p = wrapper(&format!("scenes/{label}.yaml"), DOCUMENTED).unwrap();
        assert_eq!(p.cfd_parser().kind(), kind);
    }
}

/// The particles of a new fluid have the state of the recorded callback.
fn particles_match(fluid: &chrono_rs::sph::run::System, label: &str) -> usize {
    let calls = record(&reference(label));
    let set = &calls.iter().find(|c| c.0 == "Initialize").unwrap().1;
    let at = |i: usize, key: &str| set[&format!("particle.{i}.{key}")].parse::<f64>().unwrap();
    let line = |key: &str, z: f64| {
        let (a, b) = (at(0, key), at(1, key));
        a + (b - a) * (z + 0.5) / 0.75
    };
    let s = fluid.state();
    let mut count = 0;
    for i in 0..s.position.len() {
        let [density, pressure, viscosity, code] = s.rho_pres_mu[i];
        if code != -1. {
            continue;
        }
        let z = s.position[i].z;
        for (value, expected, scale) in [
            (density, line("rho0", z), at(0, "rho0")),
            (pressure, line("p0", z), at(0, "p0")),
            (viscosity, at(0, "mu0"), 1.),
            (s.velocity[i].z, at(0, "v0.z"), 1.),
        ] {
            let e = (value - expected).abs() / scale;
            assert!(e < 1e-12, "{label}: {value} at {z}, expected {expected}");
        }
        count += 1;
    }
    count
}

/// The containers of `AddBoxContainer` and `AddCylindricalContainer` with the size, place and walls of the file.
#[test]
fn containers_of_the_file_are_those_made_by_hand() {
    use chrono_rs::mbs_yaml::sph::Domain;
    use chrono_rs::sph::problem::Grid;
    let description = |label: &str, options| match fluid(label, options).unwrap().model() {
        FluidModel::Sph(d) => d.clone(),
        FluidModel::Tdpf(_) => panic!("an SPH file"),
    };
    let points = |p: &Problem| p.bce_points().collect::<Vec<_>>();
    // A tank without walls in a larger container with one wall.
    let mut d = description("scenes/sph.yaml", DOCUMENTED);
    let Some(Domain::Box(mut fluid)) = d.fluid_domain else {
        panic!("a box of fluid")
    };
    fluid.wall_code = 0;
    d.fluid_domain = Some(Domain::Box(fluid));
    let mut seen = std::collections::BTreeSet::new();
    for wall in 0..6 {
        let mut outer = fluid;
        outer.dimensions = Vec3::new(0.6, 0.7, 0.8);
        outer.origin = Vec3::new(0.05, 0., -0.1);
        outer.wall_code = 1 << wall;
        d.container = Some(Domain::Box(outer));
        let (made, _) = Problem::from_description(&d).unwrap();
        let mut hand = Problem::new(Grid::Cartesian, 0.05, 3).unwrap();
        hand.construct_box(fluid.dimensions, fluid.origin, 0)
            .unwrap();
        hand.add_box_container(outer.dimensions, outer.origin, 1 << wall)
            .unwrap();
        assert_eq!(points(&made), points(&hand), "{wall}");
        assert!(!points(&made).is_empty() && seen.insert(points(&made)));
    }
    let d = description("rust/tests/parser-fluid-sph-cyl2.yaml", DOCUMENTED);
    let (made, _) = Problem::from_description(&d).unwrap();
    let layers = usize::try_from(d.sph.num_bce_layers).unwrap();
    let mut hand = Problem::new(Grid::Cylindrical, d.sph.initial_spacing, layers).unwrap();
    hand.construct_cylinder(0., 0.3, 0.2, Vec3::ZERO, 0)
        .unwrap();
    // CylSide::SIDE_INT, which has no radius here, and CylSide::Z_POS.
    hand.add_cylindrical_container(0., 0.35, 0.6, Vec3::new(0., 0., -0.05), 1 + 8)
        .unwrap();
    assert!(!points(&made).is_empty());
    assert_eq!(points(&made), points(&hand));
    // The compiled parser takes the top wall for a bit of BoxSide (ChParserSphYAML.cpp:1013) and builds none.
    let d = description("rust/tests/parser-fluid-sph-cyl2.yaml", COMPILED);
    let (made, _) = Problem::from_description(&d).unwrap();
    assert!(points(&made).is_empty());
}

#[test]
fn created_systems_have_the_recorded_particles() {
    let none = |_: &str| None;
    let p = fluid("scenes/sph.yaml", DOCUMENTED).unwrap();
    let FluidSystem::Sph(s) = p.create(0, &none).unwrap() else {
        panic!("an SPH file")
    };
    assert!(particles_match(&s, "scenes/sph.yaml") > 300);
    // The gravity of the wrapper, 9 m/s², replaces the 5 m/s² of the fluid file before the particles get their pressure.
    for (label, options) in [
        ("scenes/both.yaml", DOCUMENTED),
        ("data/yaml/fsi/sphere_drop/fsi_sphere_drop.yaml", COMPILED),
    ] {
        let mut p = wrapper(label, options).unwrap();
        let s = p.create_fsi_system(&none).unwrap();
        let FluidRef::Sph(f) = s.fluid_system() else {
            panic!("an SPH fluid")
        };
        assert!(particles_match(f, label) > 300, "{label}");
        let gravity = p.description().gravity;
        assert_eq!(p.multibody_system(s.get()).unwrap().gravity, gravity);
    }
}

/// The coupled SPH system of scenes/both.yaml from calls with numbers in place of the files.
fn small_tank(mass: f64) -> (chrono_rs::fsi::FsiSystem, chrono_rs::physics::System) {
    let sphere = chrono_rs::sph::problem::Shape::Sphere {
        center: Vec3::new(0., 0., 0.01),
        radius: 0.1,
    };
    tank_with(mass, |cube| vec![sphere, cube])
}

/// [small_tank] with the shapes that `shapes` makes of the box of the ball.
fn tank_with(
    mass: f64,
    shapes: impl FnOnce(chrono_rs::sph::problem::Shape) -> Vec<chrono_rs::sph::problem::Shape>,
) -> (chrono_rs::fsi::FsiSystem, chrono_rs::physics::System) {
    use chrono_rs::physics::{Body, System};
    use chrono_rs::sph::boundary::Problem as Physics;
    use chrono_rs::sph::problem::{Grid, ParticleProperties, RigidBody, Shape};
    use chrono_rs::sph::run::{Config, Granular, Integrator};
    let gravity = Vec3::new(0., 0., -9.);
    let mut system = System::new(gravity);
    let half = 15f64.to_radians();
    let mut ball = Body::new(mass, Vec3::new(0.05, 0., 0.3)).unwrap();
    ball.inertia = Vec3::new(0.02, 0.03, 0.04);
    // The last of three angles is about x, as the COM frame of the output of the reference shows.
    ball.orientation = Quat::new(half.cos(), half.sin(), 0., 0.);
    ball.velocity = Vec3::new(0.1, 0., -0.2);
    // (0, 0, 1) rad/s in the axes of the ball.
    ball.angular_velocity = ball.orientation.rotate(Vec3::Z);
    let ball = system.add_body(ball);
    let mut floor = Body::new(1., Vec3::new(0., 0., -5.)).unwrap();
    floor.fixed = true;
    system.add_body(floor);
    let mut problem = Problem::new(Grid::Cartesian, 0.05, 3).unwrap();
    // Walls on both sides of x and y and on the bottom.
    let walls = 1 + 2 + 4 + 8 + 32;
    let sides = Vec3::new(0.4, 0.4, 0.4);
    problem.construct_box(sides, Vec3::ZERO, walls).unwrap();
    let props = ParticleProperties {
        density: 1000.,
        viscosity: 1.,
        sound_speed: 30.,
        gravity,
        zero_height: Some(0.4),
        velocity: None,
        mcc_spacing: None,
        base_pressure: 0.,
    };
    let config = Config {
        problem: Physics::Cfd,
        kernel: chrono_rs::sph::Kernel::CubicSpline,
        d0: 0.05,
        h: 1.1 * 0.05,
        rho0: 1000.,
        mu0: 1.,
        sound_speed: 30.,
        eos: chrono_rs::sph::Eos::Tait,
        base_pressure: 0.,
        viscosity: chrono_rs::sph::crm::Viscosity::ArtificialUnilateral,
        artificial_viscosity: 0.03,
        use_delta_sph: true,
        density_delta: 0.1,
        eps_min_dis: 0.01,
        gravity,
        body_force: Vec3::ZERO,
        free_surface_threshold: 2.4,
        shifting: Some((
            chrono_rs::sph::shifting::Method::Xsph,
            [0.5, 3., 1., 1., 2.9, 2.],
        )),
        // No grain in a fluid: the step does not read these numbers.
        granular: Granular {
            rheology: chrono_rs::sph::crm::Rheology::MuOfI,
            young_modulus: 1e6,
            poisson_ratio: 0.3,
            mu_fric_s: 0.7,
            mu_fric_2: 0.7,
            mu_i0: 0.03,
            average_diameter: 0.005,
            cohesion: 0.,
            mcc_m: 1.,
            mcc_kappa: 0.01,
            mcc_lambda: 0.05,
            mcc_v_lambda: 2.,
        },
        integrator: Integrator::Rk2,
        domain_min: Vec3::ZERO,
        domain_max: Vec3::ZERO,
        periodic: [false; 3],
        density_reinit_steps: 200_000_000,
        proximity_search_steps: 1,
        variable_time_step: false,
        boundary_method: chrono_rs::sph::boundary::Method::Adami,
        consistent_gradient: false,
        consistent_laplacian: false,
    };
    let tilt = 10f64.to_radians();
    let body = RigidBody {
        id: ball,
        shapes: shapes(Shape::Box {
            center: Vec3::new(0.02, 0., 0.),
            rot: Quat::new(tilt.cos(), tilt.sin(), 0., 0.),
            dims: Vec3::new(0.2, 0.1, 0.1),
        }),
        check_embedded: true,
    };
    let made = problem.build_fsi(&mut system, &[body], &props, config, 1e-4);
    (made.unwrap().fsi, system)
}

fn motion(system: &chrono_rs::physics::System) -> Vec<[Vec3; 4]> {
    let of = |b: &chrono_rs::physics::Body| {
        let q = b.orientation;
        let axis = Vec3::new(q.x, q.y, q.z);
        [b.position, axis, b.velocity, b.angular_velocity]
    };
    (0..).map_while(|i| system.body(i).map(of)).collect()
}

/// The ball of scenes/both.yaml after five steps of 1 ms; parser_fsi_yaml.mjs has the same numbers.
const BALL: [f64; 3] = [
    0.0502018434556163,
    -1.802265911534919e-5,
    0.29913356315645184,
];
/// The ball of scenes/fluid_only.yaml after fifty steps of 2 ms; parser_fsi_yaml.mjs has the same numbers.
const FLOAT: [f64; 3] = [
    0.05965014963966597,
    -0.016052903943955463,
    0.15602067393449312,
];

fn near(p: Vec3, expected: [f64; 3]) {
    println!("{p:?}");
    let e = (p - Vec3::new(expected[0], expected[1], expected[2])).norm();
    assert!(e < 1e-13, "{p:?}, expected {expected:?}");
}

#[test]
fn the_sph_wrapper_takes_the_steps_of_a_system_made_by_hand() {
    let mut p = wrapper("scenes/both.yaml", DOCUMENTED).unwrap();
    let mut made = p.create_fsi_system(&|_| None).unwrap();
    let (mut fsi, mut system) = small_tank(3.5);
    // The comparison sees a mass that differs by one part in 1e9.
    let (mut other, mut heavy) = small_tank(3.500_000_003_5);
    for _ in 0..5 {
        made.step(1e-3).unwrap();
        fsi.step(&mut system, 1e-3).unwrap();
        other.step(&mut heavy, 1e-3).unwrap();
        let CoupledSystem::Sph(s) = &made else {
            panic!("an SPH fluid")
        };
        assert_eq!(motion(&s.system), motion(&system));
        assert_eq!(s.fsi.fluid().state(), fsi.fluid().state());
    }
    assert_ne!(motion(&heavy), motion(&system));
    let load = fsi.body_load(0).unwrap().0;
    assert!(load.z > 1., "the ball is in the fluid: {load:?}");
    let ball = p.multibody_system(made.get()).unwrap().body(0).unwrap();
    near(ball.position, BALL);
}

/// A cylinder in place of the sphere of the ball. The particles stand in the order of ChBodyGeometry: boxes, then cylinders.
#[test]
fn a_cylinder_of_the_file_displaces_the_particles_of_one_made_by_hand() {
    let from = "        - type: SPHERE\n          location: [0, 0, 0.01]\n          radius: 0.1\n";
    let to = "        - type: CYLINDER\n          location: [0, 0, 0.01]\n          axis: [0, 0, 1]\n          \
              radius: 0.1\n          length: 0.3\n";
    let mut p = changed("both.yaml", &[("both.yaml", from, to)]).unwrap();
    let CoupledSystem::Sph(made) = p.create_fsi_system(&|_| None).unwrap() else {
        panic!("an SPH fluid")
    };
    let cylinder = |length: f64| chrono_rs::sph::problem::Shape::Cylinder {
        center: Vec3::new(0., 0., 0.01),
        rot: Quat::IDENTITY,
        radius: 0.1,
        length,
    };
    let (fsi, system) = tank_with(3.5, |cube| vec![cube, cylinder(0.3)]);
    assert_eq!(motion(&made.system), motion(&system));
    assert!(made.fsi.fluid().state() == fsi.fluid().state());
    let (longer, _) = tank_with(3.5, |cube| vec![cube, cylinder(0.4)]);
    assert!(longer.fluid().state() != fsi.fluid().state());
}

/// The floating system of scenes/fluid_only.yaml from calls with numbers in place of the files.
fn small_sphere(mass: f64) -> chrono_rs::tdpf::floating::FloatingSystem {
    spinning_sphere(mass, 1.)
}

/// [small_sphere] with another speed about the absolute z axis, in rad/s.
fn spinning_sphere(mass: f64, spin: f64) -> chrono_rs::tdpf::floating::FloatingSystem {
    use chrono_rs::mbs_yaml::tdpf::{Radiation, SeaState};
    use chrono_rs::tdpf::bemio::BemioData;
    use chrono_rs::tdpf::floating::{FloatingBody, FloatingSystem};
    use chrono_rs::tdpf::hydro::{HydroModel, HydroOptions};
    let gravity = Vec3::new(0., 0., -9.8);
    let data = BemioData::read(&sphere("sphere.h5").unwrap(), 1).unwrap();
    let options = HydroOptions {
        sea_state: SeaState {
            kind: "regular".into(),
            amplitude: 0.025,
            omega: 2. * std::f64::consts::PI / 1.5,
            ..SeaState::default()
        },
        radiation: Radiation {
            truncation_time: 2.,
            ..Radiation::default()
        },
        ramp_duration: 0.5,
        gravity,
        ..HydroOptions::default()
    };
    let half = 15f64.to_radians();
    let rotation = Quat::new(half.cos(), half.sin(), 0., 0.);
    let ball = FloatingBody {
        mass,
        inertia: [[0.02, 0., 0.], [0., 0.03, 0.], [0., 0., 0.04]],
        position: Vec3::new(0.05, 0., 0.3),
        rotation,
        velocity: Vec3::new(0.1, 0., -0.2),
        // A body of the multibody system holds the (0, 0, 1) rad/s of the file in absolute axes, which costs one rounding.
        angular_velocity: rotation.conjugate().rotate(rotation.rotate(Vec3::Z * spin)),
    };
    let model = HydroModel::new(&data, 1, &options).unwrap();
    let reference = [Vec3::new(0., 0., 0.25)];
    FloatingSystem::new(model, vec![ball], gravity, &reference).unwrap()
}

#[test]
fn the_tdpf_wrapper_takes_the_steps_of_a_system_made_by_hand() {
    let mut p = wrapper("scenes/fluid_only.yaml", DOCUMENTED).unwrap();
    let mut made = p.create_fsi_system(&sphere).unwrap();
    let mut hand = small_sphere(3.5);
    let mut heavy = small_sphere(3.500_000_003_5);
    for _ in 0..50 {
        made.step(2e-3).unwrap();
        hand.step(2e-3).unwrap();
        heavy.step(2e-3).unwrap();
        let CoupledSystem::Tdpf(s) = &made else {
            panic!("a TDPF fluid")
        };
        assert_eq!(s.system.bodies(), hand.bodies());
        assert_ne!(heavy.bodies(), hand.bodies());
    }
    let ball = p.multibody_system(made.get()).unwrap().body(0).unwrap();
    assert_eq!(ball.position, hand.bodies()[0].position);
    near(ball.position, FLOAT);
    // Free fall from 0.3 m would reach 0.3 - 0.2 t - g t²/2.
    assert!((ball.position.z - (0.3 - 0.02 - 0.049)).abs() > 1e-3);
}

/// The lines of an output file by its blocks, without the identifiers of the bodies, which count the objects of a process.
/// The joints and springs of a wrapper with potential flow against `set_links` with numbers in place of the file.
#[test]
fn links_of_a_floating_body_are_those_of_a_system_made_by_hand() {
    use chrono_rs::tdpf::constraints::{FloatingLink, LockKind};
    const SPIN: f64 = 60.;
    let place = Vec3::new(0.1, 0., 0.3);
    let joint = |kind: &str| {
        format!("  joints:\n    - name: j\n      type: {kind}\n      body1: ball\n      body2: floor\n      location: [0.1, 0, 0.3]\n      axis: [0, 0, 1]\n")
    };
    let lock = |kind| {
        let at = chrono_rs::math::Frame {
            position: place,
            rotation: Quat::IDENTITY,
        };
        FloatingLink::Lock {
            kind,
            body1: Some(0),
            body2: None,
            frame1: at,
            frame2: at,
        }
    };
    let (point1, point2) = (Vec3::new(0.05, 0.1, 0.3), Vec3::new(0.3, 0.1, -0.2));
    let spring = |law: &str| {
        format!("  tsdas:\n    - name: s\n      type: TSDA\n      body1: ball\n      body2: floor\n      point1: [0.05, 0.1, 0.3]\n      point2: [0.3, 0.1, -0.2]\n{law}")
    };
    let made_spring = |stiffness, damping| FloatingLink::Spring {
        body1: Some(0),
        body2: None,
        point1,
        point2,
        stiffness,
        damping,
    };
    let rest = format!("      free_length: {:?}\n", (point2 - point1).norm());
    let k = "      spring_coefficient: 900\n";
    let c = "      damping_coefficient: 40\n";
    let cases = [
        (joint("LOCK"), lock(LockKind::Lock)),
        (joint("REVOLUTE"), lock(LockKind::Revolute)),
        (joint("PRISMATIC"), lock(LockKind::Prismatic)),
        (joint("SPHERICAL"), lock(LockKind::Spherical)),
        (joint("CYLINDRICAL"), lock(LockKind::Cylindrical)),
        (joint("POINT_LINE"), lock(LockKind::PointLine)),
        (joint("POINT_PLANE"), lock(LockKind::PointPlane)),
        (spring(&format!("{rest}{k}")), made_spring(900., 0.)),
        (spring(c), made_spring(0., 40.)),
        (spring(&format!("{rest}{k}{c}")), made_spring(900., 40.)),
    ];
    let spin = ("mbs_model.yaml", "[0, 0, 1]", "[0, 0, 60]");
    for (block, link) in cases {
        let block = format!("{block}  bodies:\n");
        let edits = [("mbs_model.yaml", "  bodies:\n", block.as_str()), spin];
        let mut p = changed("fluid_only.yaml", &edits).unwrap();
        let mut made = p.create_fsi_system(&sphere).unwrap();
        let hand = |recovery: f64| {
            let mut s = spinning_sphere(3.5, SPIN);
            s.set_links(&[link], recovery).unwrap();
            s
        };
        let (mut same, mut free) = (hand(0.6), spinning_sphere(3.5, SPIN));
        let mut others = [hand(0.5), hand(0.7)];
        for _ in 0..20 {
            made.step(5e-2).unwrap();
            for s in others.iter_mut().chain([&mut same, &mut free]) {
                s.step(5e-2).unwrap();
            }
            let CoupledSystem::Tdpf(s) = &made else {
                panic!("a TDPF fluid")
            };
            assert_eq!(s.system.bodies(), same.bodies(), "{block}");
        }
        assert_ne!(free.bodies(), same.bodies(), "{block}");
        // The speed that takes back the drift of a joint: ChSystem::SetMaxPenetrationRecoverySpeed.
        if matches!(
            link,
            FloatingLink::Lock {
                kind: LockKind::Revolute,
                ..
            }
        ) {
            assert!(others.iter().all(|s| s.bodies() != same.bodies()));
        }
        let (ball, by_hand) = (
            p.multibody_system(made.get()).unwrap().body(0).unwrap(),
            &same.bodies()[0],
        );
        assert_eq!(
            (ball.position, ball.orientation, ball.velocity),
            (by_hand.position, by_hand.rotation, by_hand.velocity)
        );
        assert_eq!(
            ball.angular_velocity,
            by_hand.rotation.rotate(by_hand.angular_velocity)
        );
    }
    // The MBS parser requires ordered stop lengths.
    let block = format!(
        "{}  bodies:\n",
        spring(&format!(
            "{rest}{k}{c}      minimum_length: 0.9\n      maximum_length: 0.1\n"
        ))
    );
    let mut p = changed(
        "fluid_only.yaml",
        &[("mbs_model.yaml", "  bodies:\n", &block)],
    )
    .unwrap();
    let e = p.create_fsi_system(&sphere).unwrap_err().to_string();
    assert!(e.contains("invalid force law"), "{e}");
}

fn spring_input(law: &str) -> Result<FsiParser, String> {
    let block = format!("  tsdas:\n    - name: s\n      type: TSDA\n      body1: ball\n      body2: floor\n      point1: [0.05, 0.1, 0.3]\n      point2: [0.3, 0.1, -0.2]\n{law}  bodies:\n");
    changed(
        "fluid_only.yaml",
        &[("mbs_model.yaml", "  bodies:\n", &block)],
    )
}

#[test]
fn floating_spring_refusals() {
    let duplicate = "      damping_curve_data: [[0, 1], [0, 2]]\n";
    assert!(spring_input(duplicate)
        .unwrap_err()
        .contains("point already exists"));
    let map = "      deformation: [1, 0]\n      map_data: [[-1, -10, 20], [1, 10, 40]]\n";
    let mut parser = spring_input(map).unwrap();
    let e = parser.create_fsi_system(&sphere).unwrap_err().to_string();
    assert!(e.contains("invalid force law"), "{e}");
}

const SPRING_MAP: &str = "      free_length: 0.4\n      preload: 7\n      deformation: [0.4, 0.55, 0.7]\n      map_data: [[-1, -70, -20, 10], [0, -30, 0, 40], [1, -10, 20, 80]]\n";

fn spring_wrapper(case: usize) -> FsiParser {
    let k =
        "      spring_curve_data: [[-0.2, -250], [-0.05, -35], [0, 0], [0.08, 60], [0.2, 280]]\n";
    let c = "      damping_curve_data: [[-0.4, -40], [-0.1, -6], [0, 0], [0.1, 4], [0.4, 27]]\n";
    let degressive = "      damping_coefficient: 80\n      degressivity_compression: 2\n      degressivity_expansion: 4\n";
    let other = "    - name: other\n      type: TSDA\n      body1: floor\n      body2: ball\n      point1: [0.3, 0.1, 0.8]\n      point2: [0.05, 0.1, 0.3]\n";
    match case {
        8 => return spring_input(&format!("      free_length: 0.65\n      preload: 12\n{k}")).unwrap(),
        9 => return spring_input(c).unwrap(),
        10 => return spring_input(degressive).unwrap(),
        11 | 12 => return spring_input(&format!("      free_length: 0.43\n      preload: -8\n{k}{c}      minimum_length: 0.5585\n      maximum_length: 0.9\n{other}{degressive}")).unwrap(),
        13 => return spring_input(SPRING_MAP).unwrap(),
        14 => return spring_input("      preload: 7\n      deformation: [0.25, 0.5]\n      map_data: [[0, -30, 15], [0.5, -10, 70]]\n").unwrap(),
        15 => return spring_input(&format!("{SPRING_MAP}      minimum_length: 0.56\n      maximum_length: 0.9\n")).unwrap(),
        16 => return spring_input(&format!("{SPRING_MAP}      minimum_length: 0.1\n      maximum_length: 0.558\n")).unwrap(),
        _ => {}
    }
    let (rest, preload, damping) = [
        (0.4, 0, true),
        (0.65, 0, false),
        (0.4, 25, true),
        (0.65, -15, false),
    ][case % 4];
    let stops = match case {
        4 => "      minimum_length: 0.56\n      maximum_length: 0.9\n",
        5 => "      minimum_length: 0.1\n      maximum_length: 0.558\n",
        6 => "      minimum_length: 0.1\n      maximum_length: 0.9\n",
        7 => "      minimum_length: 0.5585\n      maximum_length: 0.9\n",
        _ => "",
    };
    let damper = if damping {
        "      damping_coefficient: 40\n"
    } else {
        ""
    };
    spring_input(&format!("      free_length: {rest}\n      spring_coefficient: 900\n      preload: {preload}\n{damper}{stops}")).unwrap()
}

// Put the dry payload first in the MBS, ahead of the sphere and fixed floor.
// The floating system must still map hydrodynamic block zero to the sphere.
fn dry_wrapper(case: usize) -> FsiParser {
    let mut header = match case {
        0 => String::new(),
        1..=3 => {
            let kind = ["LOCK", "PRISMATIC", "REVOLUTE"][case - 1];
            let (a,b) = if case == 3 { ("payload", "ball") } else { ("ball", "payload") };
            format!("  joints:\n    - name: guide\n      type: {kind}\n      body1: {a}\n      body2: {b}\n      location: [0.1, 0, 0.3]\n      axis: [0, 0, 1]\n")
        }
        4 => "  tsdas:\n    - name: s\n      type: TSDA\n      body1: ball\n      body2: payload\n      point1: [0.05, 0.1, 0.3]\n      point2: [0.3, 0.1, -0.2]\n      free_length: 0.4\n      spring_coefficient: 900\n      damping_coefficient: 12\n".to_owned(),
        _ => unreachable!(),
    };
    header.push_str("  bodies:\n    - name: payload\n      location: [0.3, 0, -0.2]\n      mass: 1\n      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n");
    changed(
        "fluid_only.yaml",
        &[("mbs_model.yaml", "  bodies:\n", &header)],
    )
    .unwrap()
}

#[test]
fn floating_dry_payload() {
    let mut rows = include_str!("parser-fsi-dry.csv").lines();
    let mut forces = include_str!("parser-fsi-dry-loads.txt").split_whitespace();
    let mut peak = 0_f64;
    for case in 0..5 {
        let mut parser = dry_wrapper(case);
        let mut made = parser.create_fsi_system(&sphere).unwrap();
        let CoupledSystem::Tdpf(ref mut t) = made else {
            panic!("a TDPF system")
        };
        assert_eq!(
            t.bodies,
            [("ball".to_owned(), 1), ("payload".to_owned(), 0)]
        );
        assert_eq!(t.system.model().bodies(), 1);
        let initial = t.system.bodies().to_vec();
        let mass = t.system.mass_matrix();
        assert_eq!(mass.len(), 144);
        for i in 6..12 {
            for j in 0..12 {
                assert_eq!(mass[12 * i + j], f64::from(i == j));
                assert_eq!(mass[12 * j + i], f64::from(i == j));
            }
        }
        for step in 1..=20 {
            let CoupledSystem::Tdpf(ref mut t) = made else {
                unreachable!()
            };
            let loads = t.system.step(0.002).unwrap();
            assert_eq!(loads.len(), 2);
            assert_eq!(loads[1], Default::default());
            let (f, tau) = (loads[0].force, loads[0].torque);
            for x in [f.x, f.y, f.z, tau.x, tau.y, tau.z] {
                let y: f64 = forces.next().unwrap().parse().unwrap();
                assert!((x - y).abs() < 1e-9);
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 28);
            assert_eq!(row[..2], [case as f64, step as f64]);
            let bodies = t.system.bodies().to_vec();
            let model = parser.multibody_system(made.get()).unwrap();
            for (id, b) in bodies.iter().enumerate() {
                let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
                let out = model.body(1 - id).unwrap();
                assert_eq!((out.position, out.velocity), (p, v));
                for (j, x) in [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
                ]
                .into_iter()
                .enumerate()
                {
                    let y = row[2 + 13 * id + j];
                    let diff = (x - y).abs();
                    let tol = if matches!(j,3..=5|10..=12) {
                        1e-9
                    } else {
                        1e-12
                    };
                    assert!(
                        diff < tol,
                        "case {case}, step {step}, body {id}, field {j}: {x} vs {y}"
                    );
                    peak = peak.max(diff);
                }
            }
            if case == 0 {
                assert!((bodies[1].velocity.z + 9.8 * 0.002 * step as f64).abs() < 1e-12);
            }
        }
        let CoupledSystem::Tdpf(t) = made else {
            unreachable!()
        };
        let mut system = t.system;
        system.reset();
        assert_eq!(system.bodies(), initial);
        assert!(system
            .set_added_mass_blocks(&[vec![0.; 72], vec![0.; 72]])
            .is_err());
        assert_eq!(system.mass_matrix(), mass);
        system.set_added_mass_blocks(&[vec![0.; 36]]).unwrap();
        assert_eq!(system.mass_matrix()[0], 3.5);
    }
    assert!(rows.next().is_none() && forces.next().is_none());
    eprintln!("100 dry payload records, peak state error {peak:e}");
}

fn com_state(b: &chrono_rs::tdpf::floating::FloatingBody) -> [f64; 13] {
    let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
    [
        p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
    ]
}

/// The coupled body order is wet first, opposite to the MBS file. The dry
/// state is ChBody::GetPos and GetRot (COM), even for a shifted reference.
#[test]
fn floating_dry_frames() {
    let cases = include_str!("parser-fsi-dry-frames.yaml")
        .split("# case ")
        .skip(1);
    assert_eq!(cases.clone().count(), 2);
    let mut peak = 0_f64;
    for options in [DOCUMENTED, COMPILED] {
        let mut rows = include_str!("parser-fsi-dry-frames.csv").lines();
        for (case, entry) in cases.clone().enumerate() {
            let (name, block) = entry.split_once('\n').unwrap();
            let mut parser = changed_with(
                "fluid_only.yaml",
                &[
                    ("mbs_model.yaml", "  bodies:\n", block),
                    ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                    ("solver.yaml", "1e-3", "2e-3"),
                ],
                options,
            )
            .unwrap();
            let mut made = parser.create_fsi_system(&sphere).unwrap();
            let model = parser.multibody_system(made.get()).unwrap();
            let reference = model.body(0).unwrap().reference_to_com;
            assert_ne!(reference.position, Vec3::ZERO);
            assert_eq!(reference.rotation == Quat::IDENTITY, case == 0);
            for step in 1..=20 {
                let CoupledSystem::Tdpf(ref mut t) = made else {
                    unreachable!()
                };
                let loads = t.system.step(0.002).unwrap();
                assert_eq!(loads[1], Default::default());
                let (f, tau) = (loads[0].force, loads[0].torque);
                let bodies = t.system.bodies();
                let expected: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(expected.len(), 34);
                assert_eq!(expected[..2], [case as f64, f64::from(step)]);
                let dry = bodies[1];
                let values = com_state(&bodies[0])
                    .into_iter()
                    .chain([f.x, f.y, f.z, tau.x, tau.y, tau.z])
                    .chain(com_state(&dry));
                for (j, (x, &y)) in values.zip(&expected[2..]).enumerate() {
                    let tol = if matches!(j, 0..=2 | 6..=9 | 19..=21 | 25..=28) {
                        1e-12
                    } else {
                        1e-9
                    };
                    let error = (x - y).abs();
                    assert!(error < tol, "{name} step {step} field {j}: {x} vs {y}");
                    peak = peak.max(error);
                }
                let out = parser
                    .multibody_system(made.get())
                    .unwrap()
                    .body(0)
                    .unwrap();
                assert_eq!(out.reference_to_com, reference);
                assert_eq!(
                    (out.position, out.orientation),
                    (dry.position, dry.rotation)
                );
            }
        }
        assert!(rows.next().is_none());
    }
    eprintln!("40 dry frame records in both modes, peak error {peak:e}");
}

/// SEA-Stack reads the stored rates of a fixed body. The MBS solve must
/// leave it fixed and must not apply its residual to the first dry body.
#[test]
fn fixed_wet_bodies() {
    let cases = include_str!("parser-fsi-anchored.yaml")
        .split("# case ")
        .skip(1);
    assert_eq!(cases.clone().count(), 5);
    let scene = scene("mbs_model.yaml").unwrap();
    let original = &scene[scene.find("  bodies:").unwrap()..scene.find("      mass: 3.5").unwrap()];
    let mut peak = 0_f64;
    for options in [DOCUMENTED, COMPILED] {
        let mut rows = include_str!("parser-fsi-anchored.csv").lines();
        for (case, entry) in cases.clone().enumerate() {
            let (name, block) = entry.split_once('\n').unwrap();
            let mut parser = changed_with(
                "fluid_only.yaml",
                &[
                    ("mbs_model.yaml", original, block),
                    ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                    ("solver.yaml", "1e-3", "2e-3"),
                ],
                options,
            )
            .unwrap();
            let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
                panic!("expected TDPF for {name}")
            };
            let initial = t.system.bodies().to_vec();
            assert_eq!(initial.len(), if case < 2 { 1 } else { 2 });
            let mut first = None;
            for step in 1..=20 {
                let loads = t.system.step(0.002).unwrap();
                let bodies = t.system.bodies();
                assert_eq!(bodies[0], initial[0]);
                if step == 1 {
                    first = Some((loads.clone(), bodies.to_vec()));
                }
                if case >= 2 {
                    assert_eq!(loads[1], Default::default());
                }
                let expected: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(expected[..2], [case as f64, f64::from(step)]);
                let (f, tau) = (loads[0].force, loads[0].torque);
                let values = com_state(&bodies[0])
                    .into_iter()
                    .chain([f.x, f.y, f.z, tau.x, tau.y, tau.z])
                    .chain(bodies.get(1).into_iter().flat_map(com_state));
                assert_eq!(expected.len(), if case < 2 { 21 } else { 34 });
                for (j, (x, &y)) in values.zip(&expected[2..]).enumerate() {
                    let tol = if matches!(j, 0..=2 | 6..=9 | 19..=21 | 25..=28) {
                        1e-12
                    } else {
                        1e-9
                    };
                    let error = (x - y).abs();
                    assert!(error < tol, "{name} step {step} field {j}: {x} vs {y}");
                    peak = peak.max(error);
                }
            }
            t.system.reset();
            assert_eq!(t.system.bodies(), initial);
            assert_eq!(
                first.unwrap(),
                (t.system.step(0.002).unwrap(), t.system.bodies().to_vec())
            );
        }
        assert!(rows.next().is_none());
    }
    eprintln!("100 fixed wet records in both modes, peak error {peak:e}");
}

// Position, velocity, quaternion, spin, fluid wrench, node position and
// node velocity. The JS replay reads these same bounds. The joint, motor,
// rod and bushing groups use the C++ controls in rust/README.md.
const CABLE_FREE: [f64; 7] = [1e-12, 1e-9, 1e-12, 1e-9, 1e-9, 5e-12, 2e-9];
const CABLE_FLOOR: [f64; 7] = [1e-12, 1e-9, 1e-12, 1e-9, 1e-9, 1e-12, 1e-9];
const CABLE_BALL: [f64; 7] = [1e-12, 1e-9, 1e-11, 5e-9, 1e-9, 2e-11, 7e-9];
const CABLE_JOINT: [f64; 7] = [2.1e-12, 1.4e-9, 1.2e-11, 5e-9, 1.8e-9, 2.7e-11, 1.4e-8];
const CABLE_MOTOR: [f64; 7] = [1.2e-12, 1e-9, 1.1e-11, 1.5e-9, 1e-9, 1.5e-10, 4.1e-8];
const CABLE_ROD: [f64; 7] = [2.6e-12, 1.2e-9, 3.4e-11, 2.1e-8, 1.9e-9, 1.2e-10, 1.8e-8];
const CABLE_BUSHING: [f64; 7] = [5.4e-12, 1e-9, 4.9e-11, 1.3e-8, 2.2e-9, 2.4e-11, 9.6e-9];
const CABLE_LEGACY: [f64; 7] = [1.1e-11, 1.1e-9, 9.7e-11, 2e-8, 4.3e-9, 3.1e-11, 1.1e-8];
const CABLE_REACTION: f64 = 5e-6;

/// Dry cable nodes participate in the mechanical solve, never in the
/// hydrodynamic file. An attachment to the ball must feed back into its motion.
#[test]
fn floating_dry_cable() {
    compare_floating_cable("SPARSE_LU", "EULER_IMPLICIT_LINEARIZED");
}

#[test]
fn floating_dry_cable_qr() {
    compare_floating_cable("SPARSE_QR", "EULER_IMPLICIT_LINEARIZED");
}

#[test]
fn floating_dry_cable_projected() {
    for solver in ["SPARSE_LU", "SPARSE_QR"] {
        compare_floating_cable(solver, "EULER_IMPLICIT_PROJECTED");
    }
}

#[test]
fn floating_dry_cable_implicit() {
    for solver in ["SPARSE_LU", "SPARSE_QR"] {
        compare_floating_cable(solver, "EULER_IMPLICIT");
    }
}

#[test]
fn floating_dry_cable_hht() {
    for solver in ["SPARSE_LU", "SPARSE_QR"] {
        compare_floating_cable(solver, "HHT");
    }
}

fn compare_floating_cable(solver: &str, integrator: &str) {
    use chrono_rs::mbs_yaml::fluid::CoupledRef;
    let model = scene("mbs_model.yaml").unwrap();
    let mut cases = include_str!("parser-fsi-dry-cable.yaml").split("# case ");
    let rope = cases.next().unwrap();
    assert_eq!(cases.clone().count(), 8);
    let rows = match integrator {
        "EULER_IMPLICIT_PROJECTED" => include_str!("parser-fsi-dry-cable-projected.csv"),
        "EULER_IMPLICIT" => include_str!("parser-fsi-dry-cable-implicit.csv"),
        "HHT" => include_str!("parser-fsi-dry-cable-hht.csv"),
        "EULER_IMPLICIT_LINEARIZED" => include_str!("parser-fsi-dry-cable.csv"),
        _ => unreachable!(),
    }
    .lines()
    .collect::<Vec<_>>();
    assert_eq!(rows.len(), 160);
    let anchor = cases
        .clone()
        .nth(2)
        .unwrap()
        .strip_prefix("ball\n")
        .unwrap();
    let sea = include_str!("parser-fsi-sea.yaml")
        .split("# case ")
        .skip(1)
        .collect::<Vec<_>>();
    // The bushing precedes the slide in YAML but has no kinematic rows.
    let mixed =
        sea[28].replace("name: guide", "name: mount") + sea[3].split_once("  joints:\n").unwrap().1;
    let guides = sea[1..20]
        .iter()
        .chain(&sea[28..36])
        .copied()
        .chain(std::iter::once(mixed.as_str()));
    let linked = match integrator {
        "EULER_IMPLICIT_PROJECTED" => include_str!("parser-fsi-cable-links-projected.csv"),
        "EULER_IMPLICIT" => include_str!("parser-fsi-cable-links-implicit.csv"),
        "HHT" => include_str!("parser-fsi-cable-links-hht.csv"),
        "EULER_IMPLICIT_LINEARIZED" => include_str!("parser-fsi-cable-links.csv"),
        _ => unreachable!(),
    }
    .lines()
    .collect::<Vec<_>>();
    assert_eq!(guides.clone().count(), 28);
    assert_eq!(linked.len(), 560);
    let legacy = match integrator {
        "EULER_IMPLICIT_PROJECTED" => include_str!("parser-fsi-cable-links-projected-legacy.csv"),
        "EULER_IMPLICIT" => include_str!("parser-fsi-cable-links-implicit-legacy.csv"),
        "HHT" => include_str!("parser-fsi-cable-links-hht-legacy.csv"),
        "EULER_IMPLICIT_LINEARIZED" => include_str!("parser-fsi-cable-links-legacy.csv"),
        _ => unreachable!(),
    }
    .lines()
    .collect::<Vec<_>>();
    assert_eq!(legacy.len(), 180);
    let mut peak = 0_f64;
    for options in [DOCUMENTED, COMPILED] {
        let plain = cases.clone().enumerate().map(|(i, e)| (i, e, false));
        let mounted = guides.clone().enumerate().map(|(i, e)| (i, e, true));
        for (case, entry, has_link) in plain.chain(mounted) {
            let (name, block) = entry.split_once('\n').unwrap();
            // The final two cases use the same command history with
            // immediate and delayed updates, respectively.
            let limits = match (has_link, case) {
                (false, 0) => CABLE_FREE,
                (false, 1) => CABLE_FLOOR,
                (false, _) => CABLE_BALL,
                (true, 0..=7) => CABLE_JOINT,
                (true, 8..=13) => CABLE_MOTOR,
                (true, 14..=18) => CABLE_ROD,
                (true, _) if options.compiled_quirks => CABLE_LEGACY,
                (true, _) => CABLE_BUSHING,
            };
            let command = !has_link && case >= 6;
            if command && (case == 7) != options.compiled_quirks {
                continue;
            }
            let mount = if has_link { anchor } else { "" };
            // One mount ends on a moving dry support. Its YAML body is
            // first even though the floating solver keeps the wet body first.
            let support = block.split_once("  bodies:\n");
            let extended = if let Some((joint, body)) = support {
                let model = model.replacen("  bodies:\n", &format!("  bodies:\n{body}"), 1);
                format!("{model}{rope}{mount}{joint}")
            } else {
                format!("{model}{rope}{mount}{block}")
            };
            let mut edits = vec![
                ("mbs_model.yaml", model.as_str(), extended.as_str()),
                ("solver.yaml", "BARZILAI_BORWEIN", solver),
                ("solver.yaml", "1e-3", "2e-3"),
            ];
            if integrator != "EULER_IMPLICIT_LINEARIZED" {
                edits.push(("solver.yaml", "EULER_IMPLICIT_LINEARIZED", integrator));
            }
            let guide = has_link && (case < 8 || case == 27);
            if guide {
                edits.extend([
                    ("fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"),
                    ("mbs.yaml", "fps: 25", "fps: 500"),
                ]);
            }
            let mut parser = changed_with("fluid_only.yaml", &edits, options).unwrap();
            if guide {
                parser.set_output_dir("run", |_| true).unwrap();
            }
            let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
                panic!("not TDPF")
            };
            assert_eq!(t.system.bodies().len(), 1 + usize::from(support.is_some()));
            let (table, index) = match (has_link, case, options.compiled_quirks) {
                (false, _, _) => (&rows, case),
                (true, 19.., true) => (&legacy, case - 19),
                _ => (&linked, case),
            };
            let samples = &table[20 * index..20 * (index + 1)];
            if guide {
                assert_eq!(
                    parser.output(0., CoupledRef::Tdpf(&t.system)).unwrap()[0],
                    Some(0)
                );
            }
            let mut first = None;
            let push = Vec3::new(3., -4., 2.);
            for (index, line) in samples.iter().enumerate() {
                let step = index + 1;
                if command && matches!(step, 1 | 4 | 9 | 14) {
                    let scale = match step {
                        1 => 0.5,
                        4 => 1.,
                        9 => -0.75,
                        _ => 0.,
                    };
                    t.set_load("push", push * scale).unwrap();
                    assert!(t.system.step(0.).is_none());
                }
                let load = t.system.step(0.002).unwrap()[0];
                let state = parser
                    .multibody_system(CoupledRef::Tdpf(&t.system))
                    .unwrap();
                assert_eq!(t.system.time(), state.time());
                assert_eq!(state.bushing(0).is_some(), has_link && case >= 19);
                let (f, m) = (load.force, load.torque);
                let mut values = com_state(&t.system.bodies()[0]).to_vec();
                values.extend([f.x, f.y, f.z, m.x, m.y, m.z]);
                let mesh = state.mesh(0).unwrap();
                for node in 0..3 {
                    let (q, v) = mesh.node(node).unwrap();
                    values.extend_from_slice(&q[..3]);
                    values.extend_from_slice(&v[..3]);
                }
                if support.is_some() {
                    values.extend(com_state(&t.system.bodies()[1]));
                }
                if step == 1 {
                    first = Some((t.system.bodies().to_vec(), load, values[19..25].to_vec()));
                }
                let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
                assert_eq!(row.len(), values.len() + 2 + if guide { 18 } else { 0 });
                if guide {
                    assert_eq!(
                        parser
                            .output(step as f64 / 500., CoupledRef::Tdpf(&t.system))
                            .unwrap()[0],
                        Some(step as i32)
                    );
                }
                assert_eq!(row[..2], [case as f64, step as f64]);
                for (j, (x, &y)) in values.into_iter().zip(&row[2..]).enumerate() {
                    let field = if j >= 37 { j - 37 } else { j };
                    let tol = limits[match field {
                        0..=2 => 0,
                        3..=5 => 1,
                        6..=9 => 2,
                        10..=12 => 3,
                        13..=18 => 4,
                        _ if (j - 19) % 6 < 3 => 5,
                        _ => 6,
                    }];
                    // The two damping residuals separate at the first node's final Y position.
                    if has_link && matches!(case, 19 | 22) && step == 20 && j == 20 {
                        let other = if options.compiled_quirks {
                            linked[20 * case + 19]
                        } else {
                            legacy[20 * (case - 19) + 19]
                        };
                        let alternate: f64 = other.split(',').nth(j + 2).unwrap().parse().unwrap();
                        assert!(
                            (x - y).abs() < (x - alternate).abs(),
                            "{name} wrong damping residual"
                        );
                    }
                    let error = (x - y).abs();
                    assert!(error < tol, "{name} step {step} field {j}: {x} vs {y}");
                    peak = peak.max(error);
                }
            }
            assert!(t.system.step(f64::NAN).is_none());
            t.system.reset();
            if guide {
                assert_eq!(
                    parser
                        .output(21. / 500., CoupledRef::Tdpf(&t.system))
                        .unwrap()[0],
                    Some(21)
                );
                let (_, data) = parser.mbs_parser().output_file().unwrap().unwrap();
                let text = String::from_utf8(data).unwrap();
                let frames: Vec<_> = text.split("Joint 1 'guide'\n").skip(1).collect();
                assert_eq!(frames.len(), 22);
                let counts = [6, 5, 5, 3, 4, 2, 1, 4];
                for (step, frame) in frames.iter().enumerate() {
                    let actual = guide_output(frame);
                    assert_eq!(actual.len(), 12 + counts[if case == 27 { 2 } else { case }]);
                    if step == 0 || step == 21 {
                        assert_eq!(actual[..12], [0.; 12]);
                        continue;
                    }
                    let expected = samples[step - 1]
                        .split(',')
                        .skip(39)
                        .map(|v| v.parse::<f64>().unwrap());
                    for (k, (x, y)) in actual.into_iter().zip(expected).enumerate() {
                        let bound = if k < 12 { CABLE_REACTION } else { 1e-12 };
                        assert!(
                            (x - y).abs() <= bound + 5e-6 * y.abs(),
                            "{name} step {step} output {k}: {x} vs {y}"
                        );
                    }
                }
            }
            if command {
                t.set_load("push", push * 0.5).unwrap();
            }
            let load = t.system.step(0.002).unwrap()[0];
            let state = parser
                .multibody_system(CoupledRef::Tdpf(&t.system))
                .unwrap();
            let (q, v) = state.mesh(0).unwrap().node(0).unwrap();
            assert_eq!(
                Some((
                    t.system.bodies().to_vec(),
                    load,
                    [&q[..3], &v[..3]].concat()
                )),
                first
            );
        }
        let extended = format!("{model}{rope}");
        let mut parser = changed_with(
            "fluid_only.yaml",
            &[("mbs_model.yaml", &model, &extended)],
            options,
        )
        .unwrap();
        assert!(parser.create_fsi_system(&sphere).is_err());
    }
    eprintln!(
        "{solver} {integrator}, 720 dry cable records across both modes, peak error {peak:e}"
    );
}

// Two identical locks are consistent but have dependent rows. LU can
// regularize them. A requested full-rank QR solve must instead fail atomically.
#[test]
fn floating_dry_cable_dependent_rows() {
    let model = scene("mbs_model.yaml").unwrap();
    let mut cases = include_str!("parser-fsi-dry-cable.yaml").split("# case ");
    let rope = cases.next().unwrap();
    let anchor = cases.nth(2).unwrap().strip_prefix("ball\n").unwrap();
    let lock = include_str!("parser-fsi-sea.yaml")
        .split("# case ")
        .nth(2)
        .unwrap()
        .strip_prefix("LOCK\n")
        .unwrap();
    let second = lock
        .strip_prefix("  joints:\n")
        .unwrap()
        .replace("name: guide", "name: copy");
    let extended = format!("{model}{rope}{anchor}{lock}{second}");
    for solver in ["SPARSE_LU", "SPARSE_QR"] {
        let edits = [
            ("mbs_model.yaml", model.as_str(), extended.as_str()),
            ("solver.yaml", "BARZILAI_BORWEIN", solver),
            ("solver.yaml", "1e-3", "2e-3"),
        ];
        let mut parser = changed_with("fluid_only.yaml", &edits, DOCUMENTED).unwrap();
        let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
            panic!("not TDPF")
        };
        let initial = t.system.bodies().to_vec();
        if solver == "SPARSE_LU" {
            assert!(t.system.step(0.002).is_some());
        } else {
            for _ in 0..2 {
                assert!(t.system.step(0.002).is_none());
                assert_eq!(t.system.time(), 0.);
                assert_eq!(t.system.bodies(), initial);
            }
        }
    }
}

/// The hydro load samples the COM, while added mass follows the reference
/// frame. A reset must restore the transformed mass and the first step.
#[test]
fn floating_wet_frames() {
    let cases = include_str!("parser-fsi-wet-frames.yaml")
        .split("# case ")
        .skip(1);
    assert_eq!(cases.clone().count(), 4);
    let mut peak = 0_f64;
    for options in [DOCUMENTED, COMPILED] {
        let mut rows = include_str!("parser-fsi-wet-frames.csv").lines();
        for (case, entry) in cases.clone().enumerate() {
            let (name, block) = entry.split_once('\n').unwrap();
            let mut edits = vec![
                (
                    "mbs_model.yaml",
                    "      initial_angular_velocity: [0, 0, 1]\n",
                    block,
                ),
                ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                ("solver.yaml", "1e-3", "2e-3"),
            ];
            if name == "no_h5_point" {
                edits.push((
                    "tdpf_model.yaml",
                    "  h5_reference_points:\n    - [0, 0, 0.25]\n",
                    "",
                ));
            }
            if name == "spin" && !options.compiled_quirks {
                // Documented input gives the velocity at REF. For spin +Z
                // and COM 25 mm along local Y, v_COM = v_REF - 0.025 X.
                edits.push(("mbs_model.yaml", "[0.1, 0, -0.2]", "[0.125, 0, -0.2]"));
            }
            let mut parser = changed_with("fluid_only.yaml", &edits, options).unwrap();
            let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
                panic!("expected TDPF for {name}")
            };
            let mass = t.system.mass_matrix();
            let mut first = None;
            for step in 1..=20 {
                let load = t.system.step(0.002).unwrap()[0];
                let b = t.system.bodies()[0];
                if step == 1 {
                    first = Some((b, load));
                }
                let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
                let (f, m) = (load.force, load.torque);
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 21);
                assert_eq!(row[..2], [case as f64, f64::from(step)]);
                let state = [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z, f.x, f.y, f.z,
                    m.x, m.y, m.z,
                ];
                for (j, (x, &y)) in state.into_iter().zip(&row[2..]).enumerate() {
                    let tol = if matches!(j,0..=2|6..=9) { 1e-12 } else { 1e-9 };
                    let error = (x - y).abs();
                    assert!(error < tol, "{name} step {step} field {j}: {x} vs {y}");
                    peak = peak.max(error);
                }
            }
            t.system.reset();
            assert_eq!(t.system.mass_matrix(), mass);
            let load = t.system.step(0.002).unwrap()[0];
            assert_eq!(Some((t.system.bodies()[0], load)), first);
        }
        assert!(rows.next().is_none());
    }
    eprintln!("80 wet frame records in both modes, peak error {peak:e}");
}

/// Inertia products belong to the declared COM axes. The multibody view
/// stores a different principal frame, with the same world reference pose.
#[test]
fn floating_inertia() {
    let (bodies, cases) = include_str!("parser-fsi-inertia.yaml")
        .split_once("# case ")
        .unwrap();
    let text = scene("mbs_model.yaml").unwrap();
    let old = &text[text.find("  bodies:").unwrap()..text.find("    - name: floor").unwrap()];
    let mut peak = 0_f64;
    for options in [DOCUMENTED, COMPILED] {
        let mut rows = include_str!("parser-fsi-inertia.csv").lines();
        for (case, entry) in cases.split("# case ").enumerate() {
            let (name, block) = entry.split_once('\n').unwrap();
            let mut model = if name.ends_with(" spin") {
                format!("{bodies}{block}")
            } else {
                format!("{block}{bodies}")
            };
            if name == "moving spin" && !options.compiled_quirks {
                // The +Y spin is common to REF and COM. Subtract omega cross
                // offset from the COM velocity in the source, rotating by 30°.
                let z = -0.2 - 0.01 * 30_f64.to_radians().cos();
                model = model.replace("[0.1, 0, -0.2]", &format!("[0.085, 0.005, {z}]"));
            }
            let mut parser = changed_with(
                "fluid_only.yaml",
                &[
                    ("mbs_model.yaml", old, &model),
                    ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                    ("solver.yaml", "1e-3", "2e-3"),
                ],
                options,
            )
            .unwrap();
            let specs = parser.description().mbs.bodies.clone();
            if name == "fixed spin" {
                // ChParserMbsYAML ignores fixed inertia, retaining the COM and rates.
                assert!(specs[1].1.fixed);
                assert_eq!(specs[1].1.inertia_products, Vec3::ZERO);
            }
            let mut made = parser.create_fsi_system(&sphere).unwrap();
            let CoupledSystem::Tdpf(ref t) = made else {
                unreachable!()
            };
            let matrix = t.system.mass_matrix();
            assert_eq!(matrix.len(), 144);
            for i in 6..12 {
                for j in 0..6 {
                    assert_eq!(matrix[12 * i + j], 0.);
                    assert_eq!(matrix[12 * j + i], 0.);
                }
            }
            let dry = &t.system.bodies()[1];
            for i in 0..3 {
                for j in 0..3 {
                    assert_eq!(matrix[12 * (9 + i) + 9 + j], dry.inertia[i][j]);
                }
            }
            for step in 1..=20 {
                let CoupledSystem::Tdpf(ref mut t) = made else {
                    unreachable!()
                };
                let loads = t.system.step(0.002).unwrap();
                assert_eq!(loads[1], Default::default());
                let (f, m) = (loads[0].force, loads[0].torque);
                let [wet, dry] = t.system.bodies() else {
                    unreachable!()
                };
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 34);
                assert_eq!(row[..2], [case as f64, f64::from(step)]);
                let values = com_state(wet)
                    .into_iter()
                    .chain([f.x, f.y, f.z, m.x, m.y, m.z])
                    .chain(com_state(dry));
                for (j, (x, &y)) in values.zip(&row[2..]).enumerate() {
                    let k = if j >= 19 { j - 19 } else { j };
                    // Same bounds as tdpf_with_sea_stack, including bushing finite differences.
                    let tol = match (block.contains("bushing_data:"), k) {
                        (false, 0..=2 | 6..=9) => 1e-12,
                        (true, 0..=2) => 5e-12,
                        (true, 6..=9) => 5e-11,
                        (true, 10..=12) => 1e-8,
                        (true, 13..=15) => 2e-9,
                        _ => 1e-9,
                    };
                    let error = (x - y).abs();
                    assert!(error < tol, "{name} step {step} field {j}: {x} vs {y}");
                    peak = peak.max(error);
                }
                let pair = [*dry, *wet];
                let model = parser.multibody_system(made.get()).unwrap();
                for (id, b) in pair.into_iter().enumerate() {
                    let body = model.body(id).unwrap();
                    let com = body.reference_moving_frame().frame * specs[id].1.com;
                    assert!((com.position - b.position).norm() < 1e-12);
                    assert!((com.rotation.conjugate() * b.rotation).vector().norm() < 1e-12);
                    assert!(
                        (body.angular_velocity - b.rotation.rotate(b.angular_velocity)).norm()
                            < 1e-12
                    );
                }
            }
        }
        assert!(rows.next().is_none());
    }
    eprintln!("140 inertia records in both modes, peak error {peak:e}");
}

#[test]
fn floating_body_loads() {
    let mut rows = include_str!("parser-fsi-body-loads.csv").lines();
    let mut peak = 0_f64;
    let mut records = 0;
    for (case, header) in include_str!("parser-fsi-body-loads.yaml")
        .split("---\n")
        .enumerate()
    {
        // The compiled load controller uses the previously assembled command.
        // This option also affects wave gravity and the radiation timestep,
        // so compare only the independently moving payload in those two cases.
        let legacy = matches!(case, 6 | 7);
        let input = format!("{header}  bodies:\n    - name: payload\n      location: [0.3, 0, -0.2]\n      mass: 1\n      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n");
        let mut parser = changed_with(
            "fluid_only.yaml",
            &[("mbs_model.yaml", "  bodies:\n", &input)],
            if legacy { COMPILED } else { DOCUMENTED },
        )
        .unwrap();
        let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
            unreachable!()
        };
        let pristine = t.system.clone();
        let (name, command) = if case % 2 == 0 {
            ("push", Vec3::new(3., -4., 2.))
        } else {
            ("twist", Vec3::new(-0.4, 0.25, 0.3))
        };
        if case < 4 {
            assert_eq!(t.set_load(name, command), None);
        }
        if case == 4 {
            t.set_load("support", Vec3::Z).unwrap();
        }
        for step in 1..=if case < 8 { 20 } else { 1 } {
            if case >= 4 {
                let factor = match step {
                    1 => Some(0.5),
                    4 => Some(1.),
                    9 => Some(-0.75),
                    14 => Some(0.),
                    _ => None,
                };
                if let Some(k) = factor {
                    t.set_load(name, command * k).unwrap();
                    assert_eq!(t.set_load(name, Vec3::new(0., 0., f64::NAN)), None);
                    assert_eq!(t.set_load("missing", command), None);
                    // Rejected steps must not consume a staged command.
                    let before = (t.system.time(), t.system.bodies().to_vec());
                    assert!(t.system.step(0.).is_none());
                    assert_eq!(before, (t.system.time(), t.system.bodies().to_vec()));
                }
            }
            let loads = t.system.step(0.002).unwrap();
            assert_eq!(loads[1], Default::default());
            if step == 1 {
                assert_eq!(loads, pristine.clone().step(0.002).unwrap());
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|s| s.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 28);
            assert_eq!(row[..2], [case as f64, step as f64]);
            for (id, b) in t
                .system
                .bodies()
                .iter()
                .enumerate()
                .skip(usize::from(legacy))
            {
                let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
                for (j, x) in [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
                ]
                .into_iter()
                .enumerate()
                {
                    let y = row[2 + 13 * id + j];
                    let err = (x - y).abs();
                    let bound = if matches!(j,3..=5|10..=12) {
                        1e-9
                    } else {
                        1e-12
                    };
                    assert!(
                        err < bound,
                        "case {case} step {step} body {id} field {j}: {x} vs {y}"
                    );
                    peak = peak.max(err);
                }
            }
            records += 1;
        }
        if case >= 4 {
            t.set_load(name, command).unwrap();
            t.system.reset();
            let mut control = pristine;
            for _ in 0..2 {
                assert_eq!(t.system.step(0.002), control.step(0.002));
                assert_eq!(t.system.bodies(), control.bodies());
            }
        }
    }
    assert_eq!(records, 162);
    assert!(rows.next().is_none());
    eprintln!("{records} body load records, peak state error {peak:e}");
}

#[test]
fn floating_motors() {
    use chrono_rs::mbs_yaml::fluid::CoupledRef;
    let mut rows = include_str!("parser-fsi-tdpf-motors.csv").lines();
    let mut peak = 0_f64;
    for case in 0..18 {
        let kind = case % 6;
        let amp = [0.0001, 0.08, 30., 0.001, 1.5, 0.2][kind];
        let controlled = (6..12).contains(&case);
        let (body, point) = if case < 12 {
            ("payload", "[0.3, 0, -0.2]")
        } else {
            ("ball", "[0.05, 0, 0.3]")
        };
        let action = ["POSITION", "SPEED", "FORCE"][kind % 3];
        let mode = if kind < 3 { "LINEAR" } else { "ROTATION" };
        let function = if controlled {
            "type: CONTROLLER".to_owned()
        } else {
            let initial = if kind % 3 == 0 { 0. } else { amp };
            format!(
                "type: RAMP\n        intercept: {initial}\n        slope: {}",
                amp * 10.
            )
        };
        let spec = format!("  motors:\n    - name: drive\n      type: {mode}\n      body1: {body}\n      body2: floor\n      location: {point}\n      axis: [0, 0, 1]\n      actuation_type: {action}\n      actuation_function:\n        {function}\n  bodies:\n    - name: payload\n      location: [0.3, 0, -0.2]\n      mass: 1\n      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n");
        let mut parser = changed(
            "fluid_only.yaml",
            &[
                ("mbs_model.yaml", "  bodies:\n", &spec),
                ("fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"),
                ("mbs.yaml", "fps: 25", "fps: 500"),
            ],
        )
        .unwrap();
        let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
            unreachable!()
        };
        assert_eq!(t.set_actuation("drive", f64::INFINITY), None);
        assert_eq!(t.set_actuation("missing", 2.), None);
        if !controlled {
            assert_eq!(t.set_actuation("drive", amp), None);
        }
        assert!(t.system.set_links(&[], 0.1).is_err());
        parser.set_output_dir("out", |_| true).unwrap();
        assert_eq!(
            parser.output(0., CoupledRef::Tdpf(&t.system)).unwrap(),
            [Some(0), Some(0)]
        );
        let initial = t.system.clone();
        for step in 1..=if case < 12 { 20 } else { 1 } {
            if controlled && matches!(step, 1 | 5 | 10 | 15) {
                let k = match step {
                    5 => 1.,
                    10 => -0.5,
                    _ => 0.,
                };
                t.set_actuation("drive", k * amp).unwrap();
                assert_eq!(t.system.step(-0.002), None);
            }
            let loads = t
                .system
                .step(0.002)
                .unwrap_or_else(|| panic!("case {case} step {step}"));
            assert_eq!(loads[1], Default::default());
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 31);
            let output = parser
                .output(step as f64 / 500., CoupledRef::Tdpf(&t.system))
                .unwrap();
            assert_eq!(output[0], Some(step));
            let (_, data) = parser.mbs_parser().output_file().unwrap().unwrap();
            let text = String::from_utf8(data).unwrap();
            let (_, frame) = text.rsplit_once("motor 1 'drive'\n").unwrap();
            let actual: Vec<f64> = frame
                .lines()
                .take(2)
                .flat_map(|line| line.split_once(':').unwrap().1.split_whitespace())
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(actual.len(), 3);
            // Position, rate and force or torque are printed with six significant digits.
            for (&x, &y) in actual.iter().zip(&row[28..]) {
                assert!(
                    (x - y).abs() <= 1e-9 + 5e-6 * y.abs(),
                    "case {case}, step {step}, motor output: {x} vs {y}"
                );
            }
            assert_eq!(row[..2], [case as f64, step as f64]);
            for (id, b) in t.system.bodies().iter().enumerate() {
                let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
                for (j, x) in [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
                ]
                .into_iter()
                .enumerate()
                {
                    let y = row[2 + 13 * id + j];
                    let error = (x - y).abs();
                    let bound = if matches!(j,3..=5|10..=12) {
                        1e-9
                    } else {
                        1e-12
                    };
                    assert!(
                        error < bound,
                        "case {case}, step {step}, body {id}, col {j}: {x} vs {y}"
                    );
                    peak = peak.max(error);
                }
            }
        }
        t.system.reset();
        let mut control = initial;
        for _ in 0..2 {
            assert_eq!(t.system.step(0.002), control.step(0.002));
            assert_eq!(t.system.bodies(), control.bodies());
        }
    }
    assert!(rows.next().is_none());
    eprintln!("246 TDPF motor records, largest state difference {peak:e}");
}

#[test]
fn floating_body_limit_includes_dry_payloads() {
    for count in [63, 64] {
        let mut block = String::from("  bodies:\n");
        for i in 0..count {
            block.push_str(&format!("    - name: payload_{i}\n      location: [0, 0, 1]\n      mass: 1\n      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]\n"));
        }
        let mut p = changed(
            "fluid_only.yaml",
            &[("mbs_model.yaml", "  bodies:\n", &block)],
        )
        .unwrap();
        let system = p.create_fsi_system(&sphere);
        if count == 63 {
            let CoupledSystem::Tdpf(s) = system.unwrap() else {
                unreachable!()
            };
            assert_eq!(s.system.bodies().len(), 64);
            assert_eq!(s.system.model().bodies(), 1);
        } else {
            let error = system.unwrap_err().to_string();
            assert!(error.contains("too many bodies"), "{error}");
        }
    }
}

#[test]
fn floating_spring_motion() {
    let mut rows = include_str!("parser-fsi-springs.csv").lines();
    let mut loads = include_str!("parser-fsi-spring-loads.txt").split_whitespace();
    for case in 0..17 {
        let (h, steps) = match case {
            11 => (0.001, 5),
            12 => (0.0005, 10),
            _ => (0.002, 5),
        };
        let CoupledSystem::Tdpf(mut s) = spring_wrapper(case).create_fsi_system(&sphere).unwrap()
        else {
            panic!("a TDPF system")
        };
        let mut first = None;
        for step in 1..=steps {
            let load = s.system.step(h).unwrap()[0];
            let (f, t) = (load.force, load.torque);
            for x in [f.x, f.y, f.z, t.x, t.y, t.z] {
                let expected: f64 = loads.next().unwrap().parse().unwrap();
                assert!((x - expected).abs() < 1e-9);
            }
            let b = &s.system.bodies()[0];
            first.get_or_insert(*b);
            let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 15);
            assert_eq!(row[..2], [case as f64, step as f64]);
            for (i, x) in [
                p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
            ]
            .into_iter()
            .enumerate()
            {
                let expected = row[i + 2];
                let tol = if matches!(i, 3..=5 | 10..=12) {
                    1e-9
                } else {
                    1e-12
                };
                assert!(
                    (x - expected).abs() < tol,
                    "case {case} step {step} column {i}: {x} vs {expected}"
                );
            }
        }
        s.system.reset();
        s.system.step(h).unwrap();
        assert_eq!(s.system.bodies()[0], first.unwrap());
    }
    assert_eq!(rows.next(), None);
    assert_eq!(loads.next(), None);
}

fn blocks(text: &str) -> Vec<Vec<String>> {
    let mut frames: Vec<Vec<String>> = Vec::new();
    for line in text.lines() {
        if line.starts_with("====") {
            frames.push(Vec::new());
        } else if let Some(name) = line.strip_prefix("Body ").and_then(|l| l.split_once(' ')) {
            frames.last_mut().unwrap().push(format!("Body {}", name.1));
        } else if line.starts_with("  ") {
            let body = frames.last_mut().unwrap().last_mut().unwrap();
            body.push('\n');
            body.push_str(line);
        } else {
            if frames.is_empty() {
                frames.push(Vec::new());
            }
            frames.last_mut().unwrap().push(line.to_owned());
        }
    }
    // The compiled writer goes through the bodies in the order of a hash table.
    frames.iter_mut().for_each(|f| f.sort());
    frames
}

#[test]
fn output_of_the_two_phases() {
    for name in ["both", "mbs_only", "fluid_only", "neither"] {
        let label = format!("scenes/{name}.yaml");
        let rows = reference(&label);
        let get = |key: &str| {
            rows.iter()
                .find(|r| r.0 == format!("output.{key}"))
                .unwrap()
                .1
        };
        let mut p = wrapper(&label, COMPILED).unwrap();
        let mut made = p.create_fsi_system(&sphere).unwrap();
        assert_eq!(p.output_enabled(), get("enabled") == "1", "{name}");
        assert_eq!(p.visualization_enabled(), get("visualization") == "1");
        // A missing folder is refused only for the output of the wrapper itself, and changes nothing.
        let before = [0, 1, 2].map(|i| p.output_parser(i).unwrap().clone());
        let missing = p.set_output_dir("missing", |_| false);
        match get("missing") {
            "" => assert!(missing.is_ok(), "{name}"),
            message => {
                let e = missing.unwrap_err().to_string();
                assert!(e.contains(message), "{e}, expected {message}");
                let after = [0, 1, 2].map(|i| p.output_parser(i).unwrap().clone());
                assert_eq!(after, before);
            }
        }
        p.set_verbose(true);
        let set = p.set_output_dir("run", |_| true).unwrap();
        assert_eq!(set.text.replace('\n', "|"), get("text"), "{name}");
        let all: Vec<_> = rows
            .iter()
            .filter_map(|r| r.0.strip_prefix("output.files."))
            .collect();
        let mut create = set.create.clone();
        create.iter_mut().for_each(|c| c.push('/'));
        create.sort();
        let folders: Vec<_> = all.iter().filter(|f| f.ends_with('/')).collect();
        assert!(create.iter().eq(folders), "{name}: {create:?}");
        // Only the bodies without a fluid load move as in the reference.
        let step = p.description().step;
        for (k, t) in TIMES.into_iter().enumerate() {
            made.step(step).unwrap();
            let frames = p.output(t, made.get()).unwrap();
            for (phase, frame) in ["mbs", "fluid"].into_iter().zip(frames) {
                let expected = get(&format!("{k}.{phase}"));
                assert_eq!(frame.unwrap_or(-1).to_string(), expected, "{name} {k}");
            }
        }
        let mut written = Vec::new();
        for i in 1..3 {
            let Some((file, bytes)) = p.output_parser(i).unwrap().output_file().unwrap() else {
                continue;
            };
            let prefix = format!("output.lines.{file}.");
            let lines = rows.iter().filter(|r| r.0.starts_with(&prefix));
            let expected: Vec<_> = lines.map(|r| r.1).collect();
            let (port, cpp) = (
                blocks(std::str::from_utf8(&bytes).unwrap()),
                blocks(&expected.join("\n")),
            );
            assert_eq!(port.len(), cpp.len(), "{file}");
            for (port, cpp) in port.iter().zip(&cpp) {
                assert_eq!(port.len(), cpp.len(), "{file}");
                for (port, cpp) in port.iter().zip(cpp) {
                    let ball = cpp.starts_with("Body 'ball'");
                    if name == "both" && ball {
                        assert!(port.starts_with("Body 'ball'") && port != cpp);
                    } else {
                        assert_eq!(port, cpp, "{file}");
                    }
                }
            }
            written.push(file);
        }
        let files: Vec<_> = all.iter().filter(|f| !f.ends_with('/')).collect();
        written.sort();
        assert!(written.iter().eq(files), "{name}: {written:?}");
        // Reuse the process with a new wrapper. Both child schedules restart independently.
        let mut second = wrapper(&label, COMPILED).unwrap();
        let made = second.create_fsi_system(&sphere).unwrap();
        second.set_output_dir("run", |_| true).unwrap();
        assert!(!second.set_frames([-1, 0]));
        for (k, t) in TIMES.into_iter().enumerate() {
            let frames = second.output(t, made.get()).unwrap();
            for (phase, frame) in ["mbs", "fluid"].into_iter().zip(frames) {
                let expected = get(&format!("second.{k}.{phase}"));
                assert_eq!(expected, get(&format!("{k}.{phase}")));
                assert_eq!(frame.unwrap_or(-1).to_string(), expected, "{name} {k}");
            }
        }
        assert!(second.set_frames([0, 0]));
        assert_eq!(second.frames(), [0, 0]);
    }
}

#[test]
fn fluid_files_write_no_data() {
    let mut p = fluid("scenes/tdpf.yaml", DOCUMENTED).unwrap();
    assert!(p.parser_mut().set_output_dir("out", |_| true).is_ok());
    assert!(p.parser().output_file().unwrap().is_none());
    assert!(p.write_output());
    let (name, bytes) = p.parser().output_file().unwrap().unwrap();
    assert_eq!(
        (name.as_str(), bytes.len()),
        ("out/Small sphere.FRAMES.txt", 0)
    );
    // Without output there is nothing to open: the compiled call does nothing either.
    let mut quiet = fluid("scenes/sph_quiet.yaml", DOCUMENTED).unwrap();
    assert!(!quiet.write_output());
    assert!(quiet.parser().output_file().unwrap().is_none());
}

/// The description of a scene with replaced texts: (file, from, to).
fn changed(name: &str, edits: &[(&str, &str, &str)]) -> Result<FsiParser, String> {
    changed_with(name, edits, DOCUMENTED)
}

fn changed_with(
    name: &str,
    edits: &[(&str, &str, &str)],
    options: ReadOptions,
) -> Result<FsiParser, String> {
    let read = |file: &str| {
        if file == "scenes/./cube.obj" {
            return Some(include_str!("parser-fsi-hull.obj").to_owned());
        }
        let mut text = scene(file)?;
        for (_, from, to) in edits.iter().filter(|e| e.0 == file) {
            assert!(text.contains(from), "{file} has no '{from}'");
            text = text.replace(from, to);
        }
        Some(text)
    };
    let text = read(name).unwrap();
    FsiParser::load(&text, &read, "scenes", &|_| true, options).map_err(|e| e.to_string())
}

// Same no-frame, zero and horizontal controls as the real C++ wrapper in parser-fsi-motors.sh.
#[test]
fn sph_frame_retains_wrapper_gravity() {
    let name = "neither.yaml";
    for (base, nested) in [(-9.81, -5), (-3., -7), (-3., -3)] {
        for amplitude in [None, Some(0.), Some(2.)] {
            let mut simulation = format!("time_step: 1e-3\n  gravity: [0, 0, {base}]");
            if let Some(a) = amplitude {
                simulation.push_str(&format!(
                    "
  frame_acceleration:
    direction: [1, 0, 0]
    function:
      type: SINE
      amplitude: {a}
      frequency: 0.5
      phase: 90"
                ));
            }
            let mut parser = changed(
                name,
                &[
                    (name, "time_step: 1e-3", &simulation),
                    ("sph_quiet.yaml", "0, 0, -5", &format!("0, 0, {nested}")),
                ],
            )
            .unwrap();
            let mut system = parser.create_fsi_system(&sphere).unwrap();
            for step in 0..=2 {
                let x = if step == 0 {
                    0.
                } else {
                    system.step(1e-3).unwrap();
                    let t = f64::from(step - 1) * 1e-3;
                    -amplitude.unwrap_or_default() * (std::f64::consts::PI * t).cos()
                };
                let expected = [x, 0., base];
                near(
                    parser.multibody_system(system.get()).unwrap().gravity,
                    expected,
                );
                let FluidRef::Sph(sph) = system.fluid_system() else {
                    panic!("expected SPH")
                };
                near(sph.config().gravity, expected);
            }
        }
    }
}

// The recorded gravity in scene 6 is from ChFsiSystem with a prescribed
// sinusoidal frame acceleration. The SPH wrapper has no coupled bodies here.
#[test]
fn sph_frame_follows_cpp_gravity() {
    let name = "neither.yaml";
    let frame = "time_step: 1e-3
  gravity: [0.5, -0.3, -9]
  frame_acceleration:
    direction: [1, 1, 0]
    function:
      type: SINE
      amplitude: 2
      frequency: 3
      phase: 22.91831180523293
      shift: 0.5";
    let mut parser = changed(name, &[(name, "time_step: 1e-3", frame)]).unwrap();
    let mut system = parser.create_fsi_system(&sphere).unwrap();
    let mut seen = 0;
    for line in include_str!("fsi-coupling.csv").lines() {
        let row: Vec<_> = line.split(',').collect();
        if row[0] != "6" || row[1] == "0" || row[2] != "0" {
            continue;
        }
        system.step(1e-3).unwrap();
        let gravity = parser.multibody_system(system.get()).unwrap().gravity;
        near(gravity, [31, 32, 33].map(|i| row[i].parse().unwrap()));
        seen += 1;
    }
    assert_eq!(seen, 20);
}

#[test]
fn refusals_keep_the_state() {
    let refused = |name: &str, edits: &[(&str, &str, &str)], reason: &str| {
        let mut p = changed(name, edits).unwrap();
        let e = p.create_fsi_system(&sphere).unwrap_err().to_string();
        assert!(e.contains(reason), "{e}, expected {reason}");
    };
    // #742. A hull cannot disappear just because a second shape supplies valid markers.
    let hull = "        - type: HULL\n          filename: cube.obj\n";
    let sphere_shape =
        "        - type: SPHERE\n          location: [0, 0, 0.01]\n          radius: 0.1\n";
    for pair in [
        format!("{hull}{sphere_shape}"),
        format!("{sphere_shape}{hull}"),
    ] {
        let parser = changed("both.yaml", &[("both.yaml", sphere_shape, &pair)]).unwrap();
        let error = parser.description().sph_system().err().unwrap();
        assert!(error.to_string().contains("hull"), "{error}");
        refused("both.yaml", &[("both.yaml", sphere_shape, &pair)], "hull");
    }
    // As the compiled parser: calls.error of these scenes.
    refused("meshes.yaml", &[], "FSI FEA meshes need an SPH fluid");
    refused(
        "shaken.yaml",
        &[],
        "a frame acceleration needs an SPH fluid",
    );
    refused("unset.yaml", &[], "Unsupported");
    let unset = fluid("scenes/sph_unset.yaml", DOCUMENTED).unwrap();
    let e = unset.create(0, &|_| None).unwrap_err().to_string();
    assert!(e.contains("Missing zero_height"), "{e}");
    // Beyond the floating system.
    let entry = "    - name: ball\n      shapes:\n        - type: SPHERE\n          location: [0, 0, 0]\n          radius: 0.12\n";
    refused(
        "fluid_only.yaml",
        &[("fluid_only.yaml", entry, &entry.repeat(2))],
        "must be named once",
    );
    refused(
        "fluid_only.yaml",
        &[(
            "mbs_model.yaml",
            "      fixed: true\n      inertia:\n        moments: [1, 1, 1]\n        products: [0, 0, 0]",
            "      inertia:\n        moments: [1, 1, 1]\n        products: [2, 0, 0]",
        )],
        "invalid mass or inertia",
    );
    refused(
        "fluid_only.yaml",
        &[("fluid_only.yaml", "time_step: 2e-3", "time_step: 0")],
        "step must be positive",
    );
    let joint = |kind: &str| {
        format!(
            "  joints:\n    - name: guide\n      type: {kind}\n      body1: ball\n      body2: floor\n      \
             location: [0.05, 0, 0.3]\n      axis: [0, 0, 1]\n  bodies:\n"
        )
    };
    let bushing = joint("SPHERICAL").replace("axis: [0, 0, 1]", "bushing_data:\n        stiffness_linear: 100\n        damping_linear: 1\n        stiffness_rotational: 20\n        damping_rotational: 1");
    refused(
        "fluid_only.yaml",
        &[("mbs_model.yaml", "  bodies:\n", &bushing)],
        "bushing",
    );
    // A guided ball moves along its axis only. Both phases can still write after stepping.
    let prismatic = joint("PRISMATIC");
    let mut p = changed(
        "fluid_only.yaml",
        &[
            ("mbs_model.yaml", "  bodies:\n", &prismatic),
            ("fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"),
        ],
    )
    .unwrap();
    p.set_output_dir("run", |_| true).unwrap();
    let mut s = p.create_fsi_system(&sphere).unwrap();
    assert_eq!(p.output(0., s.get()).unwrap(), [Some(0), Some(0)]);
    for _ in 0..20 {
        s.step(2e-3).unwrap();
    }
    assert_eq!(p.output(1., s.get()).unwrap(), [Some(1), Some(1)]);
    assert_eq!(p.frames(), [2, 2]);
    let position = p
        .multibody_system(s.get())
        .unwrap()
        .body(0)
        .unwrap()
        .position;
    assert!((position.x - 0.05).abs() < 1e-3 && position.y.abs() < 1e-3);
    // Missing data and systems of another file.
    let e = p.create_fsi_system(&|_| None).unwrap_err().to_string();
    assert!(e.contains("file not found"), "{e}");
    assert!(p.multibody_system(s.get()).is_some());
    let mut other = wrapper("scenes/both.yaml", DOCUMENTED).unwrap();
    assert!(other.multibody_system(s.get()).is_none());
    let tank = other.create_fsi_system(&|_| None).unwrap();
    assert!(p.multibody_system(tank.get()).is_none());
    other.set_output_dir("run", |_| true).unwrap();
    assert!(other.output(0., s.get()).is_err());
    assert_eq!(other.frames(), [0, 0]);
    // A bad step.
    for h in [0., -1., f64::NAN, 1e300] {
        assert!(s.step(h).is_err(), "{h}");
    }
    // The bodies of a fluid file without a wrapper.
    let sph = fluid("scenes/sph.yaml", DOCUMENTED).unwrap();
    assert!(sph.create(1, &|_| None).is_err());
    let tdpf = fluid("scenes/tdpf.yaml", DOCUMENTED).unwrap();
    assert!(tdpf.create(1, &sphere).is_ok());
    for bodies in [0, 65, usize::MAX] {
        assert!(tdpf.create(bodies, &sphere).is_err(), "{bodies}");
    }
    assert!(tdpf.create(1, &|_| Some(vec![0; 64])).is_err());
    // The longest folder name of the wrapper leaves no room for the folders of its phases.
    let frames = other.output_parser(1).unwrap().clone();
    assert!(other.set_output_dir(&"d".repeat(4096), |_| true).is_err());
    assert_eq!(*other.output_parser(1).unwrap(), frames);
    assert!(other.set_output_dir(&"d".repeat(4090), |_| true).is_ok());
}

#[test]
fn a_phase_with_visualization_is_drawn() {
    // The images of the wrapper need the render flag of one of its phases.
    let shown =
        "simulation:\n  end_time: 1\nvisualization:\n  type: PRIMITIVES\n  render_fps: 50\n";
    let edit = [("mbs.yaml", "simulation:\n  end_time: 1\n", shown)];
    let mut p = changed("both.yaml", &edit).unwrap();
    assert!(p.visualization_enabled() && p.mbs_parser().visual.render);
    assert!(!p.cfd_parser().parser().visual.render);
    let set = p.set_output_dir("run", |_| true).unwrap();
    assert_eq!(set.create, ["run/images", "run/mbs", "run/fluid"]);
}

/// The C++ wrapper reads the same BEMIO file and evolves its own loads.
/// The first 28 cases keep the joint replay tolerances. The eight bushing
/// cases differentiate forces with a 1e-8 probe. Switching C++ from SparseLU
/// to SparseQR alone moves spin by up to 8.2e-9 rad/s. See parser-fsi-sea.sh.
#[test]
fn tdpf_with_sea_stack() {
    replay_sea(
        "EULER_IMPLICIT_LINEARIZED",
        include_str!("parser-fsi-sea.csv"),
    );
}

#[test]
fn tdpf_projected_euler() {
    replay_sea(
        "EULER_IMPLICIT_PROJECTED",
        include_str!("parser-fsi-sea-projected.csv"),
    );
}

#[test]
fn tdpf_hht() {
    replay_sea("HHT", include_str!("parser-fsi-sea-hht.csv"));
}

#[test]
fn tdpf_implicit_euler() {
    replay_sea(
        "EULER_IMPLICIT",
        include_str!("parser-fsi-sea-implicit.csv"),
    );
}

// The auxiliary speed equation is independent of the hydrodynamic mass.
// With alpha = -0.2 and gamma = 0.7, start from zero auxiliary acceleration.
#[test]
fn tdpf_hht_speed_history_and_reset() {
    let entry = include_str!("parser-fsi-sea.yaml")
        .split("# case ")
        .nth(11)
        .unwrap();
    let (name, block) = entry.split_once('\n').unwrap();
    assert_eq!(name, "LINEAR SPEED");
    let mut parser = changed_with(
        "fluid_only.yaml",
        &[
            (
                "mbs_model.yaml",
                "  bodies:\n",
                &format!("{block}  bodies:\n"),
            ),
            ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
            ("solver.yaml", "1e-3", "2e-3"),
            (
                "solver.yaml",
                "EULER_IMPLICIT_LINEARIZED",
                "HHT\n  use_stepsize_control: true\n  use_modified_newton: true",
            ),
        ],
        DOCUMENTED,
    )
    .unwrap();
    let CoupledSystem::Tdpf(mut coupled) = parser.create_fsi_system(&sphere).unwrap() else {
        unreachable!()
    };
    let system = &mut coupled.system;
    let (h, mut z, mut old) = (0.002, 0.3, 0.);
    let mut first = None;
    for step in 1..=20 {
        let rate = |i: i32| 0.08 + 0.8 * h * f64::from(i);
        let next = 0.8 * rate(step) + 0.2 * rate(step - 1);
        z += h * (0.3 * old + 0.7 * next);
        old = next;
        let loads = system.step(h).unwrap();
        let ball = system.bodies()[0];
        if step == 1 {
            first = Some((ball, loads));
        }
        assert!((ball.position.z - z).abs() < 1e-12, "step {step}");
    }
    system.reset();
    let loads = system.step(h).unwrap();
    assert_eq!(Some((system.bodies()[0], loads)), first);
}

#[test]
fn tdpf_implicit_euler_exhausted_newton_budget_preserves_state() {
    let mut parser = changed_with(
        "fluid_only.yaml",
        &[
            ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
            (
                "solver.yaml",
                "EULER_IMPLICIT_LINEARIZED",
                "EULER_IMPLICIT\n  max_iterations: 1",
            ),
        ],
        DOCUMENTED,
    )
    .unwrap();
    let CoupledSystem::Tdpf(mut coupled) = parser.create_fsi_system(&sphere).unwrap() else {
        unreachable!()
    };
    let system = &mut coupled.system;
    let initial = system.bodies().to_vec();
    for _ in 0..2 {
        assert!(system.step(0.002).is_none());
        assert_eq!(system.bodies(), initial);
        assert_eq!(system.time(), 0.);
    }
    // A small enough step converges at the predictor. Its first fluid
    // exchange must agree with a system whose history was reset.
    let loads = system.step(1e-8).unwrap();
    let accepted = system.bodies().to_vec();
    system.reset();
    assert_eq!(system.step(1e-8).unwrap(), loads);
    assert_eq!(system.bodies(), accepted);
}

// A revolute joint pins the center. A point one meter along world X must reach
// y = 0.2. Linearized Euler limits closure to 0.6 m/s. Projected Euler solves
// for the full rate, then takes one Newton step on sin(angle) - 0.2.
#[test]
fn floating_projection_keeps_the_velocity_solve() {
    use chrono_rs::math::Frame;
    use chrono_rs::tdpf::constraints::{FloatingLink, LockKind};
    let h = 0.002;
    for projected in [false, true] {
        let method = if projected {
            "EULER_IMPLICIT_PROJECTED"
        } else {
            "EULER_IMPLICIT_LINEARIZED"
        };
        let mut parser = changed_with(
            "fluid_only.yaml",
            &[
                ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                ("solver.yaml", "1e-3", "2e-3"),
                ("solver.yaml", "EULER_IMPLICIT_LINEARIZED", method),
            ],
            DOCUMENTED,
        )
        .unwrap();
        let CoupledSystem::Tdpf(mut coupled) = parser.create_fsi_system(&sphere).unwrap() else {
            unreachable!()
        };
        let system = &mut coupled.system;
        let start = system.bodies()[0];
        let center = Frame::new(start.position, Quat::IDENTITY);
        let arm = start.position + Vec3::X;
        let normal = Quat::ROTATE_Y_TO_Z.conjugate();
        let link = |kind, frame1, frame2| FloatingLink::Lock {
            kind,
            body1: Some(0),
            body2: None,
            frame1,
            frame2,
        };
        system
            .set_links(
                &[
                    link(LockKind::Revolute, center, center),
                    link(
                        LockKind::PointPlane,
                        Frame::new(arm, normal),
                        Frame::new(arm + 0.2 * Vec3::Y, normal),
                    ),
                ],
                0.6,
            )
            .unwrap();
        system.step(h).unwrap();
        let end = system.bodies()[0];
        let spin = if projected { 0.2 / h } else { 0.6 };
        let mut angle = h * spin;
        if projected {
            angle += (0.2 - angle.sin()) / angle.cos();
        }
        // The hinge axis is world Z. The floating state stores spin in the tilted body frame.
        let expected = Quat::from_axis_angle(Vec3::Z, angle) * start.rotation;
        assert!((end.rotation.rotate(end.angular_velocity) - Vec3::Z * spin).norm() < 1e-9);
        assert!((expected.conjugate() * end.rotation).vector().norm() < 1e-12);
        assert!((end.position - start.position).norm() < 1e-12);
    }
}

fn replay_sea(integrator: &str, csv: &str) {
    let cases = include_str!("parser-fsi-sea.yaml").split("# case ").skip(1);
    assert_eq!(cases.clone().count(), 36);
    for options in [DOCUMENTED, COMPILED] {
        // ChLoadBase::Update previously left a perturbed wrench after evaluating
        // the damping matrix. Compiled compatibility preserves that behavior.
        let mut rows = csv.lines();
        let mut historical = if integrator == "HHT" {
            include_str!("parser-fsi-sea-hht-legacy.csv")
        } else if integrator == "EULER_IMPLICIT" {
            include_str!("parser-fsi-sea-implicit-legacy.csv")
        } else {
            include_str!("parser-fsi-sea-legacy.csv")
        }
        .lines();
        let mut peak = 0.0_f64;
        for (case, entry) in cases.clone().enumerate() {
            let (name, block) = entry.split_once('\n').unwrap();
            let prefix = if block.contains("  bodies:\n") {
                block.to_owned()
            } else {
                format!("{block}  bodies:\n")
            };
            let mut parser = changed_with(
                "fluid_only.yaml",
                &[
                    ("mbs_model.yaml", "  bodies:\n", &prefix),
                    ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                    ("solver.yaml", "EULER_IMPLICIT_LINEARIZED", integrator),
                    ("solver.yaml", "1e-3", "2e-3"),
                ],
                options,
            )
            .unwrap();
            let CoupledSystem::Tdpf(mut coupled) = parser.create_fsi_system(&sphere).unwrap()
            else {
                panic!("expected TDPF for {name}")
            };
            let bushing = block.contains("bushing_data:");
            let check_reset =
                bushing || block.contains("type: DISTANCE") || block.contains("type: RSDA");
            if check_reset {
                assert!(coupled.system.set_links(&[], 0.6).is_err());
            }
            let mut first = None;
            for step in 1..=20 {
                let current = rows.next().unwrap();
                let old = if bushing {
                    historical.next().unwrap()
                } else {
                    current
                };
                let (line, other) = if options.compiled_quirks {
                    (old, current)
                } else {
                    (current, old)
                };
                let row: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
                assert_eq!(row.len(), 21);
                assert_eq!(row[..2], [case as f64, f64::from(step)]);
                let load = coupled.system.step(0.002).unwrap()[0];
                let b = &coupled.system.bodies()[0];
                if step == 1 {
                    first = Some((*b, load));
                }
                let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
                let (f, t) = (load.force, load.torque);
                let values = [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z, f.x, f.y, f.z,
                    t.x, t.y, t.z,
                ];
                for (j, (x, &y)) in values.into_iter().zip(&row[2..]).enumerate() {
                    let tol = match (bushing, j) {
                        (false, 0..=2 | 6..=9) => 1e-12,
                        (true, 0..=2) => 5e-12,
                        (true, 6..=9) => 5e-11,
                        (true, 10..=12) => 1e-8,
                        (true, 13..=15) => 2e-9,
                        _ => 1e-9,
                    };
                    // The two residual conventions separate at the final z rotation.
                    if step == 20 && j == 9 && matches!(name, "bushing_lock" | "bushing_universal")
                    {
                        let alternate: f64 = other.split(',').nth(j + 2).unwrap().parse().unwrap();
                        assert!(
                            (x - y).abs() < (x - alternate).abs(),
                            "{name} wrong damping residual"
                        );
                    }
                    let error = (x - y).abs();
                    assert!(error < tol, "{name} step {step} field {j}: {x} vs {y}");
                    peak = peak.max(error);
                }
            }
            if check_reset {
                use chrono_rs::mbs_yaml::fluid::CoupledRef;
                let system = parser
                    .multibody_system(CoupledRef::Tdpf(&coupled.system))
                    .unwrap();
                assert_eq!(system.bushing(0).is_some(), bushing);
                assert_eq!(system.torsion_count(), block.matches("type: RSDA").count());
                for id in 0..system.torsion_count() {
                    let state = system.torsion(id).unwrap().state(system.bodies()).unwrap();
                    assert!(state.into_iter().all(f64::is_finite));
                }
                let rods: Vec<_> = system
                    .load_constraint_jacobians()
                    .unwrap()
                    .into_iter()
                    .filter(|r| r.distance.is_some())
                    .collect();
                assert_eq!(rods.len(), block.matches("type: DISTANCE").count());
                for row in rods {
                    assert!(system.distance_reaction(row.joint).unwrap().is_finite());
                }
            }
            if check_reset || (1..=8).contains(&case) {
                coupled.system.reset();
                let load = coupled.system.step(0.002).unwrap()[0];
                assert_eq!(Some((coupled.system.bodies()[0], load)), first);
            }
        }
        assert!(rows.next().is_none());
        assert!(historical.next().is_none());
        eprintln!("{integrator}, 720 SEA-Stack records, peak error {peak:e}");
    }
}

/// Compare both marker wrenches and violations against ChSystemNSC/SparseLU
/// at every step. Only the external loading is prescribed on the C++ side.
#[test]
fn floating_joint_output() {
    const REACTIONS: &str = include_str!("parser-fsi-reactions.csv");
    const INPUTS: &str = include_str!("parser-fsi-loads.txt");
    let extra = include_str!("parser-fsi-joints.csv");
    let loads = include_str!("parser-fsi-joint-loads.txt");
    compare_joint_output(
        REACTIONS,
        INPUTS,
        &["LOCK", "REVOLUTE", "PRISMATIC"],
        &[6, 5, 5],
        false,
    );
    compare_joint_output(
        extra,
        loads,
        &[
            "SPHERICAL",
            "CYLINDRICAL",
            "POINT_LINE",
            "POINT_PLANE",
            "UNIVERSAL",
        ],
        &[3, 4, 2, 1, 4],
        true,
    );
}

fn guide_output(frame: &str) -> Vec<f64> {
    frame
        .lines()
        .take(3)
        .flat_map(|line| line.split_once(':').unwrap().1.split_whitespace())
        .filter(|x| *x != "|")
        .map(|x| x.parse().unwrap())
        .collect()
}

fn compare_joint_output(
    records: &str,
    loads: &str,
    kinds: &[&str],
    counts: &[usize],
    compare_state: bool,
) {
    let mut rows = records.lines();
    let mut inputs = loads.split_whitespace().map(|x| x.parse::<f64>().unwrap());
    for case in 0..2 * kinds.len() {
        let kind = kinds[case % kinds.len()];
        let count = counts[case % kinds.len()];
        let (a, b) = if case < kinds.len() {
            ("ball", "floor")
        } else {
            ("floor", "ball")
        };
        let axes = if kind == "UNIVERSAL" {
            "axis1: [1, 0, 0]\n      axis2: [0, 1, 0]"
        } else {
            "axis: [0, 0, 1]"
        };
        let block = format!("  joints:\n    - name: guide\n      type: {kind}\n      body1: {a}\n      body2: {b}\n      location: [0.1, 0, 0.3]\n      {axes}\n  bodies:\n");
        let mut p = changed(
            "fluid_only.yaml",
            &[
                ("mbs_model.yaml", "  bodies:\n", &block),
                ("fluid_only.yaml", "mbs_quiet.yaml", "mbs.yaml"),
                ("mbs.yaml", "fps: 25", "fps: 500"),
            ],
        )
        .unwrap();
        p.set_output_dir("run", |_| true).unwrap();
        let mut s = p.create_fsi_system(&sphere).unwrap();
        assert_eq!(p.output(0., s.get()).unwrap(), [Some(0), Some(0)]);
        let mut samples = Vec::new();
        for step in 1..=20 {
            let CoupledSystem::Tdpf(tdpf) = &mut s else {
                panic!("a TDPF system")
            };
            let system = &mut tdpf.system;
            if !compare_state && case == 0 && step == 1 {
                for &m in system.model().added_mass_row(0).unwrap() {
                    assert!((m - inputs.next().unwrap()).abs() < 1e-12);
                }
            }
            let load = system.step(0.002).unwrap()[0];
            let (f, t) = (load.force, load.torque);
            for x in [f.x, f.y, f.z, t.x, t.y, t.z] {
                assert!((x - inputs.next().unwrap()).abs() < 1e-9);
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row[..2], [case as f64, f64::from(step)]);
            assert_eq!(row.len(), if compare_state { 33 } else { 20 });
            if compare_state {
                let b = &system.bodies()[0];
                let (p, v, q, w) = (b.position, b.velocity, b.rotation, b.angular_velocity);
                let state = [
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
                ];
                for (j, (x, &y)) in state.into_iter().zip(&row[20..]).enumerate() {
                    let tol = if matches!(j, 3..=5 | 10..=12) {
                        1e-9
                    } else {
                        1e-12
                    };
                    assert!(
                        (x - y).abs() < tol,
                        "{kind} order {case} step {step} field {j}: {x} vs {y}"
                    );
                }
            }
            samples.push(row);
            if step == 1 {
                assert!(system.step(0.).is_none());
            }
            assert_eq!(
                p.output(f64::from(step) / 500., s.get()).unwrap()[0],
                Some(step)
            );
        }
        let CoupledSystem::Tdpf(tdpf) = &mut s else {
            unreachable!()
        };
        tdpf.system.reset();
        assert_eq!(p.output(21. / 500., s.get()).unwrap()[0], Some(21));
        let (_, data) = p.mbs_parser().output_file().unwrap().unwrap();
        let text = String::from_utf8(data).unwrap();
        let frames: Vec<_> = text.split("Joint 1 'guide'\n").skip(1).collect();
        assert_eq!(frames.len(), 22);
        for (step, frame) in frames.iter().enumerate() {
            let actual = guide_output(frame);
            assert_eq!(actual.len(), 12 + count);
            if step == 0 || step == 21 {
                assert_eq!(actual[..12], [0.; 12]);
                continue;
            }
            let row = &samples[step - 1];
            for (k, (&x, &y)) in actual.iter().zip(&row[2..]).enumerate() {
                // ChOutputASCII prints six significant digits.
                let bound = if k < 12 {
                    1e-9 + 5e-6 * y.abs()
                } else {
                    1e-12 + 5e-6 * y.abs()
                };
                assert!(
                    (x - y).abs() <= bound,
                    "case {case} step {step} col {k}: {x} vs {y}"
                );
            }
        }
    }
    assert!(inputs.next().is_none() && rows.next().is_none());
}

// The SPH and multibody step is 100 µs. Each 250 µs exchange has a shorter
// final substep and must sample the actuator on all three MBD substeps.
#[test]
fn sph_motors_follow_multibody_time() {
    replay_drives(include_str!("parser-fsi-motors.csv"), false);
}

#[test]
fn sph_commands_follow_multibody_time() {
    replay_drives(include_str!("parser-fsi-commands.csv"), true);
}

fn replay_drives(csv: &str, controlled: bool) {
    let rows: Vec<Vec<f64>> = csv
        .lines()
        .map(|r| r.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    let (kinds, steps) = if controlled { (8, 5) } else { (6, 3) };
    assert_eq!(rows.len(), kinds * steps);
    let model = "motor_model.yaml";
    let source = scene(model).unwrap();
    let motors = &source[source.find("  motors:").unwrap()..];
    for (kind, amplitude) in ["0.0001", "0.08", "30", "0.001", "1.5", "0.2", "30", "0.2"]
        .into_iter()
        .take(kinds)
        .enumerate()
    {
        let mut parser = if kind < 6 {
            changed("motor.yaml", &[
                (model, "LINEAR", if kind < 3 { "LINEAR" } else { "ROTATION" }),
                (model, "POSITION", ["POSITION", "SPEED", "FORCE"][kind % 3]),
                if controlled { (model, "SINE", "CONTROLLER") } else { (model, "0.0001", amplitude) },
            ])
        } else {
            let params = if kind==6 {
                "FORCE\n      body: ball\n      local_load: false\n      point: [0, 0, 0]\n      local_point: true"
            } else {
                "TORQUE\n      body: ball\n      local_load: true"
            };
            changed("motor.yaml", &[(model,motors,&format!("  load_controllers:\n    - name: push\n      type: {params}\n"))])
        }.unwrap();
        let mut system = parser.create_fsi_system(&|_| None).unwrap();
        let CoupledSystem::Sph(s) = &mut system else {
            panic!("expected SPH")
        };
        assert_eq!(s.fsi.step_sizes(), (1e-4, 1e-4));
        s.fsi.set_compiled_quirks(controlled);
        let before = s.fsi.clone();
        assert_eq!(s.set_actuation("push", 0.), None);
        assert_eq!(s.set_load("drive", Vec3::ZERO), None);
        assert_eq!(s.set_load("push", Vec3::new(0., 0., f64::NAN)), None);
        assert_eq!(s.set_actuation("drive", f64::INFINITY), None);
        if !controlled {
            assert_eq!(s.set_actuation("drive", 1.), None);
        }
        assert_eq!(before, s.fsi);
        let amplitude: f64 = amplitude.parse().unwrap();
        for step in 0..steps {
            if controlled && step != 3 {
                let value = [0., amplitude, -0.5 * amplitude, 0., 0.][step];
                if kind < 6 {
                    s.set_actuation("drive", value).unwrap();
                } else {
                    s.set_load("push", Vec3::new(0., 0., value)).unwrap();
                }
            }
            s.fsi.step(&mut s.system, s.step).unwrap();
            let b = s.system.body(s.bodies[0].1).unwrap();
            let fz = s.fsi.body_load(0).unwrap().0.z;
            let actual = [
                s.system.time(),
                b.position.z,
                b.velocity.z,
                b.orientation.z,
                b.angular_velocity.z,
                fz,
            ];
            let row = &rows[steps * kind + step];
            assert_eq!(&row[..2], &[kind as f64, (step + 1) as f64]);
            assert_eq!(row.len(), 8);
            for (j, x) in actual.into_iter().enumerate() {
                let delta = (x - row[j + 2]).abs();
                let bound = [1e-15, 1e-10, 1e-8, 1e-10, 1e-8, 1e-6][j];
                assert!(
                    delta < bound,
                    "kind {kind} step {step} col {j}: {x} vs {}",
                    row[j + 2]
                );
            }
        }
        if kind == 6 {
            // Immediate force in the default mode contributes an extra 100 µs of impulse.
            let mut system = parser.create_fsi_system(&|_| None).unwrap();
            let CoupledSystem::Sph(fresh) = &mut system else {
                unreachable!()
            };
            fresh.fsi.step(&mut fresh.system, fresh.step).unwrap();
            let mut driven = fresh.clone();
            driven.set_load("push", Vec3::Z * amplitude).unwrap();
            assert_ne!(driven.fsi, fresh.fsi);
            driven.fsi.step(&mut driven.system, driven.step).unwrap();
            let vz = driven.system.body(driven.bodies[0].1).unwrap().velocity.z;
            assert!((vz - rows[steps * kind + 1][4] - amplitude * 1e-4 / 3.5).abs() < 1e-8);
        }
        if kind == 3 {
            // Remove the motor joint: a staged command must fail atomically.
            assert!(s.system.remove_joint(0));
            let before = (s.fsi.clone(), motion(&s.system), s.system.time());
            assert!(s.fsi.step(&mut s.system, s.step).is_err());
            assert_eq!(s.fsi, before.0);
            assert_eq!(motion(&s.system), before.1);
            assert_eq!(s.system.time(), before.2);
        }
    }
}

/// The C++ host parser transforms the OBJ and its interior seed, creates BCE
/// markers, and removes embedded fluid before returning either position list.
#[test]
fn rigid_mesh_markers_and_pruning() {
    let load = |obj: &str| {
        FsiParser::load(
            &scene("mesh.yaml").unwrap(),
            &|name| match name {
                "scenes/./cuboid.obj" => Some(obj.to_owned()),
                _ => scene(name),
            },
            "scenes",
            &|_| true,
            DOCUMENTED,
        )
        .unwrap()
    };
    let obj = scene("cuboid.obj").unwrap();
    let mut parser = load(&obj);
    let CoupledSystem::Sph(system) = parser.create_fsi_system(&|_| None).unwrap() else {
        panic!("expected SPH")
    };
    let state = system.fsi.fluid().state();
    assert_eq!(system.removed, [92]);
    for (group, code) in [(0, -1.), (1, 1.)] {
        let mut expected = Vec::new();
        for line in include_str!("parser-fsi-mesh.csv").lines() {
            let mut parts = line.split(',');
            if parts.next().unwrap().parse::<usize>().unwrap() == group {
                let mut next = || parts.next().unwrap().parse::<f64>().unwrap();
                expected.push(Vec3::new(next(), next(), next()));
            }
        }
        let mut actual: Vec<_> = state
            .position
            .iter()
            .zip(&state.rho_pres_mu)
            .filter_map(|(&p, m)| (m[3] == code).then_some(p))
            .collect();
        // The C++ grid comes from an unordered set.
        let key = |p: &Vec3| [p.x, p.y, p.z].map(|x| (x * 1e9).round() as i64);
        expected.sort_by_key(key);
        actual.sort_by_key(key);
        assert_eq!(actual.len(), expected.len(), "group {group}");
        for (p, q) in actual.iter().zip(expected) {
            assert!((*p - q).norm() < 1e-13, "{p:?}, expected {q:?}");
        }
    }
    for bad in ["bad obj", obj.split("f 1 2").next().unwrap()] {
        let err = load(bad).create_fsi_system(&|_| None).unwrap_err();
        assert!(err.reason.contains("mesh"), "{err}");
    }
}

// Host ChParserFsiYAML and SPH, using a sphere and transformed closed OBJ on one body.
#[test]
fn compound_mesh_exchange() {
    let rows = include_str!("parser-fsi-compound.csv")
        .lines()
        .collect::<Vec<_>>();
    assert_eq!(rows.len(), 40);
    for options in [DOCUMENTED, COMPILED] {
        for (rates, block) in [
            "moving", "both", "linear", "spin", "rest", "tensor", "rotated",
        ]
        .into_iter()
        .zip(rows.as_chunks::<5>().0)
        {
            let mut model = scene("mbs_model.yaml").unwrap();
            let scene_name = if rates == "rotated" {
                "centered.yaml"
            } else {
                "compound.yaml"
            };
            if matches!(rates, "tensor" | "rotated") {
                model = model.replace("products: [0, 0, 0]", "products: [0.001, 0.002, -0.003]");
                if rates == "rotated" {
                    model = model.replace(
                        "    - name: ball\n",
                        "    - name: ball\n      com:\n        orientation: [45, 0, 0]\n",
                    );
                }
            } else if rates != "moving" {
                model = model.replace(
                    "    - name: ball\n",
                    "    - name: ball\n      fixed: true\n",
                );
            }
            if matches!(rates, "spin" | "rest") {
                model = model.replace("      initial_linear_velocity: [0.1, 0, -0.2]\n", "");
            }
            if matches!(rates, "linear" | "rest") {
                model = model.replace("      initial_angular_velocity: [0, 0, 1]\n", "");
            }
            let mut parser = FsiParser::load(
                &scene(scene_name).unwrap(),
                &|name| match name {
                    "mbs_model.yaml" => Some(model.clone()),
                    _ => scene(name.strip_prefix("scenes/./").unwrap_or(name)),
                },
                "scenes",
                &|_| true,
                options,
            )
            .unwrap();
            parser.set_output_dir("run", |_| true).unwrap();
            let CoupledSystem::Sph(mut s) = parser.create_fsi_system(&|_| None).unwrap() else {
                panic!("expected SPH")
            };
            for (i, row) in block.iter().enumerate() {
                s.fsi.step(&mut s.system, s.step).unwrap();
                let expected: Vec<f64> = row.split(',').map(|v| v.parse().unwrap()).collect();
                let fluid = s.fsi.fluid();
                let n = fluid.num_body_markers(0).unwrap();
                assert_eq!(expected.len(), 23);
                assert_eq!(
                    &expected[..3],
                    &[(i + 1) as f64, n as f64, fluid.num_fluid() as f64]
                );
                assert!((s.system.time() - expected[3]).abs() < 1e-15);
                let body = s.system.body(s.bodies[0].1).unwrap();
                let q = s.com_rotation(s.bodies[0].1).unwrap();
                if i == 0 {
                    let state = chrono_rs::mbs_yaml::fluid::CoupledRef::Sph(&s);
                    parser.output(s.system.time(), state).unwrap();
                    let (_, bytes) = parser.mbs_parser().output_file().unwrap().unwrap();
                    let text = std::str::from_utf8(&bytes).unwrap();
                    let line = text
                        .split_once("'ball'\n")
                        .unwrap()
                        .1
                        .lines()
                        .next()
                        .unwrap();
                    let com: Vec<_> = line
                        .split_once('|')
                        .unwrap()
                        .1
                        .split_whitespace()
                        .map(|x| x.parse::<f64>().unwrap())
                        .collect();
                    assert_eq!(com.len(), 4);
                    // The ASCII writer uses six significant digits.
                    for (actual, want) in com.iter().zip(&expected[4..8]) {
                        assert!((actual - want).abs() <= 5e-7);
                    }
                }
                let (force, torque) = s.fsi.body_load(0).unwrap();
                for (actual, want) in [q.w, q.x, q.y, q.z].into_iter().zip(&expected[4..8]) {
                    assert!((actual - want).abs() < 1e-10);
                }
                for ((v, limit), want) in [
                    (body.position, 1e-10),
                    (body.velocity, 1e-8),
                    (body.angular_velocity, 1e-8),
                    (force, 1e-6),
                    (torque, 1e-6),
                ]
                .into_iter()
                .zip(expected[8..].as_chunks::<3>().0)
                {
                    for (actual, target) in [v.x, v.y, v.z].into_iter().zip(want) {
                        assert!(
                            (actual - target).abs() < limit,
                            "row {i}: {actual} vs {target}"
                        );
                    }
                }
            }
        }
    }
}

// The FSI wrapper, not either child participant, selects the accelerating frame.
#[test]
fn nested_frames() {
    use chrono_rs::math::Frame;
    use chrono_rs::mbs_yaml::build::Model;
    let frame = |yaml: &str, axis: &str, value| {
        yaml.replace("simulation:\n", &format!("simulation:\n  frame_acceleration:\n    direction: [{axis}]\n    function:\n      type: CONSTANT\n      value: {value}\n"))
    };
    let rows = include_str!("parser-fsi-compound.csv")
        .lines()
        .collect::<Vec<_>>();
    // Potential flow ignores the child too. Its own outer frame stays unsupported.
    let child = frame("simulation:\n", "0, 1, 0", 4);
    let advance = |simulation: &str| {
        let mut p = changed(
            "fluid_only.yaml",
            &[("mbs_quiet.yaml", "simulation:", simulation)],
        )
        .unwrap();
        let mut s = p.create_fsi_system(&sphere).unwrap();
        s.step(2e-3).unwrap();
        p.multibody_system(s.get())
            .unwrap()
            .body(0)
            .unwrap()
            .velocity
    };
    assert_eq!(advance("simulation:"), advance(&child));

    let wrapper = scene("compound.yaml").unwrap();
    for (yaml, block) in [
        (&wrapper, &rows[..5]),
        (&frame(&wrapper, "1, 0, 0", 2), &rows[35..]),
    ] {
        for options in [DOCUMENTED, COMPILED] {
            let mut parser = FsiParser::load(
                yaml,
                &|name| match name {
                    "mbs.yaml" => Some(frame(&scene(name)?, "0, 1, 0", 4)),
                    "sph.yaml" => Some(frame(
                        &scene(name)?.replace("0, 0, -5", "0, 0, -9"),
                        "0, 0, 1",
                        3,
                    )),
                    _ => scene(name.strip_prefix("scenes/./").unwrap_or(name)),
                },
                "scenes",
                &|_| true,
                options,
            )
            .unwrap();
            let CoupledSystem::Sph(built) = parser.create_fsi_system(&|_| None).unwrap() else {
                panic!("expected SPH")
            };
            let description = parser.description();
            let direct = description.sph_system().unwrap();
            // Standalone construction still declines to simulate the child frame.
            let error = Model::build(description.mbs.clone(), Frame::IDENTITY, "").unwrap_err();
            assert_eq!(error.name, "frame_acceleration");
            for mut s in [*built, direct] {
                for line in block {
                    let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
                    s.fsi.step(&mut s.system, s.step).unwrap();
                    let body = s.system.body(s.bodies[0].1).unwrap();
                    let (force, _) = s.fsi.body_load(0).unwrap();
                    for (v, start, limit) in [
                        (body.position, 8, 1e-10),
                        (body.velocity, 11, 1e-8),
                        (force, 17, 1e-6),
                    ] {
                        for (x, target) in [v.x, v.y, v.z].into_iter().zip(&row[start..]) {
                            assert!((x - target).abs() < limit, "{x} vs {target}");
                        }
                    }
                }
            }
        }
    }
}

/// Host SPH + ChParserFsiYAML, including the load on the anchored node. Compare
/// absolute errors in SI, allowing for MINRES vs direct solve and differentiation
/// over 1e-4 s in the fluid update.
#[test]
fn cable_exchange() {
    let mut rows = include_str!("parser-fsi-cable.csv").lines();
    let base = scene("cable.yaml").unwrap();
    assert!(FsiParser::load(
        &base.replace("STAR", "UNKNOWN"),
        &scene,
        "scenes",
        &|_| true,
        DOCUMENTED,
    )
    .is_err());
    for pattern in ["STAR", "FULL"] {
        // Preserve STAR. Match the FULL section to the three-spacing fluid width.
        let read = |name: &str| {
            let text = scene(name)?;
            Some(if pattern == "FULL" && name == "cable_mbs_model.yaml" {
                text.replace("diameter: 0.02", "diameter: 0.15")
            } else {
                text
            })
        };
        let load =
            |yaml: &str| FsiParser::load(yaml, &read, "scenes", &|_| true, DOCUMENTED).unwrap();
        for remove in [false, true] {
            for checked in [false, true] {
                if pattern == "FULL" && !remove && checked {
                    // The C++ generator checks these defaults against the explicit settings.
                    let defaults = base
                        .lines()
                        .filter(|line| {
                            !["bce_pattern_1D:", "remove_center:", "check_embedded:"]
                                .iter()
                                .any(|key| line.contains(key))
                        })
                        .collect::<Vec<_>>()
                        .join("\n");
                    replay_cable(&mut load(&defaults), checked, &mut rows.clone());
                }
                let yaml = base
                    .replace("STAR", pattern)
                    .replace("remove_center: false", &format!("remove_center: {remove}"))
                    .replace(
                        "check_embedded: false",
                        &format!("check_embedded: {checked}"),
                    );
                replay_cable(&mut load(&yaml), checked, &mut rows);
            }
        }
        if pattern == "FULL" {
            for mode in ["NONE", "AVERAGE"] {
                let yaml = scene("cable_shaking.yaml")
                    .unwrap()
                    .replace("node_directions: NONE", &format!("node_directions: {mode}"));
                replay_cable(&mut load(&yaml), true, &mut rows);
            }
        }
    }
    for name in ["pair.yaml", "trio.yaml", "subset.yaml"] {
        for mode in ["NONE", "AVERAGE"] {
            let mut parser = changed(
                name,
                &[(
                    name,
                    "node_directions: NONE",
                    &format!("node_directions: {mode}"),
                )],
            )
            .unwrap();
            replay_cable(&mut parser, false, &mut rows);
        }
    }
    // A refused binding must not publish a partially registered model.
    let mut parser = changed("trio.yaml", &[]).unwrap();
    let system = parser.create_fsi_system(&|_| None).unwrap();
    assert!(parser.multibody_system(system.get()).is_some());
    for edit in [
        ("pair.yaml", "name: short", "name: cable"),
        ("pair.yaml", "fsi_meshes:", "fsi_meshes:\n    - name: cable"),
        ("pair_model.yaml", "[0.12, 0, 0.06]", "[0, 0, 0.06]"),
        ("trio.yaml", "name: cable", "name: short"),
        ("trio.yaml", "name: cable", "name: missing"),
        ("trio_model.yaml", "[-0.12, 0, 0.06]", "[0.12, -0.0, 0.06]"),
    ] {
        let name = if edit.0.starts_with("pair") {
            "pair.yaml"
        } else {
            "trio.yaml"
        };
        let mut invalid = changed(name, &[edit]).unwrap();
        let error = invalid.create_fsi_system(&|_| None).unwrap_err();
        assert!(error.reason.contains("FSI meshes"), "{error}");
        assert!(invalid.multibody_system(system.get()).is_none());
    }
    assert!(rows.next().is_none());
    for (from, to) in [
        ("node_directions: NONE", "node_directions: EXACT"),
        ("name: cable", "name: missing"),
    ] {
        let mut parser = FsiParser::load(
            &base.replace(from, to),
            &scene,
            "scenes",
            &|_| true,
            DOCUMENTED,
        )
        .unwrap();
        let error = parser.create_fsi_system(&|_| None).unwrap_err();
        assert!(error.reason.contains("FSI meshes"), "{error}");
    }
}

#[test]
fn unmatched_cable_names() {
    let load = |text: &str| FsiParser::load(text, &scene, "scenes", &|_| true, COMPILED).unwrap();
    let missing = "    - name: missing\n";
    let only_missing = scene("compound.yaml").unwrap().replace(
        "simulation:",
        &format!("  fsi_meshes:\n{missing}simulation:"),
    );
    let mut parser = FsiParser::load(
        &only_missing,
        &|name| scene(name.strip_prefix("scenes/./").unwrap_or(name)),
        "scenes",
        &|_| true,
        COMPILED,
    )
    .unwrap();
    let CoupledSystem::Sph(mut rigid) = parser.create_fsi_system(&|_| None).unwrap() else {
        panic!("expected SPH")
    };
    assert!(rigid.fsi.nodes().is_empty());
    for line in include_str!("parser-fsi-compound.csv").lines().take(5) {
        rigid.fsi.step(&mut rigid.system, rigid.step).unwrap();
        let force = rigid.fsi.body_load(0).unwrap().0;
        for (actual, expected) in [force.x, force.y, force.z]
            .into_iter()
            .zip(line.split(',').skip(17))
        {
            assert!((actual - expected.parse::<f64>().unwrap()).abs() < 1e-6);
        }
    }
    let base = scene("subset.yaml").unwrap();
    let mut rows = include_str!("parser-fsi-cable.csv").lines();
    rows.nth(323).unwrap();
    for mode in ["NONE", "AVERAGE"] {
        let yaml = base.replace("node_directions: NONE", &format!("node_directions: {mode}"));
        for before in ["    - name: port", "    - name: short", "simulation:"] {
            let mut parser = load(&yaml.replace(before, &format!("{missing}{before}")));
            assert_eq!(parser.description().meshes.len(), 3);
            assert!(parser
                .description()
                .notes
                .iter()
                .any(|n| n.contains("No FEA mesh with name 'missing'")));
            replay_cable(&mut parser, false, &mut rows.clone());
        }
        rows.nth(29).unwrap();
    }
    assert!(rows.next().is_none());
    let absent = scene("cable.yaml")
        .unwrap()
        .replace("name: cable", "name: absent");
    let description = load(&absent).description().clone();
    assert!(description.sph_system().is_err());
    let mut p = FsiParser::new(description, COMPILED);
    let CoupledSystem::Sph(s) = p.create_fsi_system(&|_| None).unwrap() else {
        panic!("expected SPH")
    };
    assert!(s.fsi.nodes().is_empty());
    for yaml in [
        base.replace(
            "simulation:",
            &format!("{missing}    - name: port\nsimulation:"),
        ),
        absent.replace("node_directions: NONE", "node_directions: EXACT"),
        scene("meshes.yaml").unwrap(),
    ] {
        let mut p = load(&yaml);
        assert!(p.create_fsi_system(&sphere).is_err());
        assert!(p
            .multibody_system(chrono_rs::mbs_yaml::fluid::CoupledRef::Sph(&s))
            .is_none());
    }
}

// The one-iteration histories distinguish the last finite iterate
// from a converged direct solve.
#[test]
fn cable_krylov_matrix() {
    let mut rows = include_str!("parser-fsi-cable-krylov.csv").lines();
    for step in ["1e-4", "5e-5"] {
        let yaml = scene("cable.yaml").unwrap().replace("1e-4", step);
        for method in ["MINRES", "GMRES"] {
            for iterations in [2000, 1] {
                for diagonal in [true, false] {
                    let read = |name: &str| {
                        let text = scene(name)?;
                        Some(if name == "cable_mbs_solver.yaml" {
                            text.replace("MINRES", method)
                                .replace(
                                    "max_iterations: 2000",
                                    &format!("max_iterations: {iterations}"),
                                )
                                .replace(
                                    "enable_diagonal_preconditioner: true",
                                    &format!("enable_diagonal_preconditioner: {diagonal}"),
                                )
                        } else {
                            text
                        })
                    };
                    let mut parser =
                        FsiParser::load(&yaml, &read, "scenes", &|_| true, DOCUMENTED).unwrap();
                    replay_cable(&mut parser, false, &mut rows);
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn cable_solver_scope() {
    use chrono_rs::mbs_yaml::description::SolverType;

    for kind in [SolverType::Minres, SolverType::Gmres] {
        let read = |name: &str| {
            let text = scene(name)?;
            Some(if name == "cable_mbs_solver.yaml" {
                text.replace("MINRES", kind.name())
            } else {
                text
            })
        };
        let yaml = scene("cable.yaml").unwrap();
        let mut parser = FsiParser::load(&yaml, &read, "scenes", &|_| true, DOCUMENTED).unwrap();
        let original = parser.description().mbs.sim.solver.clone();
        assert_eq!(original.kind, kind);
        assert_eq!(original.max_iterations, 2000);
        for (warm, limit, tolerance) in [
            (true, 2000, 1e-12),
            (false, 0, 1e-12),
            (false, -1, 1e-12),
            (false, 100_001, 1e-12),
            (false, 2000, -1.),
            (false, 2000, f64::NAN),
        ] {
            let mut invalid = parser.description().clone();
            invalid.mbs.sim.solver.warm_start = warm;
            invalid.mbs.sim.solver.max_iterations = limit;
            invalid.mbs.sim.solver.tolerance = tolerance;
            assert!(invalid.sph_system().is_err());
        }
        let mut direct = parser.description().sph_system().unwrap();
        direct.fsi.step(&mut direct.system, direct.step).unwrap();
        let mut rows = include_str!("parser-fsi-cable.csv").lines();
        replay_cable(&mut parser, false, &mut rows);
        assert_eq!(parser.description().mbs.sim.solver, original);
    }
}

fn replay_cable(parser: &mut FsiParser, checked: bool, rows: &mut std::str::Lines<'_>) {
    let CoupledSystem::Sph(mut s) = parser.create_fsi_system(&|_| None).unwrap() else {
        panic!("expected SPH")
    };
    let cables = s.fsi.interface().meshes_1d().len();
    let subset = cables < parser.description().mbs.fea_beams.len();
    let short_nodes = 2 * (cables - 1);
    let group = if subset {
        4.
    } else if cables > 1 {
        cables as f64
    } else {
        f64::from(checked)
    };
    for step in 0..=5 {
        if step > 0 {
            s.fsi.step(&mut s.system, s.step).unwrap();
        }
        let count = s
            .fsi
            .fluid()
            .state()
            .rho_pres_mu
            .iter()
            .filter(|r| r[3] > 0.)
            .count();
        assert_eq!(
            s.fsi.nodes().len(),
            if subset { 4 } else { short_nodes + 3 }
        );
        for (j, (n, f)) in s.fsi.nodes().iter().zip(s.fsi.node_forces()).enumerate() {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(
                row[..5],
                [
                    group,
                    step as f64,
                    j as f64,
                    count as f64,
                    s.fsi.fluid().num_fluid() as f64
                ]
            );
            for ((v, tol), want) in [(n.pos, 1e-12), (n.vel, 1e-9), (f, 1e-7)]
                .into_iter()
                .zip(row[5..].as_chunks::<3>().0)
            {
                for (got, expected) in [v.x, v.y, v.z].into_iter().zip(want) {
                    assert!(
                        (got - expected).abs() < tol,
                        "step {step} node {j}: {got} vs {expected}"
                    );
                }
            }
            // Dedicated FSI accumulators leave the user's nodal load untouched.
            // The subset registers beams 2 and 1 and leaves beam 0 uncoupled.
            let (mesh, local) = if subset {
                (2 - j / 2, j % 2)
            } else if j < short_nodes {
                (1 + j / 2, j % 2)
            } else {
                (0, j - short_nodes)
            };
            assert_eq!(s.system.mesh(mesh).unwrap().force(local), Some([0.; 3]));
        }
        if subset {
            // Read the free end of the uncoupled beam from the multibody system.
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(
                row[..5],
                [
                    5.,
                    step as f64,
                    0.,
                    count as f64,
                    s.fsi.fluid().num_fluid() as f64
                ]
            );
            let (q, v) = s.system.mesh(0).unwrap().node(0).unwrap();
            for (got, want, tol) in [
                (&q[..3], &row[5..8], 1e-12),
                (&v[..3], &row[8..11], 1e-9),
                (&q[3..], &row[11..], 1e-12),
            ] {
                for (x, y) in got.iter().zip(want) {
                    assert!((x - y).abs() < tol, "uncoupled step {step}: {x} vs {y}");
                }
            }
        }
    }
    let nodes = s.fsi.nodes().to_vec();
    assert!(!s.fsi.set_nodes(&nodes));
    let loads = s.fsi.node_forces();
    assert!(s.fsi.step(&mut s.system, 1e9).is_err());
    assert_eq!(s.fsi.nodes(), nodes);
    assert_eq!(s.fsi.node_forces(), loads);
}

// Independent grid check for #773. The current C++ host prunes according to the
// last cable's marker settings, so affected orders are not reference replays.
#[test]
fn cable_pruning_uses_each_surface_settings() {
    use std::collections::BTreeSet;
    // The short STAR cable snaps to (2, 0, z), z=1..5, in units of 0.05 m.
    let mut expected = BTreeSet::new();
    for x in -4_i32..=4 {
        for y in -4_i32..=4 {
            for z in 0..=8 {
                if !(1..=5).contains(&z) || (x - 2).abs() + y.abs() > 1 {
                    expected.insert([x, y, z]);
                }
            }
        }
    }
    let pair = scene("pair.yaml").unwrap();
    let (head, rest) = pair.split_once("  fsi_meshes:").unwrap();
    let (_, tail) = rest.split_once("simulation:").unwrap();
    for mode in ["NONE", "AVERAGE"] {
        let head = head.replace("node_directions: NONE", &format!("node_directions: {mode}"));
        for (short_center_removed, long_center_removed, pattern, markers) in [
            (true, false, "STAR", 55),
            (true, true, "STAR", 48),
            (false, false, "STAR", 60),
            (false, true, "STAR", 53),
            (true, true, "FULL", 76),
            (false, true, "FULL", 81),
        ] {
            let short = format!("\n    - name: short\n      bce_pattern_1D: STAR\n      remove_center: {short_center_removed}\n      check_embedded: true");
            let long = format!("\n    - name: cable\n      bce_pattern_1D: {pattern}\n      remove_center: {long_center_removed}\n      check_embedded: false");
            for order in [format!("{short}{long}"), format!("{long}{short}")] {
                let yaml = format!("{head}  fsi_meshes:{order}\nsimulation:{tail}");
                let mut parser =
                    FsiParser::load(&yaml, &scene, "scenes", &|_| true, DOCUMENTED).unwrap();
                let CoupledSystem::Sph(s) = parser.create_fsi_system(&|_| None).unwrap() else {
                    panic!("expected SPH")
                };
                let fluid = s.fsi.fluid();
                let state = fluid.state();
                assert_eq!(fluid.num_fluid(), 704);
                assert_eq!(
                    state.rho_pres_mu.iter().filter(|r| r[3] > 0.).count(),
                    markers
                );
                let cells: BTreeSet<_> = state
                    .position
                    .iter()
                    .zip(&state.rho_pres_mu)
                    .filter(|(_, r)| r[3] == -1.)
                    .map(|(p, _)| [p.x, p.y, p.z].map(|x| (x / 0.05).round() as i32))
                    .collect();
                assert_eq!(cells, expected);
            }
        }
    }
}

/// A damper on a fixed wet body reads its stored rate: a rate of 0.1 m/s towards a
/// payload adds 40 N s/m times 0.1 m/s on the payload of 1 kg.
#[test]
fn fixed_wet_damper_end() {
    let scene = scene("mbs_model.yaml").unwrap();
    let original = &scene[scene.find("  bodies:").unwrap()..scene.find("      mass: 3.5").unwrap()];
    for options in [DOCUMENTED, COMPILED] {
        let velocity = |rate: &str| {
            let block = format!(
                "  tsdas:\n    - name: damper\n      type: TSDA\n      body1: ball\n      body2: payload\n      point1: [0.05, 0, 0.3]\n      point2: [0.05, 0, 0.8]\n      free_length: 0.5\n      spring_coefficient: 0\n      damping_coefficient: 40\n  bodies:\n    - name: payload\n      location: [0.05, 0, 0.8]\n      mass: 1\n      inertia:\n        moments: [0.1, 0.1, 0.1]\n    - name: ball\n      location: [0.05, 0, 0.3]\n      fixed: true\n      initial_linear_velocity: [0, 0, {rate}]\n"
            );
            let mut parser = changed_with(
                "fluid_only.yaml",
                &[
                    ("mbs_model.yaml", original, &block),
                    ("solver.yaml", "BARZILAI_BORWEIN", "SPARSE_LU"),
                    ("solver.yaml", "1e-3", "2e-3"),
                ],
                options,
            )
            .unwrap();
            let CoupledSystem::Tdpf(mut t) = parser.create_fsi_system(&sphere).unwrap() else {
                panic!("expected TDPF")
            };
            t.system.step(0.002).unwrap();
            t.system.bodies()[1].velocity.z
        };
        let gain = velocity("0.1") - velocity("0");
        assert!((gain - 0.008).abs() < 1e-9, "{gain}");
    }
}
