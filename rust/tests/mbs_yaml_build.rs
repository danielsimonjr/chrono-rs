//! Models of data/yaml/mbs, built from their YAML files and stepped, against the real
//! ChParserMbsYAML with ChSystem (src/tests/rust/mbs-yaml-build.sh).
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    mbs_yaml::{description::MbsDescription, Model, Part},
};
use std::collections::BTreeMap;

/// Absolute tolerance on positions and rotations, and on velocities unless listed in
/// [`VELOCITY_GAPS`], as for the slider-crank: the same linearized implicit Euler step
/// with 100 Barzilai-Borwein iterations.
const TOLERANCE: f64 = 2e-11;

/// Velocity bounds of the models that do not match at [`TOLERANCE`], with the largest
/// error measured. The cylindrical joint has one sample of 4.4e-11 in the driven
/// velocity at step 340 and about 1e-12 elsewhere: the 100 iterations stop short of
/// convergence (the C++ trajectory itself moves by 6.9e-11 with 3000 iterations) and
/// the rounding of the two solvers differs.
const VELOCITY_GAPS: [(&str, f64); 1] = [("cylindrical_joint", 5e-11)];

const WRAPPERS: [&str; 9] = [
    "slider_crank_reduced",
    "cylindrical_joint",
    "bushing",
    "inverted_pendulum_load",
    "inverted_pendulum_motor",
    "synthetic",
    "framed",
    "point_joints",
    "spindles",
];

/// The model frame and name prefix of the framed model in the reference.
fn model_frame() -> Frame {
    Frame::new(Vec3::new(0.3, -0.2, 0.1), Quat::new(0.5, 0.5, 0.5, 0.5))
}

fn text(path: &str) -> String {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/");
    std::fs::read_to_string(format!("{root}{path}")).unwrap_or_else(|e| panic!("{path}: {e}"))
}

/// Build one wrapper of rust/tests with the files it names, as the compiled C++ does.
pub fn build(name: &str) -> Result<Model, chrono_rs::mbs_yaml::BuildError> {
    let scene = text(&format!("mbs-build-{name}.yaml"));
    let mut files = Vec::new();
    for line in scene.lines() {
        if let Some(file) = line
            .strip_prefix("model: ")
            .or_else(|| line.strip_prefix("solver: "))
        {
            let file = file.trim_matches('"').to_owned();
            files.push((file.clone(), text(&file)));
        }
    }
    let catalog: BTreeMap<&str, &str> = files
        .iter()
        .map(|(n, t)| (n.as_str(), t.as_str()))
        .collect();
    if name != "framed" {
        return Model::parse_with(&scene, &catalog, true);
    }
    let read = |file: &str| catalog.get(file).map(|t| (*t).to_owned());
    let d = MbsDescription::load(&scene, &read, ".", &|f| catalog.contains_key(f))?;
    Model::build_with(d, model_frame(), "framed_", true)
}

/// The external controllers of the reference: a cart load and a cart motor force.
fn control(model: &mut Model) {
    let t = model.system().time();
    if model
        .controllers
        .iter()
        .any(|c| c.name == "cart_controller")
    {
        model
            .set_load("cart_controller", Vec3::new(10. * (20. * t).sin(), 0., 0.))
            .unwrap();
    }
    if model.controllers.iter().any(|c| c.name == "framed_push") {
        model
            .set_load("framed_push", Vec3::new(1. + (20. * t).sin(), 2., -1.))
            .unwrap();
    }
    if model.motor("cart_controller").is_some() {
        model
            .set_actuation("cart_controller", 5. * (10. * t).cos())
            .unwrap();
    }
}

fn state(model: &Model, body: usize) -> Vec<f64> {
    let b = &model.system().bodies()[body];
    let q = b.orientation;
    let mut out = vec![model.system().time()];
    out.extend([b.position.x, b.position.y, b.position.z, q.w, q.x, q.y, q.z]);
    out.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
    out.extend([
        b.angular_velocity.x,
        b.angular_velocity.y,
        b.angular_velocity.z,
    ]);
    out
}

#[test]
fn cylindrical_motor_uses_the_same_phase_samples_on_all_targets() {
    use chrono_rs::mbs_yaml::{sample_function, utils::FunctionSpec};
    let model = build("cylindrical_joint").unwrap();
    let motor = FunctionSpec::Sine {
        amplitude: 0.5,
        frequency: 0.5,
        phase: 0.,
        shift: 0.,
    };
    // Sample before the step. Accumulate the same binary64 clock as ChSystem.
    // Sine values rounded from 75-digit evaluations at the binary64 phases.
    // The speed column comes from ChFunctionSine::GetDer at the same times.
    let mut t = 0.;
    for step in 0..400 {
        let expected = match step {
            100 => Some((0x3fa0_1512_2df7_585d, 1.5700212336298927)),
            359 => Some((0x3fbc_cfb2_ceca_8554, 1.560816612198951)),
            393 => Some((0x3fbf_86d5_946b_a401, 1.5588393062199015)),
            _ => None,
        };
        if let Some((bits, expected_speed)) = expected {
            let [position, speed] = sample_function(&motor, t).unwrap();
            assert_eq!((position * 2.).to_bits(), bits, "step {step}");
            assert_eq!(model.command(&model.motors[0], t), Some(position));
            assert_eq!(speed, expected_speed, "step {step}");
        }
        t += 1e-4;
    }
    // Sine functions have no phase limit. Retain the general path outside
    // the two-turn range of the shared circular sampler.
    let [position, speed] = sample_function(&motor, 5.).unwrap();
    let [value, rate, ..] = chrono_rs::functions::sine(5., 0.5, 0.5, 0., 0.);
    assert_eq!([position, speed], [value, rate]);
    assert!(sample_function(&motor, f64::NAN).is_none());
}

#[test]
fn models_move_as_the_cpp_parser_builds_them() {
    replay(include_str!("mbs-yaml-build.csv"), false);
    if let Some(path) = std::env::var_os("CHRONO_MBS_YAML_REFERENCE") {
        eprintln!("Replaying regenerated C++ trajectory {path:?}");
        replay(&std::fs::read_to_string(path).unwrap(), true);
    }
}

fn replay(csv: &str, regenerated: bool) {
    let all: Vec<Vec<&str>> = csv.lines().map(|l| l.split(',').collect()).collect();
    for (index, name) in WRAPPERS.iter().enumerate() {
        let id = index.to_string();
        let mine: Vec<&Vec<&str>> = all.iter().filter(|r| r[0] == id).collect();
        assert!(!mine.is_empty(), "no rows for {name}");
        // A row with step -1 marks a model whose first step the C++ solver refused.
        if mine.iter().any(|r| r[1] == "-1") {
            // The C++ solver throws at the first step; the port refuses the part when built.
            let e = build(name).unwrap_err();
            assert_eq!(e.part, Part::Joint, "{e}");
            eprintln!("{name}: refused as in C++: {e}");
            continue;
        }
        let mut rows = mine.into_iter();
        let mut model = build(name).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(model.compiled_quirks);
        let (mut worst, mut worst_position) = (0f64, 0f64);
        let mut count = 0;
        for step in 0..=400 {
            if step > 0 {
                control(&mut model);
                model
                    .step()
                    .unwrap_or_else(|| panic!("{name}: step {step}"));
            }
            if step % 20 != 0 {
                continue;
            }
            for _ in 0..model.body_names.len() {
                let row = rows.next().unwrap();
                assert_eq!(row[1], step.to_string());
                let expected: Vec<f64> = row[3..].iter().map(|v| v.parse().unwrap()).collect();
                let actual = state(&model, row[2].parse().unwrap());
                for (column, (a, e)) in actual.iter().zip(&expected).enumerate() {
                    let error = (a - e).abs();
                    worst = worst.max(error);
                    if column < 8 {
                        worst_position = worst_position.max(error);
                    }
                    // The scalar and SIMD C++ builds disagree here by 8.86e-11.
                    // Keep the original SIMD and historical checks. Only the new
                    // reference uses the independent iteration study (reviews/556.md).
                    let driven_vx =
                        *name == "cylindrical_joint" && step == 340 && row[2] == "1" && column == 8;
                    if driven_vx {
                        assert!((a - 1.5618703858284433).abs() <= 5e-11, "SIMD vx: {a}");
                    }
                    let tolerance = match VELOCITY_GAPS.iter().find(|g| g.0 == *name) {
                        Some(_) if regenerated && driven_vx => 6.9e-11,
                        Some(&(_, bound)) if column >= 8 => bound,
                        _ => TOLERANCE,
                    };
                    assert!(
                        error <= tolerance,
                        "{name} step {step} body {} column {column}: {a} vs {e}",
                        row[2]
                    );
                }
                count += 1;
            }
        }
        assert!(rows.next().is_none());
        eprintln!("{name}: {count} body samples, largest error {worst:e}, in positions and rotations {worst_position:e}");
    }
    assert_eq!(
        all.iter()
            .filter(|r| r[0].parse::<usize>().unwrap() >= WRAPPERS.len())
            .count(),
        0
    );
}

/// A free body pushed by a load controller: documented timing by default, the
/// one-step lag of the compiled C++ with `compiled_quirks`. The C++ system is out of
/// date before its first step, so the first value acts in the first step too.
#[test]
fn load_controller_timing() {
    let scene = "chrono-version: 11.0\ntype: MBS\nmodel: m.yaml\nsolver: s.yaml\nsimulation:\n  end_time: 1\n  gravity: [0, 0, 0]\n";
    let model = "chrono-version: 11.0\nmodel:\n  name: push\n  bodies:\n    - name: block\n      location: [0, 0, 0]\n      mass: 2\n      inertia:\n        moments: [1, 1, 1]\n  load_controllers:\n    - name: push\n      type: FORCE\n      body: block\n      local_load: false\n      point: [0, 0, 0]\n      local_point: true\n";
    let solver = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: Euler_implicit_linearized\n  time_step: 1e-3\nsolver:\n  type: Barzilai_Borwein\n";
    let catalog = BTreeMap::from([("m.yaml", model), ("s.yaml", solver)]);
    for quirks in [false, true] {
        let mut m = Model::parse(scene, &catalog).unwrap();
        m.compiled_quirks = quirks;
        assert!(m.set_load("push", Vec3::new(f64::NAN, 0., 0.)).is_none());
        assert!(m.set_load("missing", Vec3::X).is_none());
        m.set_load("push", Vec3::new(4., 0., 0.)).unwrap();
        m.step().unwrap();
        // v = F / m * dt in the step that the force was set for.
        let v = m.system().bodies()[0].velocity.x;
        assert!((v - 2e-3).abs() < 1e-15, "{v}");
        m.set_load("push", Vec3::ZERO).unwrap();
        m.step().unwrap();
        let v = m.system().bodies()[0].velocity.x;
        assert!((v - if quirks { 4e-3 } else { 2e-3 }).abs() < 1e-15, "{v}");
        m.step().unwrap();
        let v = m.system().bodies()[0].velocity.x;
        assert!((v - if quirks { 4e-3 } else { 2e-3 }).abs() < 1e-15, "{v}");
    }
}

/// Initial velocities of a body whose mass center is 1 m along the X axis of its
/// reference frame, which is turned 90 degrees about Z. The schema documents the
/// velocity of the reference frame and the angular velocity in its axes; the compiled
/// C++ sets both on the COM frame, whose axes are turned another 90 degrees about Z.
#[test]
fn initial_velocities_of_the_reference_frame() {
    let scene = "chrono-version: 11.0\ntype: MBS\nmodel: m.yaml\nsolver: s.yaml\nsimulation:\n  end_time: 1\n  gravity: [0, 0, 0]\n";
    let model = "chrono-version: 11.0\nmodel:\n  name: spin\n  angle_degrees: true\n  bodies:\n    - name: block\n      location: [0, 0, 0]\n      orientation: [90, 0, 0]\n      initial_linear_velocity: [0, 0, 1]\n      initial_angular_velocity: [2, 0, 0]\n      mass: 2\n      com:\n        location: [1, 0, 0]\n        orientation: [90, 0, 0]\n      inertia:\n        moments: [1, 1, 1]\n";
    let solver = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: Euler_implicit_linearized\n  time_step: 1e-3\nsolver:\n  type: Barzilai_Borwein\n";
    let catalog = BTreeMap::from([("m.yaml", model), ("s.yaml", solver)]);
    let near = |a: Vec3, b: Vec3| (a - b).norm() < 1e-15;
    // Documented: w = 2 along the reference X axis, which is global Y; the mass center
    // at global (0, 1, 0) moves with v = (0, 0, 1) + w x (0, 1, 0).
    let m = Model::parse(scene, &catalog).unwrap();
    let b = &m.system().bodies()[0];
    assert!(
        near(b.angular_velocity, Vec3::new(0., 2., 0.)),
        "{:?}",
        b.angular_velocity
    );
    assert!(near(b.velocity, Vec3::new(0., 0., 1.)), "{:?}", b.velocity);
    assert!(near(b.position, Vec3::new(0., 1., 0.)), "{:?}", b.position);
    // Compiled: w = 2 along the COM X axis, which is global -X, and v of the COM.
    let m = Model::parse_with(scene, &catalog, true).unwrap();
    let b = &m.system().bodies()[0];
    assert!(
        near(b.angular_velocity, Vec3::new(-2., 0., 0.)),
        "{:?}",
        b.angular_velocity
    );
    assert!(near(b.velocity, Vec3::new(0., 0., 1.)), "{:?}", b.velocity);
    // A spin about the axis through the mass center: the documented COM velocity has
    // the term w x r.
    let spun = model.replace("[2, 0, 0]", "[0, 0, 3]");
    let catalog = BTreeMap::from([("m.yaml", spun.as_str()), ("s.yaml", solver)]);
    let b = Model::parse(scene, &catalog).unwrap().system().bodies()[0].clone();
    assert!(near(b.velocity, Vec3::new(-3., 0., 1.)), "{:?}", b.velocity);
}

/// `Model::motor_speed` of the linear motor of the cylindrical joint model is the rate of the motor frame point on the
/// pendulum (ChLinkMotorLinear::Update): a backward difference of the frame point over each step of the linearized
/// Euler stepper agrees to 1e-9 m/s. The pendulum turns about the motor axis, so this model does not separate the frame
/// point from the mass center.
#[test]
fn linear_motor_speed_follows_the_frame_point() {
    let mut m = build("cylindrical_joint").unwrap();
    let motor = m.motor("ground_pendulum_motor").unwrap().clone();
    assert!(motor.linear);
    // The motor frame starts at the world origin, fixed on the pendulum.
    let start = &m.system().bodies()[motor.body1];
    let local = start
        .orientation
        .conjugate()
        .rotate(Vec3::ZERO - start.position);
    let point = |m: &Model| {
        let b = &m.system().bodies()[motor.body1];
        b.position + b.orientation.rotate(local)
    };
    for _ in 0..200 {
        let before = point(&m);
        let dt = {
            let t = m.system().time();
            m.step().unwrap();
            m.system().time() - t
        };
        let rate = (point(&m) - before).x / dt;
        let speed = m.motor_speed(&motor);
        assert!((rate - speed).abs() < 1e-9, "{rate} vs {speed}");
    }
}

/// A collision box takes the default safe margin of ChCollisionModel (ChCollisionModel.cpp:26), 0.01 m, as
/// `Body::cuboid` does.
#[test]
fn a_collision_box_takes_the_default_safe_margin() {
    let scene = "chrono-version: 11.0\ntype: MBS\nmodel: m.yaml\nsolver: s.yaml\nsimulation:\n  end_time: 1\n  gravity: [0, 0, 0]\n";
    let model = "chrono-version: 11.0\nmodel:\n  name: crate\n  bodies:\n    - name: block\n      location: [0, 0, 0]\n      mass: 2\n      inertia:\n        moments: [1, 1, 1]\n      contact:\n        materials:\n          - name: steel\n            coefficient_of_friction: 0.5\n        shapes:\n          - type: box\n            material: steel\n            location: [0, 0, 0]\n            orientation: [1, 0, 0, 0]\n            dimensions: [1, 0.5, 0.4]\n";
    let solver = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: Euler_implicit_linearized\n  time_step: 1e-3\nsolver:\n  type: Barzilai_Borwein\n";
    let catalog = BTreeMap::from([("m.yaml", model), ("s.yaml", solver)]);
    let m = Model::parse(scene, &catalog).unwrap();
    let b = &m.system().bodies()[0];
    assert!(b.cuboid.is_some());
    assert_eq!(b.mesh_box_margin, chrono_rs::physics::Body::SAFE_MARGIN);
}

#[test]
fn compound_smc_primitives_accept_distinct_materials() {
    let scene = "chrono-version: 11.0\ntype: MBS\nmodel: m.yaml\nsolver: s.yaml\nsimulation:\n  end_time: 1\n  gravity: [0, 0, 0]\n";
    let solver = "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: Euler_implicit_linearized\n  time_step: 1e-3\nsolver:\n  type: Barzilai_Borwein\n";
    let model = include_str!("mbs-build-compound-model.yaml");
    let catalog = BTreeMap::from([("m.yaml", model), ("s.yaml", solver)]);
    let mut sim = Model::parse(scene, &catalog).unwrap();
    let body = &sim.system().bodies()[0];
    assert_eq!(body.collision_shape_count(), 3);
    assert_eq!(body.material.friction, Some(0.5));
    sim.step().unwrap();
    assert_eq!(
        sim.system().bodies()[0].position,
        chrono_rs::math::Vec3::ZERO
    );

    let mixed = model.replacen("material: steel", "material: rubber", 1);
    let catalog = BTreeMap::from([("m.yaml", mixed.as_str()), ("s.yaml", solver)]);
    let mut sim = Model::parse(scene, &catalog).unwrap();
    assert_eq!(sim.system().bodies()[0].collision_shape_count(), 3);
    sim.step().unwrap();

    let unknown = model.replacen("material: steel", "material: absent", 1);
    let catalog = BTreeMap::from([("m.yaml", unknown.as_str()), ("s.yaml", solver)]);
    assert!(Model::parse(scene, &catalog).is_err());
}
