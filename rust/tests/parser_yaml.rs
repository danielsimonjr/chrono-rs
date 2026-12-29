//! Regression against the real demo wrapper loaded by ChParserMbsYAML.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    mbs_yaml::{description::JointType, Model},
};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("../../data/yaml/mbs/mbs.yaml");
const MODEL: &str = include_str!("../../data/yaml/mbs/model_slider_crank.yaml");
const SOLVER: &str = include_str!("../../data/yaml/mbs/solver_nonstiff.yaml");
fn parse(scene: &str, model: &str, solver: &str) -> Option<Model> {
    model_or_error(scene, model, solver).ok()
}
fn model_or_error(
    scene: &str,
    model: &str,
    solver: &str,
) -> Result<Model, chrono_rs::mbs_yaml::BuildError> {
    Model::parse(
        scene,
        &BTreeMap::from([
            ("model_slider_crank.yaml", model),
            ("solver_nonstiff.yaml", solver),
        ]),
    )
}

fn speed(model: &Model, t: f64) -> Option<f64> {
    model.command(&model.motors[0], t)
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b}, tolerance {tol}");
}
fn vector(v: Vec3, row: &[f64]) {
    assert_eq!(row.len(), 3);
    for (x, y) in [v.x, v.y, v.z].into_iter().zip(row) {
        near(x, *y, 2e-11);
    }
}

#[test]
fn slider_crank_solver_and_motion() {
    let mut model = parse(SCENE, MODEL, SOLVER).unwrap();
    assert_eq!(model.name, "Slider-crank");
    assert_eq!(
        model.body_names,
        ["ground", "crank", "slider", "rod", "ball"]
    );
    let d = model.description.clone();
    assert_eq!(
        d.joints.iter().map(|j| j.1.kind).collect::<Vec<_>>(),
        [
            JointType::Prismatic,
            JointType::Spherical,
            JointType::Universal,
            JointType::Prismatic
        ]
    );
    let motor = model.motor("ground_crank").unwrap().clone();
    assert_eq!((motor.body1, motor.body2), (0, 1));
    assert_eq!(model.tsdas, [("spring".to_owned(), 0)]);
    let spring = d.tsdas[0].1.clone();
    assert_eq!(spring.free_length, 1.);
    // Joint frames in the column order of the reference: four joints, then the motor.
    let frames: Vec<(Vec3, Vec3)> = ["ground_slider", "crank_rod", "rod_slider", "ground_ball"]
        .iter()
        .map(|name| {
            let f = d.joints.iter().find(|j| j.0 == *name).unwrap().1.frame;
            let local = if *name == "rod_slider" {
                Vec3::X
            } else {
                Vec3::Z
            };
            (f.position, f.rotation.rotate(local))
        })
        .chain(std::iter::once((d.motors[0].1.pos, d.motors[0].1.axis)))
        .collect();
    assert_eq!(model.system().joint_solver, Solver::ChronoBb);
    assert!(model.system().smc().is_some());
    let bodies = model.system().bodies();
    assert_eq!(
        bodies[2].cuboid.unwrap().lengths(),
        Vec3::new(0.5, 0.3, 0.3)
    );
    assert_eq!(bodies[2].material.friction, Some(0.4_f32 as f64));
    assert_eq!(bodies[2].material.restitution, Some(0.01_f32 as f64));
    assert_eq!(bodies[2].hertz_material.young, 2e7);
    assert_eq!(bodies[4].radius, 0.2);
    assert_eq!(bodies[4].material.restitution, Some(0.4_f32 as f64));
    let mut lines = include_str!("parser-yaml.csv").lines();
    for step in 0..=8 {
        if step > 0 {
            model.step().unwrap();
        }
        let world = model.system();
        for (i, b) in world.bodies().iter().enumerate() {
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 43);
            assert_eq!(
                &row[..10],
                &[
                    step as f64,
                    i as f64,
                    world.time(),
                    model.timestep(),
                    model.end_time(),
                    model.body_names.len() as f64,
                    (model.joints.len() + 2) as f64,
                    model.max_iterations().unwrap_or(0) as f64,
                    1.,
                    1.
                ]
            );
            vector(world.gravity, &row[10..13]);
            assert_eq!(row[13], b.fixed as u8 as f64);
            assert_eq!(row[14], b.mass());
            vector(b.inertia, &row[15..18]);
            vector(b.position, &row[18..21]);
            let q = b.orientation;
            for (a, b) in [q.w, q.x, q.y, q.z].into_iter().zip(&row[21..25]) {
                near(a, *b, 1e-12);
            }
            vector(b.velocity, &row[25..28]);
            vector(b.angular_velocity, &row[28..31]);
            vector(frames[i].0, &row[31..34]);
            vector(frames[i].1, &row[34..37]);
            near(model.command(&motor, row[37]).unwrap(), row[38], 1e-13);
            near(spring.free_length, row[39], 1e-14);
            near(world.spring_state(0).unwrap().length, row[40], 1e-13);
            near(model.motor_speed(&motor), row[41], 1e-11);
            near(model.motor_reaction(&motor), row[42], 1e-7);
        }
    }
    assert_eq!(lines.next(), None);
}

#[test]
fn follows_catalog_and_preserves_final_state() {
    let scene = SCENE.replace("end_time: 100", "end_time: 0.0004");
    let mut model = parse(
        &scene,
        &MODEL.replace("[1.0, 3.14]", "[1.0, -1.5]"),
        &SOLVER.replace("1e-4", "2e-4"),
    )
    .unwrap();
    assert_eq!(speed(&model, 0.5), Some(-0.75));
    assert_eq!(speed(&model, f64::NAN), None);
    model.step().unwrap();
    model.step().unwrap();
    near(model.motor_speed(&model.motors[0]), -0.0003, 1e-11);
    let before = model.system().checkpoint().unwrap();
    assert!(model.step().is_none());
    assert_eq!(before, model.system().checkpoint().unwrap());
}

#[test]
fn accepts_a_byte_order_mark_like_yaml_cpp() {
    let base = parse(SCENE, MODEL, SOLVER).unwrap();
    // yaml-cpp skips a UTF-8 byte order mark at the start of any of the three files.
    let bom = |text: &str| format!("\u{feff}{text}");
    for (scene, model, solver) in [
        (bom(SCENE), MODEL.to_owned(), SOLVER.to_owned()),
        (SCENE.to_owned(), bom(MODEL), SOLVER.to_owned()),
        (SCENE.to_owned(), MODEL.to_owned(), bom(SOLVER)),
    ] {
        let model = parse(&scene, &model, &solver).unwrap();
        assert_eq!(model.timestep(), base.timestep());
        assert_eq!(model.body_names, base.body_names);
    }
}

#[test]
fn accepts_a_leading_plus_a_bare_fraction_and_a_trailing_point_like_yaml_cpp() {
    let base = parse(SCENE, MODEL, SOLVER).unwrap();
    // They read as the same numbers as the canonical spellings.
    let model = parse(
        SCENE,
        &MODEL
            .replace("mass: 1.0", "mass: +1.")
            .replace("location: [-1, 0, 0]", "location: [-1., +0, .0]")
            .replace("[1.0, 3.14]", "[+1.0, +3.14]"),
        &SOLVER.replace("1e-4", ".0001"),
    )
    .unwrap();
    assert_eq!(model.timestep(), 1e-4);
    assert_eq!(model.system().bodies()[1].mass(), 1.);
    assert_eq!(model.system().bodies()[1].position, Vec3::new(-1., 0., 0.));
    for t in [0., 0.25, 0.5, 1.] {
        assert_eq!(speed(&model, t), speed(&base, t));
    }
    // Spellings that are not numbers in either reader stay rejected.
    for bad in [
        "mass: +",
        "mass: .",
        "mass: e5",
        "mass: 1e",
        "mass: --1",
        "mass: +-1",
    ] {
        assert!(parse(SCENE, &MODEL.replace("mass: 1.0", bad), SOLVER).is_none());
    }
}

#[test]
fn rejects_malformed_input_and_unsupported_mechanisms() {
    assert!(Model::parse(SCENE, &BTreeMap::new()).is_err());
    use chrono_rs::mbs_yaml::Part;
    for (key, replacement, part) in [
        ("mass: 0.5", "mass: 1e-320", Part::Body),
        ("name: rod", "name: slider", Part::Input),
        ("body2: rod", "body2: none", Part::Joint),
        ("products: [0, 0, 0]", "products: [0.1, 0, 0]", Part::Body),
        (
            "actuation_type: SPEED",
            "actuation_type: TORQUE",
            Part::Motor,
        ),
        ("width: 16", "width: 0", Part::Motor),
        ("[1.0, 3.14]", "[0, 3.14]", Part::Input),
        ("name: crank", "name: &body crank", Part::Input),
        (
            "material: slider_material",
            "material: missing",
            Part::Input,
        ),
        (
            "damping_coefficient: 5.0",
            "damping_coefficient: -1.0",
            Part::Tsda,
        ),
    ] {
        let bad = MODEL.replace(key, replacement);
        assert_ne!(bad, MODEL);
        let e = model_or_error(SCENE, &bad, SOLVER).expect_err(replacement);
        assert_eq!(e.part, part, "{replacement}: {e}");
    }
    // The C++ parser accepts these too: a value below the double range reads as zero,
    // an unknown joint type becomes LOCK, parallel universal directions still give a
    // frame, items after the second of a data row and unknown keys are ignored, and
    // yaml-cpp keeps the first of two equal keys.
    for (key, replacement) in [
        ("actuation_type: SPEED", "actuation_type: POSITION"),
        ("products: [0, 0, 0]", "products: [0, 0, 1e-500]"),
        ("[1.0, 3.14]", "[1, 2, 3]"),
        ("mass: 0.5", "mass: 0.5\n      mass: 1.5"),
        ("mass: 0.5", "mass: 0.5\n      velocity: [0, 0, 0]"),
        ("name: Slider-crank", "name: Slider-crank\n  loads: [1,2,3]"),
    ] {
        let model = model_or_error(SCENE, &MODEL.replace(key, replacement), SOLVER);
        assert!(model.is_ok(), "{replacement}: {:?}", model.err());
    }
    // The schema forbids these and the C++ parser accepts them silently: an unknown
    // joint type becomes LOCK and parallel universal axes give a frame that is not a
    // rotation. The build refuses them unless it reproduces the compiled C++.
    for (key, replacement) in [
        ("type: UNIVERSAL", "type: WELD"),
        ("axis2: [0, 0, 1]", "axis2: [0, 1, 0]"),
    ] {
        let bad = MODEL.replace(key, replacement);
        assert_ne!(bad, MODEL);
        let e = model_or_error(SCENE, &bad, SOLVER).expect_err(replacement);
        assert_eq!(e.part, Part::Input, "{replacement}: {e}");
        let catalog = BTreeMap::from([
            ("model_slider_crank.yaml", bad.as_str()),
            ("solver_nonstiff.yaml", SOLVER),
        ]);
        assert!(
            Model::parse_with(SCENE, &catalog, true).is_ok(),
            "{replacement}"
        );
    }
    let nsc = SOLVER.replace("SMC", "NSC");
    let mut slider = model_or_error(SCENE, MODEL, &nsc).unwrap();
    assert!(slider.system().nsc().is_some());
    slider.try_step().unwrap();
    let cylinder = MODEL.replace("type: BOX\n            material: slider_material",
        "type: CYLINDER\n            radius: 0.25\n            length: 0.3\n            axis: [0, 0, 1]\n            material: slider_material");
    let err = model_or_error(SCENE, &cylinder, &nsc).unwrap_err();
    assert_eq!(err.part, Part::Contact);
    assert_eq!(err.name, "slider");
    for (key, replacement, part) in [
        ("Barzilai_Borwein", "PARDISO", Part::Solver),
        ("Barzilai_Borwein", "MUMPS", Part::Solver),
        ("Euler_implicit_linearized", "HHT", Part::Integrator),
        ("1e-4", "0", Part::Integrator),
        ("max_iterations: 100", "max_iterations: 1.5", Part::Input),
        ("max_iterations: 100", "max_iterations: 0", Part::Solver),
    ] {
        let bad = SOLVER.replace(key, replacement);
        assert_ne!(bad, SOLVER);
        let e = model_or_error(SCENE, MODEL, &bad).expect_err(replacement);
        assert_eq!(e.part, part, "{replacement}: {e}");
    }
    // ChSolverBB reads neither factor.
    let motion = |solver: &str| {
        let mut model = model_or_error(SCENE, MODEL, solver).unwrap();
        for _ in 0..20 {
            model.step().unwrap();
        }
        let state = |b: &chrono_rs::physics::Body| {
            (b.position, b.orientation, b.velocity, b.angular_velocity)
        };
        model
            .system()
            .bodies()
            .iter()
            .map(state)
            .collect::<Vec<_>>()
    };
    let kept = motion(SOLVER);
    for key in ["sharpness_factor", "overrelaxation_factor"] {
        let other = SOLVER.replace(&format!("{key}: 1.0"), &format!("{key}: 0.8"));
        assert_ne!(other, SOLVER);
        assert!(motion(&other) == kept, "{key}");
    }
    // The comparison sees a setting that the solver reads.
    assert!(motion(&SOLVER.replace("max_iterations: 100", "max_iterations: 2")) != kept);
    let e = model_or_error(
        &SCENE.replace("end_time: 100", "end_time: 100\n  frame_acceleration:\n    direction: [1, 0, 0]\n    function:\n      type: CONSTANT\n      value: 1"),
        MODEL,
        SOLVER,
    )
    .unwrap_err();
    assert_eq!(
        (e.part, e.name.as_str()),
        (Part::Simulation, "frame_acceleration")
    );
}

#[test]
fn lexical_versions_distinct_names_and_neutral_defaults() {
    let scene = SCENE.replace("11.0", "'11.0.2'").replace('"', "'");
    let input = MODEL
        .replace("11.0", "\"11.0\"")
        .replace("name: slider\n", "name: 01\n")
        .replace("body2: slider\n", "body2: '01'\n")
        .replace("name: rod\n", "name: '1'\n")
        .replace("body1: rod\n", "body1: 1\n")
        .replace("body2: rod\n", "body2: 1\n")
        .replace(
            "      com:\n        location: [0, 0, 0]\n        orientation: [0, 0, 0]\n",
            "",
        )
        .replace("        products: [0, 0, 0]\n", "");
    assert!(!input.contains("com:"));
    let solver = SOLVER.split("  max_iterations").next().unwrap();
    let mut model = parse(&scene, &input, solver).unwrap();
    assert_eq!(model.body_names, ["ground", "crank", "01", "1", "ball"]);
    let rod_slider = &model.description.joints[2].1;
    assert_eq!(
        (rod_slider.body1.as_str(), rod_slider.body2.as_str()),
        ("1", "01")
    );
    assert_eq!(model.max_iterations(), Some(100));
    let mut base = parse(SCENE, MODEL, SOLVER).unwrap();
    for _ in 0..3 {
        model.step().unwrap();
        base.step().unwrap();
        // The names of the bodies are in the checkpoint; nothing else may differ.
        let mut renamed = model.system().clone();
        for (i, name) in base.body_names.iter().enumerate() {
            assert_eq!(base.system().bodies()[i].name(), name.as_str());
            assert!(renamed.body_mut(i).unwrap().set_name(name));
        }
        assert_eq!(
            renamed.checkpoint().unwrap(),
            base.system().checkpoint().unwrap()
        );
    }
    for invalid in ["11", "11.00", "11e0", "11.1.0"] {
        assert!(parse(&SCENE.replace("11.0", invalid), MODEL, SOLVER).is_none());
    }
    // ChParserYAML compares only the first two numbers of the version.
    for accepted in ["11.0.", "11.0.1.2"] {
        assert!(parse(&SCENE.replace("11.0", accepted), MODEL, SOLVER).is_some());
    }
    for invalid in ["1.0", "1e2", "1.00000000000000001"] {
        assert!(parse(
            SCENE,
            MODEL,
            &SOLVER.replace("max_iterations: 100", &format!("max_iterations: {invalid}"))
        )
        .is_none());
    }
    for bad in [
        input.replace("name: '1'", "name: \"01\""),
        input.replace("body2: '01'", "body2: 001"),
        input.replace("name: ground\n", "name: null\n"),
    ] {
        assert_ne!(bad, input);
        assert!(parse(SCENE, &bad, SOLVER).is_none());
    }
    // Each kind of element has its own names in the C++ parser, and the data path type
    // is not checked.
    for accepted in [
        input.replace("name: ground_ball", "name: 'ground_crank'"),
        input.replace("name: spring", "name: ground_slider"),
        input.replace("type: RELATIVE", "type: EMPTY"),
    ] {
        assert_ne!(accepted, input);
        assert!(parse(SCENE, &accepted, SOLVER).is_some());
    }
}

#[test]
fn the_iterations_of_the_file_belong_to_the_system() {
    let mut limited = parse(
        SCENE,
        MODEL,
        &SOLVER.replace("max_iterations: 100", "max_iterations: 1"),
    )
    .unwrap();
    limited.step().unwrap();
    assert!((limited.motor_reaction(&limited.motors[0]) + 14.7).abs() > 1.);
    let mut clone = limited.system().clone();
    let mut restored =
        chrono_rs::physics::System::from_checkpoint(&clone.checkpoint().unwrap()).unwrap();
    clone.step(limited.timestep()).unwrap();
    restored.step(limited.timestep()).unwrap();
    assert_eq!(clone.checkpoint().unwrap(), restored.checkpoint().unwrap());
}

#[test]
fn failed_step_preserves_last_command_and_reactions() {
    // The first step succeeds at the zero command. The next finite command
    // overflows the projected solve, after the trial drive has been updated.
    let huge = MODEL.replace("[1.0, 3.14]", "[1.0, 1e250]");
    let mut model = parse(SCENE, &huge, SOLVER).unwrap();
    model.step().unwrap();
    let before = model.system().checkpoint().unwrap();
    let torque = model.motor_reaction(&model.motors[0]);
    assert!(speed(&model, model.system().time()).unwrap() > 1e240);
    for _ in 0..2 {
        assert!(model.step().is_none());
        assert_eq!(model.system().checkpoint().unwrap(), before);
        assert_eq!(model.motor_reaction(&model.motors[0]), torque);
    }
}

#[test]
fn universal_frame_uses_the_plane_of_the_two_directions() {
    for y in ["[0, 0, 2]", "[0, 0.6, 0.8]"] {
        let input = MODEL
            .replace("axis2: [0, 0, 1]", &format!("axis2: {y}"))
            .replace("axis1: [0, 1, 0]", "axis1: [0, 2, 0]")
            .replace("axis: [1, 0, 0]", "axis: [3, 0, 0]")
            .replace("axis: [0, 1, 0]", "axis: [0, 4, 0]");
        let mut variant = parse(SCENE, &input, SOLVER).unwrap();
        let mut base = parse(SCENE, MODEL, SOLVER).unwrap();
        let axis =
            |i: usize, local: Vec3| variant.description.joints[i].1.frame.rotation.rotate(local);
        assert!((axis(0, Vec3::Z) - Vec3::X).norm() < 1e-15);
        assert!((axis(2, Vec3::X) - Vec3::Y).norm() < 1e-15);
        assert!((axis(2, Vec3::Y) - Vec3::Z).norm() < 1e-15);
        assert_eq!(variant.description.motors[0].1.axis.normalized(), Vec3::Y);
        for _ in 0..8 {
            base.step().unwrap();
            variant.step().unwrap();
            assert_eq!(
                variant.system().checkpoint().unwrap(),
                base.system().checkpoint().unwrap()
            );
            assert_eq!(
                variant.motor_reaction(&variant.motors[0]),
                base.motor_reaction(&base.motors[0])
            );
        }
    }
    // ChVector3::Normalize turns a zero direction into X, as in the C++ parser.
    for (key, bad) in [
        ("axis: [1, 0, 0]", "axis: [0, 0, 0]"),
        ("axis: [0, 1, 0]", "axis: [0, 0, 0]"),
    ] {
        assert!(
            parse(SCENE, &MODEL.replace(key, bad), SOLVER).is_some(),
            "{bad}"
        );
    }
    // Universal directions without a plane: the C++ frame is not a rotation. Refused,
    // unless the build reproduces the compiled C++.
    for (key, bad) in [
        ("axis1: [0, 1, 0]", "axis1: [0, 0, 0]"),
        ("axis2: [0, 0, 1]", "axis2: [0, 0, 0]"),
        ("axis2: [0, 0, 1]", "axis2: [0, -2, 0]"),
    ] {
        let model = MODEL.replace(key, bad);
        assert!(parse(SCENE, &model, SOLVER).is_none(), "{bad}");
        let catalog = BTreeMap::from([
            ("model_slider_crank.yaml", model.as_str()),
            ("solver_nonstiff.yaml", SOLVER),
        ]);
        assert!(Model::parse_with(SCENE, &catalog, true).is_ok(), "{bad}");
    }
}
