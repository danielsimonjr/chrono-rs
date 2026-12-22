//! Regression against the real demo wrapper loaded by ChParserMbsYAML.
use chrono_rs::{
    joints::Solver,
    math::Vec3,
    mbs_yaml::{Kind, Model},
};
use std::collections::BTreeMap;

const SCENE: &str = include_str!("../../data/yaml/mbs/mbs.yaml");
const MODEL: &str = include_str!("../../data/yaml/mbs/model_slider_crank.yaml");
const SOLVER: &str = include_str!("../../data/yaml/mbs/solver_nonstiff.yaml");
fn parse(scene: &str, model: &str, solver: &str) -> Option<Model> {
    Model::parse(
        scene,
        &BTreeMap::from([
            ("model_slider_crank.yaml", model),
            ("solver_nonstiff.yaml", solver),
        ]),
    )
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
    assert_eq!(
        model.joints.iter().map(|j| j.kind).collect::<Vec<_>>(),
        [
            Kind::Prismatic,
            Kind::Spherical,
            Kind::Universal,
            Kind::Prismatic
        ]
    );
    assert_eq!(model.joints[2].axis2, Vec3::Z);
    assert_eq!(model.motor().kind, Kind::RotationSpeed);
    assert_eq!((model.motor().first, model.motor().second), (0, 1));
    assert_eq!(model.spring_name, "spring");
    assert_eq!((model.spring.stiffness, model.spring.damping), (50., 5.));
    assert_eq!(model.system().joint_solver, Solver::BarzilaiBorwein);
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
                    model.max_iterations() as f64,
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
            let joint = model.joints.get(i).unwrap_or(model.motor());
            vector(joint.location, &row[31..34]);
            vector(joint.axis, &row[34..37]);
            near(model.speed(row[37]).unwrap(), row[38], 1e-13);
            near(model.spring.rest_length, row[39], 1e-14);
            near(world.spring_state(0).unwrap().length, row[40], 1e-13);
            near(model.motor_speed(), row[41], 1e-11);
            near(model.motor_torque(), row[42], 1e-7);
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
    assert_eq!(model.speed(0.5), Some(-0.75));
    assert_eq!(model.speed(f64::NAN), None);
    model.step().unwrap();
    model.step().unwrap();
    near(model.motor_speed(), -0.0003, 1e-11);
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
        assert_eq!(model.speed(t), base.speed(t));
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
    assert!(Model::parse(SCENE, &BTreeMap::new()).is_none());
    for (key, replacement) in [
        ("mass: 0.5", "mass: 1e-320"),
        ("products: [0, 0, 0]", "products: [0, 0, 1e-500]"),
        ("name: rod", "name: slider"),
        ("body2: rod", "body2: none"),
        ("products: [0, 0, 0]", "products: [0.1, 0, 0]"),
        ("type: UNIVERSAL", "type: WELD"),
        ("axis2: [0, 0, 1]", "axis2: [0, 1, 0]"),
        ("actuation_type: SPEED", "actuation_type: TORQUE"),
        ("width: 16", "width: 0"),
        ("[1.0, 3.14]", "[0, 3.14]"),
        ("[1.0, 3.14]", "[1, 2, 3]"),
        ("mass: 0.5", "mass: 0.5\n      mass: 1.5"),
        ("mass: 0.5", "mass: 0.5\n      velocity: [0, 0, 0]"),
        ("name: crank", "name: &body crank"),
        ("material: slider_material", "material: missing"),
        ("name: Slider-crank", "name: Slider-crank\n  loads: [1,2,3]"),
        ("damping_coefficient: 5.0", "damping_coefficient: -1.0"),
    ] {
        let bad = MODEL.replace(key, replacement);
        assert_ne!(bad, MODEL);
        assert!(parse(SCENE, &bad, SOLVER).is_none(), "{replacement}");
    }
    for (key, replacement) in [
        ("SMC", "NSC"),
        ("Barzilai_Borwein", "APGD"),
        ("1e-4", "0"),
        ("max_iterations: 100", "max_iterations: 1.5"),
        ("sharpness_factor: 1.0", "sharpness_factor: 0.8"),
    ] {
        let bad = SOLVER.replace(key, replacement);
        assert_ne!(bad, SOLVER);
        assert!(parse(SCENE, MODEL, &bad).is_none(), "{replacement}");
    }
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
    assert_eq!((model.joints[2].first, model.joints[2].second), (3, 2));
    assert_eq!(model.max_iterations(), 100);
    let mut base = parse(SCENE, MODEL, SOLVER).unwrap();
    for _ in 0..3 {
        model.step().unwrap();
        base.step().unwrap();
        assert_eq!(
            model.system().checkpoint().unwrap(),
            base.system().checkpoint().unwrap()
        );
    }
    for invalid in ["11", "11.00", "11e0", "11.0.", "11.0.1.2", "11.1.0"] {
        assert!(parse(&SCENE.replace("11.0", invalid), MODEL, SOLVER).is_none());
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
        input.replace("name: ground_ball", "name: 'ground_crank'"),
        input.replace("name: spring", "name: ground_slider"),
        input.replace("type: RELATIVE", "type: EMPTY"),
    ] {
        assert_ne!(bad, input);
        assert!(parse(SCENE, &bad, SOLVER).is_none());
    }
}

#[test]
fn one_step_budget_stays_local_to_yaml() {
    let mut limited = parse(
        SCENE,
        MODEL,
        &SOLVER.replace("max_iterations: 100", "max_iterations: 1"),
    )
    .unwrap();
    limited.step().unwrap();
    assert!((limited.motor_torque() + 14.7).abs() > 1.);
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
    let torque = model.motor_torque();
    assert!(model.speed(model.system().time()).unwrap() > 1e240);
    for _ in 0..2 {
        assert!(model.step().is_none());
        assert_eq!(model.system().checkpoint().unwrap(), before);
        assert_eq!(model.motor_torque(), torque);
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
        assert_eq!(variant.joints[0].axis, Vec3::X);
        assert_eq!(variant.joints[2].axis, Vec3::Y);
        assert_eq!(variant.joints[2].axis2, Vec3::Z);
        assert_eq!(variant.motor().axis, Vec3::Y);
        for _ in 0..8 {
            base.step().unwrap();
            variant.step().unwrap();
            assert_eq!(
                variant.system().checkpoint().unwrap(),
                base.system().checkpoint().unwrap()
            );
            assert_eq!(variant.motor_torque(), base.motor_torque());
        }
    }
    for (key, bad) in [
        ("axis: [1, 0, 0]", "axis: [0, 0, 0]"),
        ("axis: [0, 1, 0]", "axis: [0, 0, 0]"),
        ("axis1: [0, 1, 0]", "axis1: [0, 0, 0]"),
        ("axis2: [0, 0, 1]", "axis2: [0, 0, 0]"),
        ("axis2: [0, 0, 1]", "axis2: [0, -2, 0]"),
    ] {
        assert!(parse(SCENE, &MODEL.replace(key, bad), SOLVER).is_none());
    }
}
