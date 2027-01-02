//! Every joint, bushing, constraint, TSDA, RSDA, body load, load controller and motor kind of the ChParserMbsYAML schema,
//! stepped 20 times against the compiled parser and system (src/tests/rust/mbs-yaml-kinds.sh).
use chrono_rs::{
    math::Vec3,
    mbs_yaml::{BuildError, Model},
};
use std::collections::BTreeMap;

const MODELS: &str = include_str!("mbs-yaml-kinds-models.yaml");
const REFERENCE: &str = include_str!("mbs-yaml-kinds.csv");
const SCENE: &str = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n\
    simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const SOLVER: &str =
    "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  \
    time_step: 1e-3\nsolver:\n  type: SPARSE_LU\n";

/// Largest error of positions and quaternions (m, 1) and of velocities (m/s, rad/s), three times the largest measured or
/// more. A direct solve in C++ has no residual; the port stops its rows at 1e-10 m/s, which gives 8.9e-13 and 3.3e-10. A
/// model without joint rows has 8.9e-16 and 5.2e-13 instead. The matrices of a stiff bushing are forward differences over
/// 1e-8, whose rounding differs by compiler: 7.1e-11 and 4.5e-8.
fn bounds(name: &str) -> [f64; 2] {
    let rowless = [
        "tsda_",
        "load_",
        "controller_",
        "distance",
        "joint_point_plane",
    ];
    if name.starts_with("bushing_") {
        [3e-10, 2e-7]
    } else if name.ends_with("_free") || rowless.iter().any(|p| name.starts_with(p)) {
        [3e-15, 2e-12]
    } else {
        [3e-12, 1e-9]
    }
}

/// The name and the text of each model file.
fn cases() -> Vec<(&'static str, String)> {
    let first = MODELS.find("\n# case ").unwrap() + 1;
    let (head, tail) = MODELS.split_at(first);
    tail.split("# case ")
        .skip(1)
        .map(|part| {
            let (name, body) = part.split_once('\n').unwrap();
            (name, format!("{head}{body}"))
        })
        .collect()
}

fn build(model: &str) -> Result<Model, BuildError> {
    let files = BTreeMap::from([("model", model), ("solver", SOLVER)]);
    Model::parse_with(SCENE, &files, true)
}

fn row(model: &Model, body: usize) -> [f64; 14] {
    let b = &model.system().bodies()[body];
    let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
    [
        model.system().time(),
        p.x,
        p.y,
        p.z,
        q.w,
        q.x,
        q.y,
        q.z,
        v.x,
        v.y,
        v.z,
        w.x,
        w.y,
        w.z,
    ]
}

#[test]
fn every_kind_steps_as_the_compiled_parser() {
    let rows: Vec<Vec<f64>> = REFERENCE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut forces = include_str!("mbs-yaml-map-forces.csv").lines();
    let cases = cases();
    assert_eq!(rows.len(), cases.len() * 21 * 2);
    for (i, (name, text)) in cases.iter().enumerate() {
        let mut model = build(text).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!(model.tsdas.len(), usize::from(name.starts_with("tsda_")));
        let mut worst = [0f64; 2];
        let mut x = 0.;
        for step in 0..=20 {
            if step > 0 {
                if *name == "tsda_map_stops" {
                    let row = forces
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|x| x.parse::<f64>().unwrap())
                        .collect::<Vec<_>>();
                    assert_eq!(row.len(), 5);
                    assert_eq!(row[0], step as f64);
                    let state = model.system().spring_state(model.tsdas[0].1).unwrap();
                    assert!((state.length - row[1]).abs() < 3e-15);
                    assert!((state.velocity - row[2]).abs() < 2e-12);
                    assert!((state.force - row[3]).abs() < 1e-9);
                    // This case stays within the first 2 mm of both default curves.
                    let travel = state.length.clamp(0.4995, 0.5005) - state.length;
                    assert!((100_000. * travel - row[4]).abs() < 1e-9);
                }
                let t = model.system().time();
                x += 1e-3 * (5. * t).cos();
                if !model.controllers.is_empty() {
                    let load = Vec3::new(1. + x, -2. + t, 3. * x);
                    model.set_load("c", load).unwrap();
                }
                if name.starts_with("motor_") && name.ends_with("_controller") {
                    let scale = if name.contains("position") { 0.1 } else { 1. };
                    model
                        .set_actuation("m", scale * (0.4 + x + 2. * t))
                        .unwrap();
                }
                model
                    .step()
                    .unwrap_or_else(|| panic!("{name}: step {step}"));
            }
            for body in 0..2 {
                let want = &rows[(i * 21 + step) * 2 + body];
                assert_eq!(want[..3], [i as f64, step as f64, body as f64]);
                for (k, (got, want)) in row(&model, body + 1).iter().zip(&want[3..]).enumerate() {
                    let kind = usize::from(k > 7);
                    worst[kind] = worst[kind].max((got - want).abs());
                }
            }
        }
        println!(
            "{name}: position {:.1e} velocity {:.1e}",
            worst[0], worst[1]
        );
        let bounds = bounds(name);
        assert!(
            worst[0] <= bounds[0] && worst[1] <= bounds[1],
            "{name}: {worst:?} above {bounds:?}"
        );
    }
    assert_eq!(forces.next(), None);
}

/// The text of one model.
fn case(name: &str) -> String {
    cases().into_iter().find(|c| c.0 == name).unwrap().1
}

/// A position motor reaches the actuation of the end of its step. The compiled motor solves the step with the constraint
/// error of its last update, so it follows the actuation of the step before.
#[test]
fn a_controlled_position_motor_follows_its_actuation_unless_compiled() {
    let text = case("motor_linear_position_controller");
    for (quirks, end) in [(false, 0.1 * 0.02), (true, 0.1 * 0.019)] {
        let files = BTreeMap::from([("model", text.as_str()), ("solver", SOLVER)]);
        let mut model = Model::parse_with(SCENE, &files, quirks).unwrap();
        let mut position = 0.;
        for _ in 0..20 {
            let t = model.system().time();
            model.set_actuation("m", 0.1 * t).unwrap();
            model.step().unwrap();
            position += 1e-3 * model.motor_speed(model.motor("m").unwrap());
        }
        // The sum of the speeds at the ends of the steps is the position to first order. Measured: 4.0e-7.
        assert!((position - end).abs() < 2e-6, "{quirks}: {position}");
    }
}

/// `MbsDescription::read_model` refuses a shells block, for which the compiled parser throws NOT YET IMPLEMENTED.
#[test]
fn unsupported_kinds_are_refused_with_their_name() {
    let text = case("load_force_true_true");
    let shells = format!("{text}  FEA:\n    shells:\n    - name: s\n");
    let e = build(&shells).unwrap_err();
    assert!(e.reason.contains("FEA shells is not implemented"), "{e}");
}
