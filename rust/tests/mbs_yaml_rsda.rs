//! The three tabulated ChLinkRSDA torque functors under implicit Euler, projected Euler and HHT.
use chrono_rs::mbs_yaml::{Model, Part};
use std::collections::BTreeMap;

const SCENE: &str = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\nsimulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const MODELS: &str = include_str!("mbs-yaml-kinds-models.yaml");
const METHODS: [&str; 5] = [
    "EULER_IMPLICIT",
    "EULER_IMPLICIT_PROJECTED",
    "HHT",
    "HHT",
    "EULER_IMPLICIT",
];
const CASES: [&str; 3] = [
    "rsda_nonlinear_spring",
    "rsda_nonlinear_damper",
    "rsda_nonlinear_spring_damper",
];

fn build(s: usize, m: usize, c: usize, r: usize) -> Model {
    let head = MODELS.split_once("\n# case ").unwrap().0;
    let joint = MODELS
        .split_once(&format!("\n# case {}\n", CASES[c]))
        .unwrap()
        .1
        .split("# case ")
        .next()
        .unwrap();
    let text = format!("{head}\n{joint}");
    let solver = include_str!("mbs-yaml-bushing-solver.yaml")
        .replace("HHT", METHODS[m])
        .replace("false", if m == 3 { "true" } else { "false" })
        .replace(
            "iterations: 16",
            if m == 4 {
                "iterations: 1"
            } else {
                "iterations: 16"
            },
        )
        .replace("1e-3", ["1e-3", "5e-4"][r])
        .replace("SPARSE_LU", ["SPARSE_LU", "PSOR"][s]);
    let files = BTreeMap::from([("model", text.as_str()), ("solver", solver.as_str())]);
    Model::parse_with(SCENE, &files, true).unwrap()
}

#[test]
fn nonlinear_rsda_at_trial_poses() {
    let mut rows = include_str!("mbs-yaml-rsda.csv").lines();
    let mut failed = 0;
    for s in 0..2 {
        for (m, method) in METHODS.iter().enumerate() {
            for c in 0..3 {
                for r in 0..2 {
                    let mut model = build(s, m, c, r);
                    for step in 1..=(4 << r) {
                        let row: Vec<f64> = rows
                            .next()
                            .unwrap()
                            .split(',')
                            .map(|v| v.parse().unwrap())
                            .collect();
                        assert_eq!(row.len(), 48);
                        assert_eq!(row[..4], [s as f64, m as f64, c as f64, r as f64]);
                        if row[4] < 0. {
                            assert_eq!((m, row[4]), (4, -2.));
                            let before = model.system().state_gather().unwrap();
                            let reactions = model.constraint_state().unwrap();
                            let link = |model: &Model| {
                                model
                                    .system()
                                    .torsion(0)
                                    .unwrap()
                                    .state(model.system().bodies())
                                    .unwrap()
                            };
                            let prior = link(&model);
                            let err = model.try_step().unwrap_err();
                            assert_eq!(err.part, Part::Integrator);
                            assert_eq!(err.name, *method);
                            assert_eq!(model.system().state_gather().unwrap(), before);
                            assert_eq!(model.constraint_state().unwrap(), reactions);
                            assert_eq!(link(&model), prior);
                            failed += 1;
                            break;
                        }
                        model.try_step().unwrap();
                        let system = model.system();
                        assert_eq!(row[4..6], [step as f64, system.time()]);
                        assert_eq!(
                            row[6..9],
                            system
                                .implicit_stepper()
                                .unwrap()
                                .step_counts()
                                .map(|v| v as f64)
                        );
                        let check = |i: usize, x: f64, tol: f64| {
                            let expected = row[i];
                            assert!(
                                (x - expected).abs() <= tol,
                                "{s} {m} {c} {r} step {step} column {i}: {x} vs {expected}"
                            );
                        };
                        for (b, body) in system.bodies()[1..].iter().enumerate() {
                            let (p, q, v, w) = (
                                body.position,
                                body.orientation,
                                body.velocity,
                                body.angular_velocity,
                            );
                            for (k, x) in [
                                p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
                            ]
                            .into_iter()
                            .enumerate()
                            {
                                check(9 + 13 * b + k, x, if k > 6 { 2e-9 } else { 2e-12 });
                            }
                        }
                        let (gaps, reactions) = model.constraint_state().unwrap();
                        assert_eq!((gaps.len(), reactions.len()), (5, 5));
                        for i in 0..5 {
                            check(35 + i, gaps[i], 3e-13);
                            check(40 + i, reactions[i], 2e-6);
                        }
                        let output = model.output_components().unwrap();
                        let rsda = &output.rsdas[0];
                        check(45, rsda.torque, 2e-9);
                        check(46, rsda.angle, 2e-12);
                        check(47, rsda.velocity, 2e-9);
                    }
                }
            }
        }
    }
    assert_eq!(failed, 12);
    assert!(rows.next().is_none());
}

// Two freely tilting copies should sample the same law. A transverse axis
// reconstructed after the instance rotation would give a different angle.
#[test]
fn translated_and_rotated_instances_keep_the_torque_curve() {
    use chrono_rs::math::{Frame, Quat, Vec3};
    use chrono_rs::mbs_yaml::description::MbsDescription;
    let head = MODELS.split_once("\n# case ").unwrap().0;
    let curve = MODELS
        .split_once("# case rsda_nonlinear_spring_damper\n")
        .unwrap()
        .1
        .split_once("  rsdas:")
        .unwrap()
        .1
        .split("# case ")
        .next()
        .unwrap();
    let mut data = MbsDescription::default();
    data.read_settings("scene", SCENE).unwrap();
    data.read_solver("solver", include_str!("mbs-yaml-bushing-solver.yaml"))
        .unwrap();
    data.read_model("model", &format!("{head}\n  rsdas:{curve}"), "", &|_| true)
        .unwrap();
    let mut model = Model::new(data, false).unwrap();
    model.populate(Frame::IDENTITY, "a_").unwrap();
    model
        .populate(
            Frame::new(Vec3::new(3., 0., 0.), Quat::new(0.8, 0., 0., 0.6)),
            "b_",
        )
        .unwrap();
    for i in 0..=4 {
        if i > 0 {
            model.try_step().unwrap();
        }
        let out = model.output_components().unwrap();
        assert_eq!(out.rsdas.len(), 2);
        let [a, b] = [&out.rsdas[0], &out.rsdas[1]];
        assert!((a.angle - b.angle).abs() < 2e-12);
        assert!((a.velocity - b.velocity).abs() < 2e-9);
        assert!((a.torque - b.torque).abs() < 2e-9);
        let x = a.angle - 0.1_f64.to_radians();
        assert!(x.abs() < 0.5 && a.velocity.abs() < 2.);
        let spring = x * if x < 0. { 30. } else { 50. };
        let damper = a.velocity * if a.velocity < 0. { 0.75 } else { 0.5 };
        assert!((a.torque - (0.4 - spring - damper)).abs() < 1e-12);
    }
    model.depopulate(0).unwrap();
    model.try_step().unwrap();
    let out = model.output_components().unwrap();
    assert_eq!(out.rsdas.len(), 1);
    assert_eq!(out.rsdas[0].name, "b_r");
}
