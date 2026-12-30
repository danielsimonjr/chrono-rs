//! Elastic YAML bushings in ChParserMbsYAML::Populate and the direct HHT and linearized Euler solves (#582).
use chrono_rs::mbs_yaml::{BuildError, Model, Part};
use std::collections::BTreeMap;

const MODEL: &str = include_str!("mbs-yaml-bushings.yaml");
const SOLVER: &str = include_str!("mbs-yaml-bushing-solver.yaml");
const SCENE: &str = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\nsimulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";

fn build(case: usize, solver: &str) -> Result<Model, BuildError> {
    let mut parts = MODEL.split("\n# case ");
    let head = parts.next().unwrap();
    let (_, joint) = parts.nth(case).unwrap().split_once('\n').unwrap();
    let text = format!("{head}\n{joint}\n");
    Model::parse_with(
        SCENE,
        &BTreeMap::from([("model", text.as_str()), ("solver", solver)]),
        false,
    )
}

#[test]
fn direct_bushing_blocks_match_cpp() {
    for solver in ["SPARSE_LU", "SPARSE_QR"] {
        check_bushings(solver);
    }
}

fn check_bushings(solver: &str) {
    let mut rows = include_str!("mbs-yaml-bushings.csv").lines();
    for (method, integrator, cases) in [
        (0, "HHT", 6),
        (1, "HHT", 6),
        (4, "EULER_IMPLICIT_LINEARIZED", 7),
    ] {
        for case in 0..cases {
            for r in 0..2 {
                let settings = SOLVER
                    .replace("SPARSE_LU", solver)
                    .replace("HHT", integrator)
                    .replace("false", if method == 1 { "true" } else { "false" })
                    .replace("1e-3", if r == 1 { "5e-4" } else { "1e-3" });
                let mut model = build(case, &settings).unwrap();
                assert_eq!(model.system().bodies().len(), 3);
                assert!(model.system().bushing(0).is_some());
                for step in 1..=(4 << r) {
                    let row: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|v| v.parse().unwrap())
                        .collect();
                    assert_eq!(row.len(), 34);
                    model.step().unwrap();
                    let sys = model.system();
                    assert_eq!(
                        row[..5],
                        [
                            case as f64,
                            method as f64,
                            r as f64,
                            step as f64,
                            sys.time()
                        ]
                    );
                    assert_eq!(sys.timestepper_type().name(), integrator);
                    if method == 4 {
                        assert!(sys.implicit_stepper().is_none());
                        assert_eq!(row[5..8], [1.; 3]);
                    } else {
                        assert_eq!(
                            row[5..8],
                            sys.implicit_stepper()
                                .unwrap()
                                .step_counts()
                                .map(|x| x as f64)
                        );
                    }
                    for (id, body) in sys.bodies()[1..].iter().enumerate() {
                        let (p, q, v, w) = (
                            body.position,
                            body.orientation,
                            body.velocity,
                            body.angular_velocity,
                        );
                        for (k, value) in [
                            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
                        ]
                        .iter()
                        .enumerate()
                        {
                            let expected = row[8 + 13 * id + k];
                            // The linearized step uses forward differences. Over the full replay
                            // the C++ LU and QR trajectories separate by up to 2.13e-11 in pose
                            // and 3.87e-8 in velocity. Keep the original HHT limits.
                            let bound = if method != 4 {
                                1e-12
                            } else if k < 7 {
                                5e-11
                            } else {
                                8e-8
                            };
                            assert!(
                                (value - expected).abs() <= bound,
                                "{solver} {integrator} case {case} step {step} body {id} field {k}: {value} vs {expected}"
                            );
                        }
                    }
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_bushing_step_restores_state() {
    for settings in [
        SOLVER.replace("SPARSE_LU", "PSOR"),
        SOLVER.replace("HHT", "EULER_IMPLICIT"),
        SOLVER.replace("HHT", "EULER_IMPLICIT_PROJECTED"),
    ] {
        assert_eq!(build(0, &settings).unwrap_err().part, Part::Integrator);
    }
    for solver in ["SPARSE_LU", "SPARSE_QR"] {
        let settings = SOLVER
            .replace("SPARSE_LU", solver)
            .replace("iterations: 16", "iterations: 1");
        let mut model = build(0, &settings).unwrap();
        let state = model.system().state_gather().unwrap();
        let acc = model.system().state_gather_acceleration().unwrap();
        assert_eq!(model.try_step().unwrap_err().part, Part::Integrator);
        assert_eq!(model.system().time(), 0.);
        assert_eq!(model.system().state_gather().unwrap(), state);
        assert_eq!(model.system().state_gather_acceleration().unwrap(), acc);
    }
}
