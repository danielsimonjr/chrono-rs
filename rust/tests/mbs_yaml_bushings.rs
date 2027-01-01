//! Elastic YAML bushings in ChParserMbsYAML::Populate and direct HHT and Euler solves (#582).
use chrono_rs::mbs_yaml::{BuildError, Model, Part};
use std::collections::BTreeMap;
use std::ops::Range;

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
    let fixture = include_str!("mbs-yaml-bushings.csv");
    assert_eq!(fixture.lines().count(), 312);
    compare_bushings("SPARSE_LU", fixture, 0..4);
}

#[test]
fn sparse_lu_hht_bushing_replay() {
    compare_shared_bushings("SPARSE_LU", 0..2);
}

#[test]
fn sparse_qr_hht_bushing_replay() {
    compare_shared_bushings("SPARSE_QR", 0..2);
}

#[test]
fn sparse_lu_euler_implicit_bushing_replay() {
    compare_shared_bushings("SPARSE_LU", 2..3);
}

#[test]
fn sparse_qr_euler_implicit_bushing_replay() {
    compare_shared_bushings("SPARSE_QR", 2..3);
}

#[test]
fn sparse_lu_euler_implicit_projected_bushing_replay() {
    compare_shared_bushings("SPARSE_LU", 3..4);
}

#[test]
fn sparse_qr_euler_implicit_projected_bushing_replay() {
    compare_shared_bushings("SPARSE_QR", 3..4);
}

#[test]
fn sparse_lu_euler_implicit_linearized_bushing_replay() {
    compare_shared_bushings("SPARSE_LU", 4..5);
}

#[test]
fn sparse_qr_euler_implicit_linearized_bushing_replay() {
    compare_shared_bushings("SPARSE_QR", 4..5);
}

fn compare_shared_bushings(solver: &str, modes: Range<usize>) {
    let fixture = include_str!("mbs-yaml-bushings-both.csv");
    assert_eq!(fixture.lines().count(), 396);
    compare_bushings(solver, fixture, modes);
}

fn compare_bushings(solver: &str, fixture: &str, modes: Range<usize>) {
    let methods = [
        "HHT",
        "HHT",
        "EULER_IMPLICIT",
        "EULER_IMPLICIT_PROJECTED",
        "EULER_IMPLICIT_LINEARIZED",
    ];
    for mode in modes {
        let method = methods[mode];
        let mode_column = mode.to_string();
        let mut rows = fixture
            .lines()
            .filter(|row| row.split(',').nth(1) == Some(mode_column.as_str()));
        let count = if mode < 2 { 6 } else { 7 };
        for case in 0..count {
            for r in 0..2 {
                let settings = SOLVER
                    .replace("SPARSE_LU", solver)
                    .replace("HHT", method)
                    .replace("false", if mode == 1 { "true" } else { "false" })
                    .replace("1e-3", if r == 1 { "5e-4" } else { "1e-3" });
                let mut model = build(case, &settings).unwrap();
                // Build with the corrected, unperturbed bushing load. During
                // the step ChLinkLock reuses the last setup Jacobian for CqᵀL.
                // The build-time compatibility switch would also enable
                // the archived velocity perturbation from before 62ea45934.
                model.compiled_quirks = mode != 4;
                assert!(!model.system().bushing(0).unwrap().compiled_quirks);
                assert_eq!(model.system().timestepper_type().name(), method);
                assert_eq!(model.system().bodies().len(), 3);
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
                        [case as f64, mode as f64, r as f64, step as f64, sys.time()]
                    );
                    if mode == 4 {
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
                            // The 1e-8 Jacobian differences affect the single projected
                            // velocity solve more than the iterated Euler corrections.
                            let bound = match (mode, k) {
                                (2, 10..=12) => 5e-12,
                                (3, 0..=2) => 2.5e-11,
                                (3, 3..=6) => 6e-11,
                                (3, 7..=9) => 1.2e-8,
                                (3, 10..=12) => 7e-8,
                                (4, 0..=6) => 5e-11,
                                (4, _) => 8e-8,
                                _ => 1e-12,
                            };
                            assert!(
                                (value - expected).abs() <= bound,
                                "{solver} {method} case {case} step {step} body {id} field {k}: {value} vs {expected}"
                            );
                        }
                    }
                }
            }
        }
        assert!(rows.next().is_none());
    }
}

#[test]
fn psor_bushing_rejection() {
    for method in ["HHT", "EULER_IMPLICIT", "EULER_IMPLICIT_PROJECTED"] {
        let settings = SOLVER.replace("HHT", method).replace("SPARSE_LU", "PSOR");
        let error = build(0, &settings).unwrap_err();
        assert_eq!(error.part, Part::Integrator);
        assert_eq!(error.name, method);
        assert!(
            error
                .reason
                .contains("bushings only under SPARSE_LU or SPARSE_QR")
        );
    }
}

#[test]
fn failed_bushing_step_restores_state() {
    for (method, solver) in [
        ("HHT", "SPARSE_LU"),
        ("HHT", "SPARSE_QR"),
        ("EULER_IMPLICIT", "SPARSE_LU"),
        ("EULER_IMPLICIT", "SPARSE_QR"),
    ] {
        let settings = SOLVER
            .replace("SPARSE_LU", solver)
            .replace("HHT", method)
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
