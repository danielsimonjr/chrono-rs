//! The solver blocks PSOR, APGD and BARZILAI_BORWEIN of a solver file against the compiled ChParserMbsYAML and system
//! (src/tests/rust/mbs-yaml-solvers.sh), at iteration counts that leave the rows unsolved.
use chrono_rs::mbs_yaml::{BuildError, Model};
use std::collections::BTreeMap;

const MODELS: &str = include_str!("mbs-yaml-kinds-models.yaml");
const REFERENCE: &str = include_str!("mbs-yaml-solvers.csv");
const SCENE: &str = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n\
    simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const SOLVERS: [&str; 9] = [
    "  type: PSOR\n",
    "  type: PSOR\n  max_iterations: 7\n  overrelaxation_factor: 0.8\n  sharpness_factor: 0.9\n",
    "  type: APGD\n",
    "  type: APGD\n  max_iterations: 6\n",
    "  type: BARZILAI_BORWEIN\n  max_iterations: 9\n",
    "  type: BARZILAI_BORWEIN\n  max_iterations: 9\n  enable_diagonal_preconditioner: false\n",
    "  type: PSOR\n  max_iterations: 7\n  warm_start: true\n",
    "  type: APGD\n  max_iterations: 6\n  warm_start: true\n",
    "  type: BARZILAI_BORWEIN\n  max_iterations: 9\n  warm_start: true\n",
];
const CASES: [&str; 7] = [
    "joint_lock",
    "joint_revolute",
    "joint_spherical",
    "distance",
    "motor_rotation_speed_revolute",
    "tsda_linear_spring",
    "bushing_lock",
];
/// Bounds of positions and quaternions (m, 1) and of velocities (m/s, rad/s) for each solver, three times the largest
/// error or more. The iterates of PSOR and of the preconditioned ChSolverBB are those of C++ to rounding (8.9e-16, 1e-12).
/// The others amplify it once they stall: a change of the mass of the arm by one unit in the last place moves the compiled
/// states by 5.9e-10 and 1.7e-6 (APGD, 100 iterations), 5.5e-14 and 1.2e-10 (APGD, 6) and 9.7e-14 and 2.4e-10 (ChSolverBB
/// without preconditioner); the port differs by 1.4e-9 and 3.9e-6, 1.1e-13 and 1.7e-10, 8.2e-13 and 2.0e-9.
const BOUNDS: [[f64; 2]; 9] = [
    [3e-15, 3e-12],
    [3e-15, 3e-12],
    [5e-9, 1.2e-5],
    [4e-13, 6e-10],
    [3e-15, 3e-12],
    [3e-12, 6e-9],
    [3e-15, 3e-12],
    [4e-13, 6e-10],
    [3e-15, 3e-12],
];

fn build(solver: &str, case: &str) -> Result<Model, BuildError> {
    let (head, _) = MODELS.split_once("\n# case ").unwrap();
    let marker = format!("\n# case {case}\n");
    let tail = MODELS.split_once(&marker).unwrap().1;
    let body = tail.split("# case ").next().unwrap();
    let model = format!("{head}\n{body}");
    let solver = format!(
        "chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  \
         time_step: 1e-3\nsolver:\n{solver}"
    );
    let files = BTreeMap::from([("model", model.as_str()), ("solver", solver.as_str())]);
    Model::parse_with(SCENE, &files, true)
}

#[test]
fn each_solver_iterates_as_the_compiled_one() {
    let rows: Vec<Vec<f64>> = REFERENCE
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut failed = false;
    for (s, solver) in SOLVERS.iter().enumerate() {
        for (c, case) in CASES.iter().enumerate() {
            let want: Vec<_> = rows
                .iter()
                .filter(|r| r[0] == s as f64 && r[1] == c as f64)
                .collect();
            if want.last().unwrap()[2] < 0. {
                // The compiled solver throws at its first step; the port refuses the model.
                assert_eq!((case, want.len()), (&"bushing_lock", 3));
                let e = build(solver, case).unwrap_err();
                assert!(e.reason.contains("stiffness and damping blocks"), "{e}");
                continue;
            }
            let mut model = build(solver, case).unwrap_or_else(|e| panic!("{solver}{case}: {e}"));
            assert_eq!(want.len(), 42);
            let mut worst = [0f64; 2];
            for (i, want) in want.iter().enumerate() {
                if i % 2 == 0 && i > 0 {
                    model.step().unwrap();
                }
                let b = &model.system().bodies()[1 + i % 2];
                let (p, q, v, w) = (b.position, b.orientation, b.velocity, b.angular_velocity);
                let got = [
                    p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
                ];
                for (k, (got, want)) in got.iter().zip(&want[5..]).enumerate() {
                    worst[usize::from(k > 6)] = worst[usize::from(k > 6)].max((got - want).abs());
                }
            }
            println!("{s} {case}: {worst:?}");
            // With six iterations of warm APGD the motor reaches 6.38e-13 in position/quaternion
            // and 1.91e-9 in linear/angular velocity over 20 steps. Keep the threefold margin here.
            // Cold APGD and the remaining warm cases keep 4e-13 and 6e-10.
            let bounds = if s == 7 && *case == "motor_rotation_speed_revolute" {
                [2e-12, 6e-9]
            } else {
                BOUNDS[s]
            };
            failed |= worst[0] > bounds[0] || worst[1] > bounds[1];
        }
    }
    assert!(!failed);
}

#[test]
fn a_solver_setting_that_the_system_does_not_take_is_refused() {
    for (solver, name) in [
        ("  type: PSOR\n  max_iterations: 0\n", "max_iterations"),
        ("  type: PSOR\n  max_iterations: 100001\n", "PSOR"),
        ("  type: APGD\n  max_iterations: 100001\n", "APGD"),
        (
            "  type: BARZILAI_BORWEIN\n  max_iterations: 4097\n",
            "BARZILAI_BORWEIN",
        ),
        ("  type: PSOR\n  overrelaxation_factor: 2\n", "PSOR"),
        ("  type: PSOR\n  sharpness_factor: 0\n", "PSOR"),
    ] {
        let e = build(solver, "joint_lock").unwrap_err();
        assert_eq!(e.name, name, "{solver}{e}");
    }
    for (solver, most) in [
        ("PSOR", 100_000),
        ("APGD", 100_000),
        ("BARZILAI_BORWEIN", 4096),
    ] {
        let text = format!("  type: {solver}\n  max_iterations: {most}\n");
        assert_eq!(
            build(&text, "joint_lock").unwrap().max_iterations(),
            Some(most)
        );
    }
}

#[test]
fn warm_start_changes_only_steps_with_history() {
    for &solver in &SOLVERS[6..] {
        let mut cold = build(
            &solver.replace("warm_start: true", "warm_start: false"),
            "joint_lock",
        )
        .unwrap();
        let mut warm = build(solver, "joint_lock").unwrap();
        let tip = |m: &Model| m.system().bodies()[2].velocity;
        for i in 1..=2 {
            cold.step().unwrap();
            warm.step().unwrap();
            let change = (tip(&cold) - tip(&warm)).norm();
            if i == 1 {
                assert_eq!(change, 0., "{solver}");
            } else {
                assert!(
                    change > 1e-8,
                    "{solver} tip velocity changed by {change} m/s"
                );
            }
        }
    }
}
