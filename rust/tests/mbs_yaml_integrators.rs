//! ChParserMbsYAML::SetIntegrator on rigid joint masks, driven motors and body loads (#554, #582).
use chrono_rs::{
    constrained_hht::JacobianUpdate,
    math::Vec3,
    mbs_yaml::{BuildError, LoadController, Model, MotorController, Part},
    timestepper::TimestepperKind,
};
use std::{cell::RefCell, collections::BTreeMap, rc::Rc};

const MODELS: &str = include_str!("mbs-yaml-kinds-models.yaml");
const ARCHIVE: &str = include_str!("mbs-yaml-integrators-archive.csv");
const REFERENCE: &str = include_str!("mbs-yaml-integrators.csv");
const SCENE: &str = "chrono-version: 11.0\ntype: MBS\nmodel: model\nsolver: solver\n\
    simulation:\n  end_time: 1\n  gravity: [0.5, -1, -9.81]\n";
const METHODS: [&str; 6] = [
    "EULER_IMPLICIT_LINEARIZED",
    "EULER_IMPLICIT",
    "EULER_IMPLICIT_PROJECTED",
    "HHT",
    "HHT",
    "EULER_IMPLICIT",
];
const CASES: [&str; 51] = [
    "joint_lock",
    "motor_rotation_force_constant",
    "motor_rotation_force_sine",
    "motor_linear_force_sine",
    "motor_rotation_force_controller",
    "motor_linear_force_controller",
    "controller_force_true",
    "controller_force_false",
    "controller_torque_true",
    "controller_torque_false",
    "joint_point_line",
    "joint_point_plane",
    "joint_cylindrical",
    "joint_prismatic",
    "joint_universal",
    "motor_rotation_force_polynomial",
    "motor_linear_force_polynomial",
    "motor_rotation_force_data",
    "motor_linear_force_data",
    "motor_rotation_force_repeat",
    "motor_linear_force_repeat",
    "motor_rotation_force_ramp",
    "motor_linear_force_ramp",
    "motor_linear_position_constant",
    "motor_rotation_position_constant",
    "motor_linear_position_sine",
    "motor_linear_speed_constant",
    "motor_rotation_speed_constant",
    "motor_linear_speed_sine",
    "motor_rotation_speed_sine",
    "motor_rotation_position_sine",
    "motor_linear_speed_controller",
    "motor_rotation_speed_controller",
    "motor_linear_speed_polynomial",
    "motor_rotation_speed_polynomial",
    "motor_linear_speed_data",
    "motor_rotation_speed_data",
    "motor_linear_speed_repeat",
    "motor_rotation_speed_repeat",
    "motor_linear_speed_ramp",
    "motor_rotation_speed_ramp",
    "motor_linear_position_polynomial",
    "motor_rotation_position_polynomial",
    "motor_linear_position_data",
    "motor_rotation_position_data",
    "motor_linear_position_repeat",
    "motor_rotation_position_repeat",
    "motor_linear_position_prismatic",
    "motor_rotation_position_revolute",
    "motor_linear_position_controller",
    "motor_rotation_position_controller",
];

#[derive(Default)]
struct Drive {
    start: f64,
    elapsed: f64,
    calls: usize,
    saved: (f64, f64, usize),
    invalid: bool,
}

impl MotorController for Drive {
    fn synchronize(&mut self, time: f64) {
        self.saved = (self.start, self.elapsed, self.calls);
        self.start = time;
    }
    fn advance(&mut self, step: f64) {
        self.elapsed += step;
        self.calls += 1;
    }
    fn actuation(&self) -> f64 {
        if self.invalid {
            return f64::NAN;
        }
        (if self.start < 0.002 { 0.25 } else { -0.3 }) + 30. * self.elapsed
    }
    fn rollback(&mut self) {
        (self.start, self.elapsed, self.calls) = self.saved;
    }
}

impl LoadController for Drive {
    fn synchronize(&mut self, time: f64) {
        MotorController::synchronize(self, time);
    }
    fn advance(&mut self, step: f64) {
        MotorController::advance(self, step);
    }
    fn load(&self) -> Vec3 {
        let x = self.actuation();
        Vec3::new(x, -2. * x, 3. * x)
    }
    fn rollback(&mut self) {
        MotorController::rollback(self);
    }
}

fn settings(s: usize, m: usize, r: usize) -> String {
    let method = METHODS[m];
    let step = ["1e-3", "5e-4"][r];
    let limit = if m == 5 { 1 } else { 16 };
    let modified = m == 4;
    let (solver, sweeps, warm, diagonal) = [
        ("SPARSE_LU", 100, false, true),
        ("PSOR", 100, false, true),
        ("PSOR", 15, true, true),
        ("PSOR", 5, true, true),
        ("SPARSE_QR", 100, false, true),
        ("APGD", 100, false, true),
        ("APGD", 100, true, true),
        ("APGD", 15, false, true),
        ("APGD", 15, true, true),
        ("BARZILAI_BORWEIN", 100, false, true),
        ("BARZILAI_BORWEIN", 15, false, true),
        ("BARZILAI_BORWEIN", 15, true, true),
        ("BARZILAI_BORWEIN", 15, true, false),
        ("MINRES", 100, false, true),
        ("MINRES", 8, false, true),
        ("MINRES", 100, false, false),
        ("MINRES", 100, false, true),
        ("GMRES", 100, false, true),
        ("GMRES", 8, false, true),
        ("GMRES", 100, false, false),
        ("GMRES", 100, false, true),
        ("GMRES", 7, false, true),
        ("GMRES", 9, false, true),
        ("GMRES", 10, false, true),
        ("BICGSTAB", 100, false, true),
        ("BICGSTAB", 100, false, false),
        ("BICGSTAB", 100, false, true),
        ("BICGSTAB", 1, false, true),
        ("MINRES", 100, true, true),
        ("MINRES", 8, true, true),
        ("MINRES", 100, true, false),
        ("MINRES", 100, true, true),
        ("GMRES", 100, true, true),
        ("GMRES", 8, true, true),
        ("GMRES", 100, true, false),
        ("GMRES", 100, true, true),
        ("GMRES", 7, true, true),
        ("GMRES", 9, true, true),
        ("GMRES", 10, true, true),
    ][s];
    let tolerance = if matches!(s, 14..=16 | 18..=23 | 25..=27 | 29..=31 | 33..=38) {
        "\n  tolerance: 1e-13"
    } else {
        ""
    };
    let scaling = if !diagonal {
        "\n  enable_diagonal_preconditioner: false"
    } else {
        ""
    };
    let warm = if warm { "\n  warm_start: true" } else { "" };
    format!("chrono-version: 11.0\ncontact_method: NSC\nintegrator:\n  type: {method}\n  time_step: {step}\n  max_iterations: {limit}\n  rel_tolerance: 1e-6\n  abs_tolerance_states: 1e-9\n  abs_tolerance_multipliers: 1e-7\n  use_stepsize_control: {modified}\n  use_modified_newton: {modified}\nsolver:\n  type: {solver}\n  max_iterations: {sweeps}{warm}{tolerance}{scaling}\n")
}

fn section(case: &str) -> &'static str {
    if let Some(prefix) = case.strip_suffix("_ramp") {
        return section(&format!("{prefix}_repeat"))
            .split_once("        repeat:")
            .unwrap()
            .0;
    }
    let marker = format!("\n# case {case}\n");
    let tail = MODELS.split_once(&marker).unwrap().1;
    tail.split("# case ").next().unwrap()
}

fn build(solver: &str, case: &str, compiled: bool) -> Result<Model, BuildError> {
    let (head, _) = MODELS.split_once("\n# case ").unwrap();
    let lock = if case.starts_with("controller_") {
        section("joint_lock")
    } else {
        ""
    };
    let model = format!("{head}\n{lock}{}", section(case));
    let files = BTreeMap::from([("model", model.as_str()), ("solver", solver)]);
    Model::parse_with(SCENE, &files, compiled)
}

fn check_integrator(model: &Model, m: usize) {
    let system = model.system();
    assert_eq!(system.timestepper_type().name(), METHODS[m]);
    if m == 0 {
        assert!(system.implicit_stepper().is_none());
        return;
    }
    let stepper = system.implicit_stepper().unwrap();
    if m == 2 {
        assert_eq!(stepper.kind, TimestepperKind::EulerImplicitProjected);
        return;
    }
    let c = stepper.controls;
    assert_eq!(c.max_iterations, if m == 5 { 1 } else { 16 });
    assert_eq!(
        [
            c.relative_tolerance,
            c.state_tolerance,
            c.multiplier_tolerance
        ],
        [1e-6, 1e-9, 1e-7]
    );
    assert!(!c.accept_terminated);
    if matches!(m, 3 | 4) {
        assert_eq!(stepper.kind, TimestepperKind::Hht { alpha: -0.2 });
        assert_eq!(
            c.jacobian_update,
            if m == 4 {
                JacobianUpdate::EveryStep
            } else {
                JacobianUpdate::EveryIteration
            }
        );
        assert_eq!(c.step_control, m == 4);
    } else {
        assert_eq!(stepper.kind, TimestepperKind::EulerImplicit);
    }
}

// At 0.5 ms, converting gap roundoff to acceleration divides by beta*h^2
// (9e-8 for HHT). The resulting reactions at startup reach about 1000 N.
// Keep independent absolute limits on poses, velocities, gaps and reactions.
// Measured maxima on the direct controls are 3.4e-13, 3.3e-10, 7.9e-14 and 1.7e-7.
// Modified Newton with PSOR reaches 4.2e-10 in velocity and 3.6e-7 in the multipliers.
const BOUNDS: [f64; 4] = [2e-12, 2e-9, 3e-13, 2e-6];

#[test]
fn nonfinite_trial_motor_sample_leaves_state_unchanged() {
    // The first segment has a finite slope. The second overflows at the
    // implicit trial time, after accepting the sample at t = 0.
    let (head, _) = MODELS.split_once("\n# case ").unwrap();
    for name in [
        "motor_linear_force_data",
        "motor_linear_speed_data",
        "motor_rotation_speed_data",
        "motor_linear_position_data",
        "motor_rotation_position_data",
    ] {
        let data = section(name)
            .replace("[0.0055,", "[0.0005,")
            .replace("[0.03, 0.02]", "[0.0015, 1e308]");
        let model = format!("{head}\n{data}");
        let solver = settings(0, 1, 0);
        let files = BTreeMap::from([("model", model.as_str()), ("solver", solver.as_str())]);
        let mut sim = Model::parse_with(SCENE, &files, false).unwrap();
        let before = sim.system().state_gather().unwrap();
        let reactions = sim.system().state_gather_reactions().unwrap();
        for _ in 0..2 {
            assert_eq!(sim.try_step().unwrap_err().part, Part::Integrator);
            assert_eq!(sim.system().state_gather().unwrap(), before);
            assert_eq!(sim.system().state_gather_reactions().unwrap(), reactions);
        }
    }
}

#[test]
fn constrained_integrators_match_cpp() {
    replay(REFERENCE, History::Current);
    replay(ARCHIVE, History::Archived);
    replay(
        include_str!("mbs-yaml-euler-force-archive.csv"),
        History::ForceSeed,
    );
}

#[test]
fn warm_euler_distinguishes_impulse_force_and_cold_seeds() {
    let solver = settings(3, 1, 0);
    let mut model = build(&solver, CASES[0], true).unwrap();
    model.set_legacy_euler_force_seed(true);
    assert_eq!(model.try_step().unwrap_err().part, Part::Integrator);
    model.set_legacy_euler_force_seed(false);
    model.set_legacy_psor_mass_factor(true);
    model.try_step().unwrap();
    assert_eq!(
        model.system().implicit_stepper().unwrap().step_counts(),
        [7; 3]
    );
    let mut cold = build(
        &solver.replace("warm_start: true", "warm_start: false"),
        CASES[0],
        true,
    )
    .unwrap();
    cold.try_step().unwrap();
    assert_eq!(
        cold.system().implicit_stepper().unwrap().step_counts(),
        [5; 3]
    );
}

#[test]
fn warm_hht_matches_cpp() {
    replay(include_str!("mbs-yaml-hht-warm.csv"), History::WarmHht);
    // A cold solve with the same five sweeps produces a different
    // number of Newton iterations on the lock at 1 ms.
    for (warm, iterations) in [(false, 9), (true, 13)] {
        let solver = settings(3, 3, 0).replace("warm_start: true", &format!("warm_start: {warm}"));
        // Compiled mode preloads the accepted lock Jacobian before
        // scattering the trial state. The default refreshes at the trial.
        let mut ordinary = build(&solver, CASES[0], false).unwrap();
        check_integrator(&ordinary, 3);
        ordinary.try_step().unwrap();
        let mut model = build(&solver, CASES[0], true).unwrap();
        model.try_step().unwrap();
        assert_eq!(
            model.system().implicit_stepper().unwrap().step_counts(),
            [iterations; 3]
        );
    }
}

#[test]
fn implicit_apgd_observes_solver_settings() {
    // First 1 ms step with the constant torque motor. C++ reaches the
    // same Newton count for direct, warm PSOR at 15 and APGD at 100.
    // Limiting APGD to 15 iterations distinguishes all three paths.
    for (s, count) in [(0, 3), (2, 3), (5, 3), (6, 3), (7, 4), (8, 5)] {
        let solver = settings(s, 1, 0);
        let mut model = build(&solver, CASES[1], true).unwrap();
        model.try_step().unwrap();
        assert_eq!(
            model.system().implicit_stepper().unwrap().step_counts(),
            [count; 3]
        );
        if s >= 5 {
            let mut ordinary = build(&solver, CASES[1], false).unwrap();
            check_integrator(&ordinary, 1);
            ordinary.try_step().unwrap();
        }
    }
}

#[test]
fn implicit_apgd_matches_cpp() {
    replay(include_str!("mbs-yaml-implicit-apgd.csv"), History::Apgd);
}

#[test]
fn implicit_gmres_matches_cpp() {
    replay(
        include_str!("mbs-yaml-implicit-gmres.csv"),
        History::ImplicitGmres,
    );
}

#[test]
fn implicit_minres_matches_cpp() {
    replay(
        include_str!("mbs-yaml-implicit-minres.csv"),
        History::ImplicitMinres,
    );
}

#[test]
fn implicit_krylov_observes_the_linear_iteration_budget() {
    // At the first locked step the converged velocities are close, but
    // limiting the correction to eight iterations changes the Newton count.
    for (s, r, count) in [
        (13, 0, 5),
        (13, 1, 4),
        (14, 0, 10),
        (14, 1, 11),
        (17, 0, 5),
        (17, 1, 4),
        (18, 0, 9),
        (18, 1, 9),
        (21, 0, 14),
    ] {
        let solver = settings(s, 1, r);
        let mut model = build(&solver, CASES[0], true).unwrap();
        model.try_step().unwrap();
        assert_eq!(
            model.system().implicit_stepper().unwrap().step_counts(),
            [count; 3]
        );
        let mut ordinary = build(&solver, CASES[0], false).unwrap();
        check_integrator(&ordinary, 1);
        ordinary.try_step().unwrap();
    }
    for solver in [settings(13, 1, 0), settings(17, 1, 0)] {
        let err = build(&solver, "bushing_lock", true).unwrap_err();
        assert!(err.reason.contains("bushings"));
        for (text, reason) in [
            (include_str!("mbs-build-compound-model.yaml"), "collision"),
            (include_str!("mbs-yaml-node-pair.yaml"), "finite elements"),
        ] {
            let files = BTreeMap::from([("model", text), ("solver", solver.as_str())]);
            let err = Model::parse_with(SCENE, &files, true).unwrap_err();
            assert!(err.reason.contains(reason));
        }
    }
}

#[test]
fn implicit_bb_matches_cpp() {
    replay(
        include_str!("mbs-yaml-implicit-bb.csv"),
        History::ImplicitBb,
    );
}

#[test]
fn implicit_bb_observes_solver_settings() {
    // First 1 ms step, constant linear speed. At 15 iterations the warm
    // guess changes the Newton count, as does disabling diagonal scaling.
    for (s, count) in [(9, 4), (10, 4), (11, 5), (12, 6)] {
        let solver = settings(s, 1, 0);
        let mut model = build(&solver, CASES[26], true).unwrap();
        model.try_step().unwrap();
        assert_eq!(
            model.system().implicit_stepper().unwrap().step_counts(),
            [count; 3]
        );
        let mut ordinary = build(&solver, CASES[26], false).unwrap();
        check_integrator(&ordinary, 1);
        ordinary.try_step().unwrap();
    }
}

#[test]
fn hht_bb_observes_solver_settings() {
    // The same speed input requires more corrections with HHT. The
    // modified Newton path still performs just one setup per step.
    for (s, count) in [(9, 6), (10, 6), (11, 7), (12, 8)] {
        for (m, setups) in [(3, count), (4, 1)] {
            let solver = settings(s, m, 0);
            let mut model = build(&solver, CASES[26], true).unwrap();
            model.try_step().unwrap();
            assert_eq!(
                model.system().implicit_stepper().unwrap().step_counts(),
                [count, setups, count]
            );
            let mut ordinary = build(&solver, CASES[26], false).unwrap();
            check_integrator(&ordinary, m);
            ordinary.try_step().unwrap();
        }
    }
}

#[test]
fn hht_bb_matches_cpp() {
    replay(include_str!("mbs-yaml-hht-bb.csv"), History::HhtBb);
}

// Both projected Euler solves start with zero multipliers. For the
// 1 ms lock the solver budget and BB scaling change the velocity and the stored
// reaction from the velocity solve, even after position stabilization.
#[test]
fn projected_apgd_and_bb_observe_solver_settings() {
    // The arm has an offset COM. Set its spin to zero in the C++
    // control and here so the COM and reference frame velocities agree.
    let (head, _) = MODELS.split_once("\n# case ").unwrap();
    let text = format!("{head}\n{}", section("joint_lock")).replace(
        "initial_angular_velocity: [0.3, -0.1, 0.2]",
        "initial_angular_velocity: [0, 0, 0]",
    );
    for (solvers, speed, reaction) in [
        (&[5, 6][..], 0.026159335243541748, -148.68132951291636),
        (&[7, 8][..], 0.02649232207635102, -148.01535584729783),
        (&[9][..], 0.026159335243573834, -148.68132951285222),
        (&[10, 11][..], 0.026159468487612025, -148.68106302477582),
        (&[12][..], 0.026166452692759995, -148.66709461447988),
    ] {
        for &s in solvers {
            let solver = settings(s, 2, 0);
            let files = BTreeMap::from([("model", text.as_str()), ("solver", solver.as_str())]);
            let mut model = Model::parse(SCENE, &files).unwrap();
            check_integrator(&model, 2);
            model.try_step().unwrap();
            assert_eq!(
                model.system().implicit_stepper().unwrap().step_counts(),
                [1, 2, 2]
            );
            assert!((model.system().bodies()[1].velocity.x - speed).abs() <= BOUNDS[1]);
            assert!((model.constraint_state().unwrap().1[0] - reaction).abs() <= BOUNDS[3]);
        }
    }
}

#[test]
fn projected_apgd_matches_cpp() {
    replay(
        include_str!("mbs-yaml-projected-apgd.csv"),
        History::ProjectedApgd,
    );
}

#[test]
fn projected_bb_matches_cpp() {
    replay(
        include_str!("mbs-yaml-projected-bb.csv"),
        History::ProjectedBb,
    );
}

#[test]
fn projected_minres_matches_cpp() {
    replay(
        include_str!("mbs-yaml-projected-minres.csv"),
        History::ProjectedMinres,
    );
}

#[test]
fn projected_minres_warm_matches_cpp() {
    replay(
        include_str!("mbs-yaml-projected-minres-warm.csv"),
        History::ProjectedMinresWarm,
    );
}

#[test]
fn linearized_minres_matches_cpp() {
    replay(
        include_str!("mbs-yaml-linearized-minres.csv"),
        History::LinearizedMinres,
    );
}

#[test]
fn linearized_minres_warm_matches_cpp() {
    replay(
        include_str!("mbs-yaml-linearized-minres-warm.csv"),
        History::LinearizedMinresWarm,
    );
}

#[test]
fn linearized_gmres_warm_matches_cpp() {
    replay(
        include_str!("mbs-yaml-linearized-gmres-warm.csv"),
        History::LinearizedGmresWarm,
    );
}

#[test]
fn projected_minres_starts_with_velocity_and_resets_the_position_solve() {
    // Projected Euler clears the multipliers on both passes. The first
    // velocity agrees with linearized Euler but the second one differs.
    for (s, expected) in [
        (14, [0.03397951025167981, 0.027837558367015167]),
        (29, [0.03203434290036614, 0.029_068_805_022_080_71]),
    ] {
        let solver = settings(s, 2, 0);
        let mut model = build(&solver, CASES[0], true).unwrap();
        assert_eq!(model.max_iterations(), Some(8));
        for vx in expected {
            model.try_step().unwrap();
            assert!((model.system().bodies()[1].velocity.x - vx).abs() <= BOUNDS[1]);
        }
        build(&solver, CASES[0], false).unwrap().try_step().unwrap();
    }
}

#[test]
fn linearized_krylov_warm_uses_velocity_then_impulse() {
    // The first solve has nonzero velocities but zero initial multipliers.
    // The second also seeds the previous reactions scaled by the step size.
    for (s, expected) in [
        (14, [0.03397951025167981, 0.018011525101491458]),
        (29, [0.03203434290036614, 0.02483051872650139]),
        (18, [0.036134145795467434, 0.01874167778926152]),
        (33, [0.0320340479031022, 0.02465556956265282]),
    ] {
        let solver = settings(s, 0, 0);
        let mut model = build(&solver, CASES[0], true).unwrap();
        assert_eq!(model.max_iterations(), Some(8));
        for vx in expected {
            model.try_step().unwrap();
            assert!((model.system().bodies()[1].velocity.x - vx).abs() <= BOUNDS[1]);
        }
        let mut ordinary = build(&solver, CASES[0], false).unwrap();
        ordinary.try_step().unwrap();
    }
}

#[test]
fn linearized_bicgstab_matches_cpp() {
    replay(
        include_str!("mbs-yaml-linearized-bicgstab.csv"),
        History::LinearizedBicgstab,
    );
}

#[test]
fn linearized_bicgstab_checks_the_requested_configuration() {
    let solver = settings(24, 0, 0);
    for (id, expected) in [(24, 0.029108026929896946), (27, 0.10049999999999794)] {
        let mut model = build(&settings(id, 0, 0), CASES[0], true).unwrap();
        assert_eq!(model.max_iterations(), Some(if id == 27 { 1 } else { 100 }));
        model.try_step().unwrap();
        assert!((model.system().bodies()[1].velocity.x - expected).abs() <= BOUNDS[1]);
    }
    for m in [1, 2, 3] {
        let err = build(&settings(24, m, 0), CASES[0], false).unwrap_err();
        assert_eq!(err.name, METHODS[m]);
        assert!(err.reason.contains("BICGSTAB"));
    }
    let warm = build(&format!("{solver}  warm_start: true\n"), CASES[0], true).unwrap_err();
    assert!(warm.reason.contains("cold start"));
    for invalid in [
        solver.replace("iterations: 100", "iterations: 0"),
        solver.replace("iterations: 100", "iterations: 100001"),
        format!("{solver}  tolerance: -1\n"),
    ] {
        let err = build(&invalid, CASES[0], false).unwrap_err();
        assert_eq!(err.part, Part::Solver);
        assert_eq!(err.name, "BICGSTAB");
    }
    let files = BTreeMap::from([
        ("model", include_str!("mbs-build-compound-model.yaml")),
        ("solver", solver.as_str()),
    ]);
    let err = Model::parse_with(SCENE, &files, true).unwrap_err();
    assert_eq!(err.part, Part::Solver);
    assert_eq!(err.name, "BICGSTAB");
    let bushing = build(&solver, "bushing_lock", true).unwrap_err();
    assert!(bushing.reason.contains("bushings"));
}

// A centered lock and a unit X velocity leave a pure constraint residual
// after the first BiCGSTAB update. The next denominator is zero.
#[test]
fn linearized_bicgstab_breakdown_keeps_the_original_state() {
    let scene = SCENE.replace("[0.5, -1, -9.81]", "[0, 0, 0]");
    let header = MODELS.split_once("    - name: ground").unwrap().0;
    let solver = settings(24, 0, 0);
    let lock = section("joint_lock").replace("[0.4, 0.12, 0.33]", "[0, 0, 0]");
    let model = format!(
        "{header}    - name: arm
      location: [0, 0, 0]
      initial_linear_velocity: [1, 0, 0]
      mass: 1
      inertia:
        moments: [1, 1, 1]
    - name: tip
      location: [0, 0, 0]
      fixed: true
{lock}"
    );
    let files = BTreeMap::from([("model", model.as_str()), ("solver", solver.as_str())]);
    let mut sim = Model::parse_with(&scene, &files, true).unwrap();
    let before = sim.system().state_gather().unwrap();
    let rows = sim.constraint_state().unwrap();
    for _ in 0..2 {
        assert_eq!(sim.try_step().unwrap_err().name, METHODS[0]);
        assert_eq!(sim.system().state_gather().unwrap(), before);
        assert_eq!(sim.constraint_state().unwrap(), rows);
    }
}

#[test]
fn projected_gmres_matches_cpp() {
    replay(
        include_str!("mbs-yaml-projected-gmres.csv"),
        History::ProjectedGmres,
    );
}

#[test]
fn linearized_gmres_matches_cpp() {
    replay(
        include_str!("mbs-yaml-linearized-gmres.csv"),
        History::LinearizedGmres,
    );
}

// The active columns of a fixed endpoint disappear. The other endpoint
// moves with opposite sign when it is the second marker of the guide.
#[test]
fn gmres_fixed_guide_preserves_body_ids() {
    let scene = SCENE.replace("[0.5, -1, -9.81]", "[0, 0, 0]");
    let header = MODELS.split_once("    - name: ground").unwrap().0;
    for (a, b, speed) in [("ground", "tip", -1.5), ("tip", "ground", 1.5)] {
        let motor = section("motor_linear_speed_constant")
            .replace("body1: tip", &format!("body1: {a}"))
            .replace("body2: arm", &format!("body2: {b}"))
            .replace("[0.4, 0.12, 0.33]", "[0, 0, 0]")
            .replace("[0.3, 1, 0.2]", "[1, 0, 0]");
        for order in [["tip", "ground", "free"], ["free", "tip", "ground"]] {
            let mut model = header.to_owned();
            for name in order {
                model.push_str(&format!("    - name: {name}\n      location: [0, 0, 0]\n"));
                if name == "ground" {
                    model.push_str("      fixed: true\n");
                } else {
                    model.push_str("      mass: 2\n      inertia:\n        moments: [1, 1, 1]\n");
                    if name == "free" {
                        model.push_str("      initial_linear_velocity: [0.25, 0, 0]\n");
                    }
                }
            }
            model.push_str(&motor);
            for m in [0, 1, 2] {
                let solver = settings(20, m, 1);
                let files =
                    BTreeMap::from([("model", model.as_str()), ("solver", solver.as_str())]);
                let mut simulation = Model::parse_with(&scene, &files, true).unwrap();
                simulation.try_step().unwrap();
                assert_eq!(simulation.body_names, order);
                for (name, body) in order.into_iter().zip(simulation.system().bodies()) {
                    let vx = match name {
                        "tip" => speed,
                        "free" => 0.25,
                        _ => 0.,
                    };
                    assert!((body.velocity.x - vx).abs() <= BOUNDS[1]);
                }
            }
        }
    }
}

#[test]
fn linearized_motor_frames_are_independent_of_krylov_budget() {
    let case = "motor_linear_speed_constant";
    let minres = build(&settings(13, 0, 1), case, true).unwrap();
    let mut control = build(&settings(18, 0, 1), case, true).unwrap();
    let mut model = build(&settings(17, 0, 1), case, true).unwrap();
    assert_eq!(model.system().joints, minres.system().joints);
    assert_eq!(model.system().joints, control.system().joints);
    assert_eq!(
        model.constraint_state().unwrap(),
        control.constraint_state().unwrap()
    );
    control.try_step().unwrap();
    model.try_step().unwrap();
    assert_ne!(
        model.constraint_state().unwrap(),
        control.constraint_state().unwrap()
    );
}

#[test]
fn krylov_uses_the_requested_settings() {
    for m in [0, 2] {
        for (s, vx) in [
            (13, 0.02910802692989692),
            (14, 0.03397951025167981),
            (17, 0.029108026929896953),
            (18, 0.036134145795467434),
        ] {
            let mut model = build(&settings(s, m, 0), CASES[0], true).unwrap();
            assert_eq!(
                model.max_iterations(),
                Some(if matches!(s, 14 | 18) { 8 } else { 100 })
            );
            model.try_step().unwrap();
            assert!((model.system().bodies()[1].velocity.x - vx).abs() <= BOUNDS[1]);
        }
    }
    for (solver, kind, name) in [
        (13, 0, "MINRES"),
        (28, 0, "MINRES"),
        (28, 2, "MINRES"),
        (17, 0, "GMRES"),
        (32, 0, "GMRES"),
    ] {
        let config = settings(solver, kind, 0);
        let collision = include_str!("mbs-build-compound-model.yaml");
        let files = BTreeMap::from([("model", collision), ("solver", config.as_str())]);
        let err = Model::parse_with(SCENE, &files, true).unwrap_err();
        if kind == 2 {
            assert_eq!(err.part, Part::Integrator);
            assert_eq!(err.name, METHODS[kind]);
            assert_eq!(err.reason, "collision geometry requires linearized Euler");
        } else {
            assert_eq!(err.part, Part::Solver);
            assert_eq!(err.name, name);
        }
        let cables = include_str!("mbs-yaml-node-pair.yaml");
        let files = BTreeMap::from([("model", cables), ("solver", config.as_str())]);
        let err = Model::parse_with(SCENE, &files, true).unwrap_err();
        assert!(err.reason.contains("finite elements"));
        let err = build(&config, "bushing_lock", true).unwrap_err();
        assert!(err.reason.contains("bushings"));
    }
    for (full, m, method) in [(13, 3, "MINRES"), (17, 3, "GMRES")] {
        let err = build(&settings(full, m, 0), CASES[0], false).unwrap_err();
        assert_eq!(err.name, METHODS[m]);
        assert!(err.reason.contains(method));
    }
    for (full, m, method) in [
        (13, 0, "MINRES"),
        (28, 0, "MINRES"),
        (13, 1, "MINRES"),
        (13, 2, "MINRES"),
        (28, 2, "MINRES"),
        (17, 0, "GMRES"),
        (32, 0, "GMRES"),
        (17, 1, "GMRES"),
        (17, 2, "GMRES"),
    ] {
        let solver = settings(full, m, 0);
        if m == 1 || (m == 2 && method == "GMRES") {
            let warm = format!("{solver}  warm_start: true\n");
            let err = build(&warm, CASES[0], true).unwrap_err();
            assert_eq!(err.name, METHODS[m]);
            assert!(err.reason.contains("cold start"));
        }
        for invalid in [
            solver.replace("iterations: 100", "iterations: 0"),
            solver.replace("iterations: 100", "iterations: 100001"),
            format!("{solver}  tolerance: -1\n"),
        ] {
            let err = build(&invalid, CASES[0], false).unwrap_err();
            assert_eq!(err.part, Part::Solver);
            assert_eq!(err.name, method);
        }
    }
}
// The lock distinguishes warm APGD at 15 iterations from the cold
// solve and both 100-iteration controls. Modified Newton reuses its setup.
#[test]
fn hht_apgd_observes_solver_settings() {
    for (s, iterations) in [(5, 8), (6, 8), (7, 8), (8, 10)] {
        for (m, setups) in [(3, iterations), (4, 1)] {
            let solver = settings(s, m, 0);
            let mut ordinary = build(&solver, CASES[0], false).unwrap();
            check_integrator(&ordinary, m);
            ordinary.try_step().unwrap();
            let mut model = build(&solver, CASES[0], true).unwrap();
            model.try_step().unwrap();
            assert_eq!(
                model.system().implicit_stepper().unwrap().step_counts(),
                [iterations, setups, iterations]
            );
        }
    }
}

#[test]
fn hht_apgd_matches_cpp() {
    replay(include_str!("mbs-yaml-hht-apgd.csv"), History::HhtApgd);
}

#[derive(PartialEq)]
enum History {
    Current,
    Archived,
    WarmHht,
    ForceSeed,
    Apgd,
    ProjectedApgd,
    ProjectedBb,
    ProjectedMinres,
    ProjectedMinresWarm,
    LinearizedMinres,
    LinearizedMinresWarm,
    LinearizedGmresWarm,
    ProjectedGmres,
    LinearizedGmres,
    LinearizedBicgstab,
    ImplicitBb,
    ImplicitMinres,
    ImplicitGmres,
    HhtApgd,
    HhtBb,
}

// Extra Newton terminations in the C++ reference at 7–10 GMRES iterations.
// Each tuple identifies the solver settings, model and step size.
fn limited_gmres_stop(s: usize, c: usize, r: usize) -> bool {
    matches!(
        (s, c, r),
        (18, 25..=29 | 31..=33 | 35..=37 | 39 | 50, _)
            | (18, 34 | 38 | 40, 1)
            | (21, 24..=40 | 50, _)
            | (21, 8, 0)
            | (21, 0 | 7 | 43 | 44, 1)
            | (22, 26..=29 | 31 | 33 | 35..=37 | 39 | 50, _)
            | (22, 32, 1)
            | (23, 26, 1)
    )
}

fn replay(reference: &str, history: History) {
    let legacy = history == History::Archived;
    let (solvers, records, stops, output) = match history {
        History::Current => (
            0..5,
            11006,
            375,
            include_str!("mbs-yaml-joint-wrenches.csv"),
        ),
        History::ForceSeed => (
            2..4,
            721,
            101,
            include_str!("mbs-yaml-euler-force-wrenches-archive.csv"),
        ),
        History::Apgd => (
            5..9,
            2355,
            21,
            include_str!("mbs-yaml-implicit-apgd-wrenches.csv"),
        ),
        History::ProjectedApgd => (
            5..9,
            2448,
            0,
            include_str!("mbs-yaml-projected-apgd-wrenches.csv"),
        ),
        History::ImplicitGmres => (
            17..24,
            3685,
            126,
            include_str!("mbs-yaml-implicit-gmres-wrenches.csv"),
        ),
        History::ImplicitMinres => (
            13..17,
            2234,
            45,
            include_str!("mbs-yaml-implicit-minres-wrenches.csv"),
        ),
        History::ImplicitBb => (
            9..13,
            2355,
            21,
            include_str!("mbs-yaml-implicit-bb-wrenches.csv"),
        ),
        History::ProjectedBb => (
            9..13,
            2448,
            0,
            include_str!("mbs-yaml-projected-bb-wrenches.csv"),
        ),
        History::ProjectedMinres => (
            13..17,
            2448,
            0,
            include_str!("mbs-yaml-projected-minres-wrenches.csv"),
        ),
        History::ProjectedMinresWarm => (
            28..32,
            2448,
            0,
            include_str!("mbs-yaml-projected-minres-warm-wrenches.csv"),
        ),
        History::LinearizedMinres => (
            13..17,
            2448,
            0,
            include_str!("mbs-yaml-linearized-minres-wrenches.csv"),
        ),
        History::LinearizedMinresWarm => (
            28..32,
            2448,
            0,
            include_str!("mbs-yaml-linearized-minres-warm-wrenches.csv"),
        ),
        History::LinearizedGmresWarm => (
            32..39,
            4284,
            0,
            include_str!("mbs-yaml-linearized-gmres-warm-wrenches.csv"),
        ),
        History::LinearizedBicgstab => (
            24..28,
            1938,
            0,
            include_str!("mbs-yaml-linearized-bicgstab-wrenches.csv"),
        ),
        History::ProjectedGmres => (
            17..24,
            4284,
            0,
            include_str!("mbs-yaml-projected-gmres-wrenches.csv"),
        ),
        History::LinearizedGmres => (
            17..24,
            4284,
            0,
            include_str!("mbs-yaml-linearized-gmres-wrenches.csv"),
        ),
        History::HhtBb => (
            9..13,
            4648,
            52,
            include_str!("mbs-yaml-hht-bb-wrenches.csv"),
        ),
        History::HhtApgd => (
            5..9,
            4616,
            57,
            include_str!("mbs-yaml-hht-apgd-wrenches.csv"),
        ),
        History::Archived => (0..2, 208, 16, ""),
        History::WarmHht => (
            2..4,
            2286,
            33,
            include_str!("mbs-yaml-hht-warm-wrenches.csv"),
        ),
    };
    let rows: Vec<Vec<f64>> = reference
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), records);
    let mut wrenches = output.lines();
    let mut worst = [0f64; 4];
    let mut failures = 0;
    let linearized_krylov = matches!(
        history,
        History::LinearizedBicgstab
            | History::LinearizedMinresWarm
            | History::LinearizedGmresWarm
            | History::LinearizedMinres
            | History::LinearizedGmres
    );
    let mut point_line_steps = 0;
    let mut index = 0;
    for s in solvers {
        for (m, method) in METHODS.iter().enumerate() {
            if matches!(
                history,
                History::ForceSeed
                    | History::Apgd
                    | History::ImplicitBb
                    | History::ImplicitMinres
                    | History::ImplicitGmres
            ) {
                if m != 1 {
                    continue;
                }
            } else if matches!(
                history,
                History::ProjectedApgd
                    | History::ProjectedBb
                    | History::ProjectedMinres
                    | History::ProjectedMinresWarm
                    | History::ProjectedGmres
            ) {
                if m != 2 {
                    continue;
                }
            } else if matches!(
                history,
                History::WarmHht | History::HhtApgd | History::HhtBb
            ) {
                if !matches!(m, 3 | 4) {
                    continue;
                }
            } else if linearized_krylov {
                if m != 0 {
                    continue;
                }
            } else if (s == 2 && !matches!(m, 1 | 2)) || (s == 3 && m != 1) {
                continue;
            }
            for (c, case) in CASES[..if legacy { 2 } else { CASES.len() }]
                .iter()
                .enumerate()
            {
                for r in 0..2 {
                    if matches!(s, 0 | 4) && m == 4 && *case == "motor_rotation_position_controller"
                    {
                        let solver = settings(s, m, r);
                        build(&solver, case, false).unwrap();
                        for setting in ["use_stepsize_control", "use_modified_newton"] {
                            let supported = solver
                                .replace(&format!("{setting}: true"), &format!("{setting}: false"));
                            build(&supported, case, true).unwrap();
                        }
                    }
                    let mut model = build(&settings(s, m, r), case, true).unwrap();
                    if legacy {
                        model.set_legacy_psor_mass_factor(true);
                    } else if history == History::ForceSeed {
                        model.set_legacy_euler_force_seed(true);
                    }
                    check_integrator(&model, m);
                    let drive = Rc::new(RefCell::new(Drive::default()));
                    let controller = case.contains("controller");
                    let body_controller = case.starts_with("controller_");
                    if body_controller {
                        model.attach_load_controller(drive.clone(), "c", 0).unwrap();
                    } else if controller {
                        model
                            .attach_motor_controller(drive.clone(), "m", 0)
                            .unwrap();
                    }
                    for step in 1..=if s == 27 { 1 } else { 4 << r } {
                        let row = &rows[index];
                        index += 1;
                        assert_eq!(row.len(), 48);
                        assert_eq!(&row[..4], [s as f64, m as f64, c as f64, r as f64]);
                        if row[4] < 0. {
                            assert!(
                                s == 3
                                    && (history == History::ForceSeed
                                        || c == 50
                                        || (c == 25 && m == 3))
                                    || (s == 8 && (c == 50 || (c == 25 && m == 3)))
                                    || (history == History::ImplicitBb && s == 12 && c == 50)
                                    || (history == History::ImplicitGmres
                                        && limited_gmres_stop(s, c, r))
                                    || (history == History::ImplicitMinres
                                        && s == 14
                                        && (matches!(c, 25..=29 | 31 | 33 | 35..=37 | 39 | 50)
                                            || (r == 1 && matches!(c, 24 | 43))))
                                    || m == 5
                                    || legacy && s == 1 && matches!(m, 3 | 4)
                                    || matches!(
                                        (c, m),
                                        (23, 1 | 3 | 4) | (24, 3 | 4) | (25, 4) | (49, 1 | 3 | 4)
                                    )
                                    || c == 50 && r == 1 && matches!(m, 1 | 3)
                            );
                            assert_eq!(row[4], if m == 4 { -1. } else { -2. });
                            let command =
                                |model: &Model| model.motor("m").and_then(|m| model.command(m, 0.));
                            let prior = command(&model);
                            let callback = || {
                                let d = drive.borrow();
                                (d.start, d.elapsed, d.calls)
                            };
                            let previous = callback();
                            let before = model.system().state_gather().unwrap();
                            let reactions = model.system().state_gather_reactions().unwrap();
                            let gaps = model.constraint_state().unwrap().0;
                            let failure = model.try_step().unwrap_err();
                            assert_eq!(failure.part, Part::Integrator);
                            assert_eq!(failure.name, *method);
                            if c >= 26
                                || matches!(
                                    history,
                                    History::ImplicitMinres | History::ImplicitGmres
                                )
                            {
                                // Rejected speed integrals and angle samples must not carry into a retry.
                                assert_eq!(model.try_step().unwrap_err().name, *method);
                            }
                            assert_eq!(before, model.system().state_gather().unwrap());
                            assert_eq!(reactions, model.system().state_gather_reactions().unwrap());
                            assert_eq!(gaps, model.constraint_state().unwrap().0);
                            assert_eq!(callback(), previous);
                            assert_eq!(command(&model), prior);
                            failures += 1;
                            break;
                        }
                        assert_eq!(row[4], step as f64);
                        // Reject a bad command just before the reversal, then retry
                        // against the original C++ row with the same controller.
                        if controller
                            && (m > 0 || linearized_krylov)
                            && model.system().time() == 0.002
                        {
                            let command =
                                |model: &Model| model.motor("m").and_then(|m| model.command(m, 0.));
                            let before = command(&model);
                            drive.borrow_mut().invalid = true;
                            model.try_step().unwrap_err();
                            drive.borrow_mut().invalid = false;
                            assert_eq!(model.system().time(), 0.002);
                            assert_eq!(drive.borrow().elapsed, 0.002);
                            assert_eq!(command(&model), before);
                        }
                        let start = model.system().time();
                        model.try_step().unwrap();
                        if controller {
                            let d = drive.borrow();
                            assert_eq!((d.calls, d.start, d.elapsed), (step, start, row[5]));
                            if !body_controller {
                                assert_eq!(
                                    model.command(model.motor("m").unwrap(), start),
                                    Some(d.actuation())
                                );
                            }
                        }
                        let system = model.system();
                        assert_eq!(system.time(), row[5]);
                        if let Some(it) = system.implicit_stepper() {
                            let cpp = [row[6] as usize, row[7] as usize, row[8] as usize];
                            // The point-line solve at 0.5 ms needs its seventh correction
                            // with both cold and warm starts, even in modified Newton.
                            if history == History::HhtApgd
                                && matches!(s, 7 | 8)
                                && *case == "joint_point_line"
                                && r == 1
                                && step == 1
                            {
                                point_line_steps += 1;
                                let counts = |n| [n, if m == 4 { 1 } else { n }, n];
                                assert_eq!(cpp, counts(7), "row {index}");
                            }
                            assert_eq!(it.step_counts(), cpp, "row {index}");
                        }
                        let mut check = |group: usize, value: f64, col: usize| {
                            let err = (value - row[col]).abs();
                            worst[group] = worst[group].max(err);
                            assert!(
                                err <= BOUNDS[group],
                                "row {index} column {col} {method}: {value} vs {}",
                                row[col]
                            );
                        };
                        for (b, body) in system.bodies().iter().skip(1).enumerate() {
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
                                check(usize::from(k > 6), x, 9 + 13 * b + k);
                            }
                        }
                        let (gaps, reactions) = model.constraint_state().unwrap();
                        assert_eq!(gaps.len(), row[35] as usize);
                        assert_eq!(reactions.len(), gaps.len());
                        for (i, (gap, reaction)) in gaps.iter().zip(reactions).enumerate() {
                            check(2, *gap, 36 + i);
                            check(3, reaction, 42 + i);
                        }
                        if matches!(c, 13 | 14) {
                            let expected: Vec<f64> = wrenches
                                .next()
                                .unwrap()
                                .split(',')
                                .map(|s| s.parse().unwrap())
                                .collect();
                            assert_eq!(expected.len(), 17);
                            assert_eq!(expected[..5], row[..5]);
                            for components in [
                                system.output_components().unwrap(),
                                model.output_components().unwrap(),
                            ] {
                                assert_eq!(components.joints.len(), 1);
                                let joint = &components.joints[0];
                                assert_eq!(joint.violations.len(), gaps.len());
                                for (i, gap) in joint.violations.iter().enumerate() {
                                    check(2, *gap, 36 + i);
                                }
                                let values =
                                    [joint.force1, joint.torque1, joint.force2, joint.torque2]
                                        .into_iter()
                                        .flat_map(|v| [v.x, v.y, v.z]);
                                for (i, (actual, want)) in values.zip(&expected[5..]).enumerate() {
                                    assert!(
                                        (actual - want).abs() <= BOUNDS[3],
                                        "row {index} output {i}: {actual} vs {want}"
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    assert_eq!(
        point_line_steps,
        if history == History::HhtApgd { 4 } else { 0 }
    );
    assert_eq!((index, failures), (rows.len(), stops));
    assert!(wrenches.next().is_none());
    println!("pose, velocity, gap, multiplier errors {worst:?}");
}

// Infer the second applied global force from the summed momentum of
// the locked bodies. Internal reactions cancel. HHT uses gamma = 0.7
// and alpha = -0.2, blending the new and previous residuals in compiled mode.
#[test]
fn controller_force_timing_is_observable() {
    for (m, current, compiled) in [
        (0, 0.31, 0.28),
        (1, 0.31, 0.31),
        (2, 0.31, 0.28),
        (3, 0.301, 0.2968),
    ] {
        for (mode, expected) in [(false, current), (true, compiled)] {
            let mut model = build(&settings(0, m, 0), "controller_force_false", mode).unwrap();
            let mut momentum = |x| {
                model.set_load("c", Vec3::new(x, 0., 0.)).unwrap();
                model.try_step().unwrap();
                let bodies = model.system().bodies();
                2. * bodies[1].velocity.x + 0.5 * bodies[2].velocity.x
            };
            let first = momentum(0.28);
            let force = (momentum(0.31) - first) / 0.001 - 2.5 * 0.5;
            assert!((force - expected).abs() < 1e-10, "{m} {mode}: {force}");
        }
    }
}

#[test]
fn substitution_and_settings_are_observable() {
    let first_y = |solver: &str| {
        let mut model = build(solver, CASES[0], true).unwrap();
        model.try_step().unwrap();
        model.system().bodies()[1].position.y
    };
    let linear = first_y(&settings(0, 0, 0));
    for m in 1..5 {
        let expected = REFERENCE
            .lines()
            .find(|line| line.starts_with(&format!("0,{m},0,0,1,")))
            .unwrap()
            .split(',')
            .nth(10)
            .unwrap()
            .parse::<f64>()
            .unwrap();
        assert!((linear - expected).abs() > 1e-9);
        assert!((first_y(&settings(0, m, 0)) - expected).abs() < BOUNDS[0]);
    }
    // The five-sweep failures in the replay must disappear with warm starts off.
    assert!(
        first_y(&settings(3, 1, 0).replace("warm_start: true", "warm_start: false")).is_finite()
    );
    let psor = settings(1, 2, 0);
    assert!(
        (first_y(&psor) - first_y(&psor.replace("iterations: 100", "iterations: 1"))).abs() > 1e-9
    );
    // Corrected default PSOR honors HHT's mass factor. It converges to the direct result.
    for (c, case) in CASES.into_iter().enumerate() {
        // Compare convergence only when both solvers accept the C++ step.
        let methods: &[usize] = match c {
            23 => &[2],
            24 => &[1, 2],
            25 | 50 => &[1, 2, 3],
            10.. => &[1, 2, 3, 4],
            _ => &[3],
        };
        for &m in methods {
            let solve = |s| {
                let mut model = build(&settings(s, m, 0), case, false).unwrap();
                model.try_step().unwrap();
                model.system().state_gather().unwrap()
            };
            let (direct, sweep) = (solve(0), solve(1));
            for (a, b) in direct.v.iter().zip(&sweep.v) {
                assert!((a - b).abs() < BOUNDS[1]);
            }
        }
    }
}

#[test]
fn reject_invalid_settings_and_unsupported_models_by_method() {
    for m in [1, 3] {
        for (from, to) in [
            ("1e-3", "0"),
            ("states: 1e-9", "states: 0"),
            ("multipliers: 1e-7", "multipliers: -1"),
            ("rel_tolerance: 1e-6", "rel_tolerance: -1"),
            ("iterations: 16", "iterations: 0"),
            ("iterations: 16", "iterations: 100001"),
        ] {
            let err = build(&settings(1, m, 0).replace(from, to), CASES[0], false).unwrap_err();
            assert_eq!(err.part, Part::Integrator);
            assert_eq!(err.name, METHODS[m]);
        }
    }
    let err = build(&settings(0, 3, 0), "bushing_lock", false).unwrap_err();
    assert_eq!(err.part, Part::Integrator);
    assert_eq!(err.name, "HHT");
}

#[test]
fn sparse_qr_requires_independent_rows_and_uses_its_own_factors() {
    let (head, _) = MODELS.split_once("\n# case ").unwrap();
    let linearized = settings(4, 0, 0);
    let cables = include_str!("mbs-yaml-node-pair.yaml");
    let files = BTreeMap::from([("model", cables), ("solver", linearized.as_str())]);
    let err = Model::parse_with(SCENE, &files, true).unwrap_err();
    assert!(err.reason.contains("finite elements"));
    let err = build(&linearized, "bushing_lock", true).unwrap_err();
    assert_eq!(err.part, Part::Integrator);
    assert!(err.reason.contains("bushings"));
    let collision = include_str!("mbs-build-compound-model.yaml");
    let files = BTreeMap::from([("model", collision), ("solver", linearized.as_str())]);
    let err = Model::parse_with(SCENE, &files, true).unwrap_err();
    assert_eq!(err.part, Part::Solver);
    assert_eq!(err.name, "SPARSE_QR");
    assert!(err.reason.contains("collision geometry"));
    let lock = section("joint_lock");
    let duplicate = lock
        .trim_start_matches("  joints:\n")
        .replace("name: j", "name: duplicate");
    let model = format!("{head}\n{lock}{duplicate}");
    for m in [0, 1] {
        let solver = settings(4, m, 0);
        let files = BTreeMap::from([("model", model.as_str()), ("solver", solver.as_str())]);
        let failure = Model::parse_with(SCENE, &files, true).unwrap_err();
        assert_eq!(failure.part, Part::Solver);
        assert_eq!(failure.name, "SPARSE_QR");
        assert!(failure.reason.contains("full-rank"));
        let solve = |s| {
            let mut model = build(&settings(s, m, 0), "joint_lock", true).unwrap();
            model.try_step().unwrap();
            model.constraint_state().unwrap().1
        };
        // Both trajectories satisfy their C++ bounds. The distinct rounding
        // of the Givens rotations also detects silently routing QR through LU.
        assert_ne!(solve(0), solve(4));
    }
}

#[test]
fn sparse_qr_lock_to_ground_removes_the_tip_velocity() {
    let (head, _) = MODELS.split_once("\n# case ").unwrap();
    let lock = section("joint_lock").replace("body1: arm", "body1: ground");
    let model = format!("{head}\n{lock}");
    let solver = settings(4, 0, 0);
    let files = BTreeMap::from([("model", model.as_str()), ("solver", solver.as_str())]);
    let mut world = Model::parse_with(SCENE, &files, true).unwrap();
    world.try_step().unwrap();
    let bodies = world.system().bodies();
    let tip = &bodies[2];
    assert!(tip.velocity.norm() <= BOUNDS[1]);
    assert!(tip.angular_velocity.norm() <= BOUNDS[1]);
    // With the tip in slot 2 the translational rows report the opposite
    // of its arresting force. Their impulse is the free tip momentum.
    let reactions = world.constraint_state().unwrap().1;
    let free_tip = Vec3::new(-0.3, 0.1, 0.2) + world.system().gravity * 1e-3;
    let expected = free_tip * (tip.mass() / 1e-3);
    for (force, want) in reactions.iter().zip([expected.x, expected.y, expected.z]) {
        assert!((force - want).abs() <= BOUNDS[3]);
    }
    // The unconstrained arm has its original velocity plus dt times gravity.
    let free = Vec3::new(0.1, -0.2, 0.05) + world.system().gravity * 1e-3;
    assert!((bodies[1].velocity - free).norm() <= BOUNDS[1]);
}
