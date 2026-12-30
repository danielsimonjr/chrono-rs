//! The implicit types of ChSystem::SetTimestepperType on the rigid world, replayed against `core-system-implicit.csv`
//! (src/tests/rust/core-system-implicit.sh): a free spinning body, a rod pendulum and a spring with steps of 0.01 s,
//! and the rod pendulum with steps of 0.02 s and changed Newton settings, 20 steps for each type.
use chrono_rs::{
    joints::{Joint, Mode, Solver},
    math::{Quat, Vec3},
    nonlinear::{Network, StepControl, StepPolicy},
    physics::{Body, CompiledQuirks, Error, ImplicitStepper, System, MAX_STEP_SOLVES},
    timestepper::{TimestepperKind, Type},
    tsda::{ForceLaw, Response},
};

/// Absolute tolerance, declared before the comparison, for every column but the accelerations of the rod scenes. The
/// Newton iterations repeat the C++ arithmetic on the same state.
const TOLERANCE: f64 = 1e-11;
/// Absolute tolerance of the accelerations of the rod scenes 1 and 3 (m/s², rad/s²). They solve the 7x7 saddle system
/// `[c_a M, Cqᵀ; Cq, 0]` by sparse LU where C++ uses Eigen's sparse QR. Newmark and HHT take the acceleration of the
/// last Newton iterate, a sum of corrections each of which carries the rounding of that solve times the condition of
/// the saddle system (multipliers of 10^3 N against corrections of 10 m/s²); the positions and velocities see it only
/// through h² beta and h gamma and stay within [TOLERANCE]. Measured: 4.9e-10.
const ROD_ACCELERATION_TOLERANCE: f64 = 1e-9;

fn scene(kind: usize, timestepper: Type) -> System {
    let mut sys = System::new(Vec3::new(0., -9.81, 0.));
    // ChSolverPSOR, the solver of scenes 0 and 2, ignores the mass factor of HHT. Scenes 1 and 3 use ChSolverSparseQR:
    // any solver but ChronoPsor stands for it.
    sys.set_compiled_quirks(CompiledQuirks {
        psor_mass_factor: true,
        ..Default::default()
    });
    if kind == 1 || kind == 3 {
        sys.joint_solver = Solver::Psor;
    }
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    sys.add_body(ground);
    let (mass, inertia, position) = match kind {
        0 => (2., Vec3::new(0.4, 0.7, 1.1), Vec3::new(1., 0.5, 0.)),
        2 => (1.5, Vec3::new(0.2, 0.3, 0.4), Vec3::new(0., -1., 0.)),
        _ => (1.5, Vec3::new(0.2, 0.3, 0.4), Vec3::new(1., 0.5, 0.)),
    };
    let mut body = Body::new(mass, position).unwrap();
    body.inertia = inertia;
    body.orientation = Quat::from_axis_angle(Vec3::new(1., 2., 3.), 0.3);
    body.velocity = if kind == 0 {
        Vec3::new(1., 0.5, 0.)
    } else {
        Vec3::new(0., 0., 0.5)
    };
    body.angular_velocity = Vec3::new(1.5, -2., 3.);
    let anchor = position + body.orientation.rotate(Vec3::new(-0.2, 0.1, 0.));
    sys.add_body(body);
    match kind {
        1 | 3 => sys.joints.push(Joint::DistanceAt {
            a: 0,
            b: 1,
            local_a: Vec3::ZERO,
            local_b: Vec3::new(-0.2, 0.1, 0.),
            length: anchor.norm(),
            mode: Mode::Rod,
        }),
        2 => {
            let law = ForceLaw {
                rest_length: 0.8,
                spring: Response::Linear(50.),
                damper: Response::Linear(0.5),
                stops: None,
                preload: 0.,
                stop_curves: None,
            };
            sys.add_tsda(0, 1, Vec3::ZERO, Vec3::new(0.1, 0., 0.05), law)
                .unwrap();
        }
        _ => {}
    }
    // Scenes 1 to 3 take one EULER_IMPLICIT_LINEARIZED step first, then switch to the type.
    if kind != 0 {
        sys.step(step_size(kind)).unwrap();
    }
    sys.set_timestepper_type(timestepper).unwrap();
    if kind == 3 {
        let stepper = *sys.implicit_stepper().unwrap();
        let mut controls = stepper.controls;
        controls.max_iterations = 3;
        controls.relative_tolerance = 1e-6;
        controls.state_tolerance = 1e-6;
        controls.multiplier_tolerance = 1e-6;
        let kind = match stepper.kind {
            TimestepperKind::Hht { .. } => TimestepperKind::Hht { alpha: -0.3 },
            TimestepperKind::Newmark { .. } => TimestepperKind::Newmark {
                gamma: 0.5,
                beta: 0.25,
            },
            other => other,
        };
        sys.set_implicit_stepper(kind, controls).unwrap();
    }
    sys
}

fn step_size(kind: usize) -> f64 {
    if kind == 3 {
        0.02
    } else {
        0.01
    }
}

/// The state that a refused step must leave: time, bodies and the stepper.
fn snapshot(sys: &System) -> String {
    format!(
        "{} {:?} {:?}",
        sys.time(),
        sys.bodies(),
        sys.implicit_stepper()
    )
}

fn row(sys: &System) -> Vec<f64> {
    let body = &sys.bodies()[1];
    let stepper = sys.implicit_stepper().unwrap();
    let (p, q, v, w, a, b) = (
        body.position,
        body.orientation,
        body.velocity,
        body.angular_velocity,
        body.acceleration,
        body.angular_acceleration,
    );
    let mut out = vec![sys.time()];
    out.extend(stepper.step_counts().map(|c| c as f64));
    out.extend(stepper.total_counts().map(|c| c as f64));
    out.push(stepper.num_terminated() as f64);
    out.extend([
        p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z, a.x, a.y, a.z, b.x, b.y,
        b.z,
    ]);
    out
}

#[test]
fn implicit_types_replay_compiled_system() {
    let rows: Vec<Vec<f64>> = include_str!("core-system-implicit.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 423);
    let (mut peak, mut rod_peak) = (0f64, 0f64);
    let mut failures = 0;
    let mut current: Option<(usize, usize, System)> = None;
    for values in &rows {
        let (kind, id, step) = (values[0] as usize, values[1] as usize, values[2] as usize);
        if current
            .as_ref()
            .is_none_or(|(k, i, _)| (*k, *i) != (kind, id))
        {
            assert_eq!(step, 1);
            current = Some((kind, id, scene(kind, Type::from_id(id).unwrap())));
        }
        let sys = &mut current.as_mut().unwrap().2;
        let dt = step_size(kind);
        if values.len() == 4 {
            // C++ throws at the smallest HHT step size: the step fails and the state stays.
            let before = snapshot(sys);
            assert_eq!(
                sys.step(dt),
                Err(Error::InvalidStep),
                "scene {kind} type {id} step {step}"
            );
            assert_eq!(snapshot(sys), before);
            failures += 1;
            continue;
        }
        sys.step(dt)
            .unwrap_or_else(|e| panic!("scene {kind} type {id} step {step}: {e:?}"));
        let got = row(sys);
        assert_eq!(got.len() + 3, values.len());
        for (column, (g, e)) in got.iter().zip(&values[3..]).enumerate() {
            let error = (g - e).abs();
            let acceleration = column >= 21 && (kind == 1 || kind == 3);
            if acceleration {
                rod_peak = rod_peak.max(error);
            } else {
                peak = peak.max(error);
            }
            let bound = if acceleration {
                ROD_ACCELERATION_TOLERANCE
            } else {
                TOLERANCE
            };
            assert!(
                error <= bound,
                "scene {kind} type {id} step {step} column {column}: {g} vs {e}"
            );
        }
    }
    assert_eq!(failures, 3);
    println!("largest error {peak:e}, rod accelerations {rod_peak:e}");
}

#[test]
fn switch_keeps_or_resets_the_stepper() {
    let mut sys = scene(1, Type::Hht);
    let stepper = *sys.implicit_stepper().unwrap();
    assert_eq!(stepper.kind, TimestepperKind::Hht { alpha: -0.2 });
    assert_eq!(stepper.controls.max_iterations, 4);
    assert_eq!(
        ImplicitStepper::for_type(Type::Newmark).unwrap().kind,
        TimestepperKind::Newmark {
            gamma: 0.6,
            beta: 0.3
        }
    );
    assert_eq!(
        ImplicitStepper::for_type(Type::Newmark)
            .unwrap()
            .controls
            .max_iterations,
        6
    );
    assert_eq!(
        ImplicitStepper::for_type(Type::EulerImplicitProjected)
            .unwrap()
            .controls
            .max_iterations,
        6
    );
    for kind in [
        Type::EulerImplicitLinearized,
        Type::Heun,
        Type::Custom,
        Type::EulerExplicitI,
    ] {
        assert!(ImplicitStepper::for_type(kind).is_none());
    }
    sys.step(0.01).unwrap();
    let counts = sys.implicit_stepper().unwrap().total_counts();
    assert!(counts[0] > 0);
    // The same type keeps the object and its counts; CUSTOM keeps everything (ChSystem.cpp:476-482).
    sys.set_timestepper_type(Type::Hht).unwrap();
    sys.set_timestepper_type(Type::Custom).unwrap();
    assert_eq!(sys.implicit_stepper().unwrap().total_counts(), counts);
    // Another type makes a new object.
    sys.set_timestepper_type(Type::Trapezoidal).unwrap();
    assert_eq!(sys.implicit_stepper().unwrap().total_counts(), [0; 3]);
    sys.set_timestepper_type(Type::EulerImplicitLinearized)
        .unwrap();
    assert!(sys.implicit_stepper().is_none());
}

#[test]
fn invalid_settings_are_refused_with_the_stepper_unchanged() {
    let mut sys = scene(1, Type::Newmark);
    let before = *sys.implicit_stepper().unwrap();
    let controls = before.controls;
    let refused = [
        (
            TimestepperKind::Newmark {
                gamma: 0.4,
                beta: 0.3,
            },
            controls,
        ),
        (
            TimestepperKind::Newmark {
                gamma: 0.6,
                beta: 0.,
            },
            controls,
        ),
        (
            TimestepperKind::Newmark {
                gamma: 0.6,
                beta: 1.5,
            },
            controls,
        ),
        (TimestepperKind::Hht { alpha: -0.2 }, controls),
        (
            before.kind,
            chrono_rs::timestepper::ImplicitControls {
                max_iterations: 0,
                ..controls
            },
        ),
        (
            before.kind,
            chrono_rs::timestepper::ImplicitControls {
                state_tolerance: -1.,
                ..controls
            },
        ),
        (
            before.kind,
            chrono_rs::timestepper::ImplicitControls {
                relative_tolerance: f64::NAN,
                ..controls
            },
        ),
    ];
    for (kind, controls) in refused {
        assert_eq!(
            sys.set_implicit_stepper(kind, controls),
            Err(Error::InvalidStep)
        );
        assert_eq!(*sys.implicit_stepper().unwrap(), before);
    }
    let mut hht = scene(1, Type::Hht);
    for alpha in [-0.34, 0.01, f64::NAN] {
        let c = hht.implicit_stepper().unwrap().controls;
        assert_eq!(
            hht.set_implicit_stepper(TimestepperKind::Hht { alpha }, c),
            Err(Error::InvalidStep)
        );
    }
    hht.set_implicit_stepper(TimestepperKind::Hht { alpha: -1. / 3. }, controls)
        .unwrap();
    // A system on the default type has no stepper to change.
    let mut plain = scene(1, Type::EulerImplicitLinearized);
    assert_eq!(
        plain.set_implicit_stepper(before.kind, controls),
        Err(Error::InvalidStep)
    );
}

#[test]
fn unsupported_content_leaves_the_state() {
    for kind in [
        Type::EulerImplicit,
        Type::Trapezoidal,
        Type::Newmark,
        Type::Hht,
    ] {
        // Two spheres make a contact pair, which the implicit view does not serve.
        let mut sys = scene(1, kind);
        let mut ball = Body::new(1., Vec3::new(1., 0.5, 0.)).unwrap();
        ball.radius = 0.5;
        sys.add_body(ball);
        sys.body_mut(1).unwrap().radius = 0.5;
        let before = snapshot(&sys);
        assert_eq!(sys.step(0.01), Err(Error::ConstraintFailure));
        assert_eq!(snapshot(&sys), before);
        // A step that does not move time forward is refused.
        let mut sys = scene(1, kind);
        let before = snapshot(&sys);
        for dt in [0., -0.01, f64::NAN, f64::INFINITY] {
            assert_eq!(sys.step(dt), Err(Error::InvalidStep));
            assert_eq!(snapshot(&sys), before);
        }
    }
}

#[test]
fn checkpoint_restores_the_type() {
    let mut sys = scene(2, Type::Trapezoidal);
    sys.set_compiled_quirks(CompiledQuirks::default());
    sys.step(0.01).unwrap();
    let restored = System::from_checkpoint(&sys.checkpoint().unwrap()).unwrap();
    assert_eq!(restored.timestepper_type(), Type::Trapezoidal);
    assert_eq!(
        restored.implicit_stepper().unwrap().kind,
        TimestepperKind::Trapezoidal
    );
}

#[test]
fn hht_mass_factor_with_and_without_the_compiled_psor() {
    // A free body that falls without spin: Newmark and HHT are exact for a constant acceleration, so the documented
    // solve with c_a M gives x = x0 + v0 t + g t²/2 to rounding.
    let free = |quirk: bool| {
        let mut sys = System::new(Vec3::new(0., -9.81, 0.));
        sys.set_compiled_quirks(CompiledQuirks {
            psor_mass_factor: quirk,
            ..Default::default()
        });
        sys.add_body(Body::new(2., Vec3::new(0., 1., 0.)).unwrap());
        sys.body_mut(0).unwrap().velocity = Vec3::new(1., 2., 0.);
        // One linearized step gives the consistent acceleration g.
        sys.step(0.01).unwrap();
        sys.set_timestepper_type(Type::Hht).unwrap();
        sys
    };
    let mut sys = free(false);
    let (x0, v0, t0) = (
        sys.bodies()[0].position,
        sys.bodies()[0].velocity,
        sys.time(),
    );
    for _ in 0..10 {
        sys.step(0.01).unwrap();
    }
    let t = sys.time() - t0;
    let exact = x0 + v0 * t + Vec3::new(0., -9.81, 0.) * (0.5 * t * t);
    assert!((sys.bodies()[0].position - exact).norm() < 1e-12);
    assert_eq!(sys.implicit_stepper().unwrap().step_counts()[0], 1);
    // With the compiled PSOR the same step still converges: a consistent start needs no correction.
    let mut quirk = free(true);
    quirk.step(0.01).unwrap();
    // A change of gravity needs a correction: each iteration removes a fourth of the residual only, and the first step
    // takes the iteration limit where the documented solve takes one iteration.
    let mut documented = free(false);
    documented.gravity = Vec3::new(0., -5., 0.);
    documented.step(0.01).unwrap();
    assert!(documented.implicit_stepper().unwrap().step_counts()[0] <= 2);
    quirk.gravity = Vec3::new(0., -5., 0.);
    let before = snapshot(&quirk);
    assert_eq!(quirk.step(0.01), Err(Error::InvalidStep));
    assert_eq!(snapshot(&quirk), before);
    // Any solver but ChronoPsor solves with c_a M also under the quirk.
    quirk.joint_solver = Solver::Psor;
    quirk.step(0.01).unwrap();
}

#[test]
fn verbose_stepper_writes_the_newton_report() {
    let mut sys = scene(1, Type::Hht);
    sys.step(0.01).unwrap();
    assert!(sys.implicit_log().is_empty());
    sys.set_implicit_verbose(true).unwrap();
    assert!(sys.implicit_stepper().unwrap().verbose);
    sys.step(0.01).unwrap();
    // The lines of ChTimestepperImplicit::OnAdvance with SetVerbose(true).
    assert!(sys.implicit_log().contains("Newton iteration: 0"));
    assert!(sys.implicit_log().contains("Newton converged in"));
    let mut plain = scene(1, Type::EulerImplicitLinearized);
    assert_eq!(plain.set_implicit_verbose(true), Err(Error::InvalidStep));
}

#[test]
fn hht_limits_each_trial_to_the_requested_interval() {
    // Same unit-speed body as CheckEndpoint in core-system-implicit.sh. The
    // following advance detects a controller that retained a short remainder.
    for step_control in [false, true] {
        for (warmup, dt, solves, following) in [
            (1, 0.025, 3, 0.01),
            (1, 0.020, 2, 0.01),
            (5, 0.002, 1, 0.002),
            (5, 0.025, 2, 0.02),
            (5, 0.020, 1, 0.02),
        ] {
            let mut sys = System::new(Vec3::ZERO);
            sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
            sys.body_mut(0).unwrap().velocity = Vec3::new(1., 0., 0.);
            sys.set_timestepper_type(Type::Hht).unwrap();
            let mut hht = *sys.implicit_stepper().unwrap();
            hht.controls.step_control = step_control;
            sys.set_implicit_stepper(hht.kind, hht.controls).unwrap();
            for _ in 0..warmup {
                sys.step(0.01).unwrap();
            }
            let mut target = f64::from(warmup) * 0.01;
            for (interval, expected) in [(dt, solves), (following, 1)] {
                target += interval;
                sys.step(interval).unwrap();
                assert!((sys.time() - target).abs() < 1e-12);
                assert!((sys.bodies()[0].position.x - target).abs() < 1e-12);
                assert!((sys.bodies()[0].velocity.x - 1.).abs() < 1e-12);
                assert_eq!(
                    sys.implicit_stepper().unwrap().step_counts()[2],
                    if step_control { expected } else { 1 }
                );
            }
        }
    }
}

#[test]
fn hht_recovers_from_the_minimum_step() {
    // Same free mass as CheckGrowth in core-system-implicit.sh, through
    // both the rigid system and the nonlinear step controller.
    for (first, min_step, increase_factor, warmup, expected) in [
        (1e-10, 1e-10, 2., 5, [12, 6, 3, 3]),
        (0.001, 0.001, 2., 5, [12, 6, 3, 3]),
        (0.001, 0.0005, 2., 5, [12, 6, 3, 3]),
        (0.001, 0.001, 1.5, 5, [16, 11, 8, 5]),
        (0.001, 0.00025, 1.5, 5, [16, 11, 8, 5]),
        (0.001, 0.001, 2., 4, [24, 12, 6, 3]),
        (0.001, 0.001, 2., 6, [12, 6, 3, 3]),
    ] {
        let mut sys = System::new(Vec3::ZERO);
        sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
        sys.body_mut(0).unwrap().velocity = Vec3::new(1., 0., 0.);
        sys.set_timestepper_type(Type::Hht).unwrap();
        let mut hht = *sys.implicit_stepper().unwrap();
        hht.controls.min_step = min_step;
        hht.controls.increase_factor = increase_factor;
        sys.set_implicit_stepper(hht.kind, hht.controls).unwrap();
        let mut net = Network::new(vec![1.], vec![], Default::default()).unwrap();
        net.initialize(&[0.], &[1.], &[0.]).unwrap();
        let mut control = StepControl {
            min_step,
            ..Default::default()
        };
        let policy = StepPolicy {
            increase_factor,
            ..Default::default()
        };
        for _ in 0..warmup {
            sys.step(first).unwrap();
            net.step_with_policy(first, &[0.], &mut control, policy)
                .unwrap();
        }
        let mut target = first * f64::from(warmup);
        for solves in expected {
            target += 24. * first;
            sys.step(24. * first).unwrap();
            let report = net
                .step_with_policy(24. * first, &[0.], &mut control, policy)
                .unwrap();
            assert_eq!(sys.implicit_stepper().unwrap().step_counts()[2], solves);
            assert_eq!((report.accepted, report.rejected), (solves, 0));
            assert!((sys.time() - target).abs() < 1e-12);
            assert!((sys.bodies()[0].position.x - target).abs() < 1e-12);
            assert!((sys.bodies()[0].velocity.x - 1.).abs() < 1e-12);
            assert!((net.state().time - target).abs() < 1e-12);
            assert!((net.state().displacement[0] - target).abs() < 1e-12);
            assert!((net.state().velocity[0] - 1.).abs() < 1e-12);
        }
    }
}

#[test]
fn one_step_has_bounded_work_after_a_tiny_step() {
    // Growth is considered once per request after a streak of easy solves.
    // One 1e-10 s step followed by a 1 s request would need 1e10 substeps.
    // Even with Newton reports enabled the work and log must stay bounded.
    let tiny = |first: f64| {
        let mut sys = System::new(Vec3::new(0., -9.81, 0.));
        sys.add_body(Body::new(1., Vec3::ZERO).unwrap());
        sys.set_timestepper_type(Type::Hht).unwrap();
        sys.set_implicit_verbose(true).unwrap();
        sys.step(first).unwrap();
        sys
    };
    let mut sys = tiny(1e-10);
    let start = std::time::Instant::now();
    let before = snapshot(&sys);
    let result = sys.step(1.);
    let elapsed = start.elapsed();
    assert!(
        sys.implicit_log().len() < (1 << 20) + 4096,
        "log of {} bytes",
        sys.implicit_log().len()
    );
    assert!(elapsed.as_secs_f64() < 20., "one step took {elapsed:?}");
    assert_eq!(result, Err(Error::InvalidStep));
    assert_eq!(snapshot(&sys), before);
    // C++ grows the size at most once in each step, so a step of 0.1 s after one of 1e-3 s takes 100 substeps of
    // 1e-3 s, well inside the bound.
    let mut sys = tiny(1e-3);
    sys.step(0.1).unwrap();
    let counts = sys.implicit_stepper().unwrap().step_counts();
    assert!(
        counts[2] >= 100 && counts[2] <= MAX_STEP_SOLVES,
        "{counts:?}"
    );
    assert!((sys.time() - 0.101).abs() < 1e-12);
}

#[test]
fn a_failed_step_keeps_the_rod_reactions() {
    // One Newton iteration without step control or acceptance of a terminated solve: the rod pendulum does not
    // converge, the step fails and the reaction of the rod stays that of the last step.
    let mut sys = scene(1, Type::EulerImplicit);
    sys.step(0.01).unwrap();
    let reaction = sys.distance_reaction(0).unwrap();
    assert!(reaction.abs() > 1.);
    let stepper = *sys.implicit_stepper().unwrap();
    let mut controls = stepper.controls;
    controls.max_iterations = 1;
    controls.accept_terminated = false;
    controls.step_control = false;
    sys.set_implicit_stepper(stepper.kind, controls).unwrap();
    let before = snapshot(&sys);
    assert_eq!(sys.step(0.01), Err(Error::ConstraintFailure));
    assert_eq!(snapshot(&sys), before);
    assert_eq!(sys.distance_reaction(0), Some(reaction));
}

#[test]
fn checkpoint_keeps_the_stepper_settings_name_and_threads() {
    // Alpha and the Newton settings changed; HHT keeps its internal step size and success count. A restored system
    // has the same stepper, name and thread counts.
    let mut sys = scene(1, Type::Hht);
    sys.set_compiled_quirks(CompiledQuirks::default());
    let stepper = *sys.implicit_stepper().unwrap();
    let mut controls = stepper.controls;
    controls.max_iterations = 5;
    controls.relative_tolerance = 1e-6;
    sys.set_implicit_stepper(TimestepperKind::Hht { alpha: -0.3 }, controls)
        .unwrap();
    assert!(sys.set_name("rig"));
    sys.set_num_threads(3, 2, 5);
    for _ in 0..3 {
        sys.step(0.01).unwrap();
    }
    let restored = System::from_checkpoint(&sys.checkpoint().unwrap()).unwrap();
    assert_eq!(restored.implicit_stepper(), sys.implicit_stepper());
    assert_eq!(restored.name(), "rig");
    assert_eq!(
        [
            restored.num_threads_chrono(),
            restored.num_threads_collision(),
            restored.num_threads_eigen()
        ],
        [3, 2, 5]
    );
    // The rod reactions, the start of the HHT multipliers, are not in the checkpoint: the restored system takes
    // another Newton iteration in its next step. A free body without rods continues exactly.
    let mut free = scene(0, Type::Hht);
    free.set_compiled_quirks(CompiledQuirks::default());
    free.set_implicit_stepper(TimestepperKind::Hht { alpha: -0.3 }, controls)
        .unwrap();
    for _ in 0..3 {
        free.step(0.01).unwrap();
    }
    let mut copy = System::from_checkpoint(&free.checkpoint().unwrap()).unwrap();
    free.step(0.01).unwrap();
    copy.step(0.01).unwrap();
    assert_eq!(row(&copy), row(&free));
}
