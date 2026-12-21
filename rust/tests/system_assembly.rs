//! C++ ChSystem::DoAssembly reference from slider-assembly.sh BUILD OUT --system-assembly.
use chrono_rs::{
    constrained_hht::{
        AssemblyExit, AssemblyLevel, SliderAssembly, SliderJoint, SliderPendulum,
        SystemAssemblySettings,
    },
    linear::LinearError,
    solver::ChronoPsor,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper},
};

fn predictor(scenario: usize, joint: SliderJoint) -> SliderAssembly {
    let mut model =
        SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap();
    let method = if scenario == 0 {
        ExplicitMethod::EulerII
    } else {
        ExplicitMethod::Heun
    };
    let stepper = ExplicitStepper {
        method,
        penalty: Some(ConstraintPenalty {
            damping: 3.5,
            ..Default::default()
        }),
    };
    let count = match scenario {
        0 => 1,
        1 => 6,
        _ => 12,
    };
    for _ in 0..count {
        model.step_explicit(1. / 128., 10., stepper).unwrap();
    }
    model
}

fn psor(max_iterations: usize) -> ChronoPsor {
    ChronoPsor {
        max_iterations,
        tolerance: 0.,
        omega: 0.95,
        sharpness: 0.9,
        warm_start: false,
    }
}

#[test]
fn direct_and_psor_assembly_residuals() {
    let mut records = include_str!("system-assembly.csv").lines();
    let mut worst = [0f64; 8];
    let mut inaccurate = 0;
    let mut out_of_plane = 0;
    for scenario in 0..5 {
        let mut settings = SystemAssemblySettings::default();
        if scenario == 2 {
            settings.max_iterations = 1;
            settings.absolute_tolerance_residual = 1e-11;
            settings.absolute_tolerance_update = 0.;
            settings.relative_tolerance_update = 0.;
        }
        if scenario >= 3 {
            settings.solver = Some(psor(if scenario == 3 { 2 } else { 7 }));
            if scenario == 4 {
                settings.acceleration_tolerance = 0.01;
            }
        }
        for action in [1, 2, 3, 4, 5, 6, 65535] {
            let level = AssemblyLevel::from_mask(action).unwrap();
            for joint in [SliderJoint::Lock, SliderJoint::Mate] {
                let r: Vec<f64> = records
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 42);
                let mut model = predictor(scenario, joint);
                let before = *model.state();
                let report = model.do_assembly(level, settings).unwrap();
                let state = model.state();
                let counts = model.step_counts();
                assert_eq!(state.time, before.time);
                assert_eq!(counts.solve_calls, report.solve_calls);
                assert_eq!(counts.iterations, report.position_solves as u64);
                if report.exit_flag == AssemblyExit::AccelerationInaccurate {
                    inaccurate += 1;
                }
                assert_eq!(
                    r[..9],
                    [
                        f64::from(joint == SliderJoint::Mate),
                        scenario as f64,
                        action as f64,
                        settings.solver.map_or(0., |v| v.max_iterations as f64),
                        settings.acceleration_tolerance,
                        report.exit_flag as usize as f64,
                        state.time,
                        report.solve_calls as f64,
                        counts.setup_calls as f64
                    ]
                );
                let planar = |v: [f64; 12]| [v[0], v[1], v[5], v[6], v[7], v[11]];
                let fields = [
                    report.model_size,
                    report.position_residual,
                    report.velocity_residual,
                    report.acceleration_error,
                ]
                .into_iter()
                .chain(planar(state.position))
                .chain(planar(state.velocity))
                .chain(planar(state.acceleration))
                .chain(state.multipliers);
                // In four direct solves a discarded 3D quaternion row has
                // residual and scale both around 1e-37. Its raw ratio is
                // one. Check every planar residual, and the full ratio
                // separately whenever those rows do not dominate.
                if (r[11] - r[41]).abs() > 5e-8 {
                    out_of_plane += 1;
                    assert_eq!(scenario, 1);
                    assert!(matches!(action, 3 | 65535));
                    assert_eq!(r[11], 1.);
                    assert!(r[41] < 1e-13);
                } else {
                    assert!((report.velocity_residual - r[11]).abs() < 5e-8);
                }
                for (i, x) in fields.enumerate() {
                    let y = if i == 2 { r[41] } else { r[9 + i] };
                    let diff = (x - y).abs();
                    let group = match i {
                        0..=3 => i,
                        4..=9 => 4,
                        10..=15 => 5,
                        16..=21 => 6,
                        _ => 7,
                    };
                    worst[group] = worst[group].max(diff);
                    assert!(
                        diff < if i < 16 { 2e-11 } else { 1e-9 },
                        "scenario {scenario} {level:?} {joint:?} field {i} {x} vs {y}"
                    );
                }
                if action & 1 == 0 {
                    assert_eq!(state.position, before.position);
                }
                if action & 2 == 0 {
                    assert_eq!(state.velocity, before.velocity);
                }
                if action & 4 == 0 {
                    assert_eq!(state.multipliers, before.multipliers);
                }
            }
        }
    }
    assert!(records.next().is_none());
    assert_eq!(inaccurate, 4);
    assert_eq!(out_of_plane, 4);
    eprintln!("worst size/pos/vel/error/q/v/a/l {worst:?}");
}

#[test]
fn invalid_controls_preserve_history() {
    let mut model = predictor(2, SliderJoint::Lock);
    let before = model.clone();
    let base = SystemAssemblySettings::default();
    for settings in [
        SystemAssemblySettings {
            max_iterations: 0,
            ..base
        },
        SystemAssemblySettings {
            acceleration_tolerance: -1.,
            ..base
        },
        SystemAssemblySettings {
            acceleration_tolerance: f64::NAN,
            ..base
        },
        SystemAssemblySettings {
            solver: Some(psor(0)),
            ..base
        },
        SystemAssemblySettings {
            solver: Some(psor(100001)),
            ..base
        },
    ] {
        assert_eq!(
            model.do_assembly(AssemblyLevel::Full, settings),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(model.state(), before.state());
    assert_eq!(model.counts(), before.counts());
}

#[test]
fn variable_mass_scaled_error_with_moving_constraint() {
    use chrono_rs::constrained_hht::{Constraint, Model, State, SystemAssemblyModel};
    struct Guide;
    impl Model<2, 1> for Guide {
        fn inertia(&self) -> [f64; 2] {
            [1., 4.]
        }
        fn forces(&self, _: f64, _: &[f64; 2], _: &[f64; 2]) -> [f64; 2] {
            [4., -8.]
        }
        fn constraints(&self, t: f64, x: &[f64; 2]) -> [Constraint<2>; 1] {
            [Constraint {
                value: x[0] - x[1] - 2. * t,
                jacobian: [1., -1.],
            }]
        }
        fn constraint_time_derivatives(&self, _: f64, _: &[f64; 2]) -> [f64; 1] {
            [-2.]
        }
    }
    impl SystemAssemblyModel<2, 1> for Guide {
        fn variable_blocks(&self) -> &[(usize, usize)] {
            &[(1, 1), (1, 1)]
        }
        fn model_size(&self, _: f64, _: &[f64; 2]) -> f64 {
            2.
        }
    }
    let mut state = State {
        time: 1.,
        position: [3., 2.],
        velocity: [0., -1.],
        acceleration: [0.; 2],
        multipliers: [0.],
    };
    let settings = SystemAssemblySettings {
        solver: Some(ChronoPsor {
            omega: 0.5,
            max_iterations: 1,
            ..Default::default()
        }),
        ..Default::default()
    };
    let report = state
        .do_assembly(&Guide, AssemblyLevel::Acceleration, settings)
        .unwrap();
    assert_eq!(report.exit_flag, AssemblyExit::AccelerationInaccurate);
    assert_eq!(report.position_residual, 0.25);
    assert_eq!(report.velocity_residual, 1. / 3.);
    // The gross forces 6.4 and 10.4 give a row bound of 9, plus
    // 1e-8 times the global norm times the norm of the constraint row.
    let expected = 3. / (12. + 1e-8 * 85f64.sqrt());
    assert!((report.acceleration_error - expected).abs() < 1e-14);
    let report = state
        .do_assembly(&Guide, AssemblyLevel::Full, Default::default())
        .unwrap();
    assert!(report.position_residual < 1e-14);
    assert!(report.velocity_residual < 1e-14);
    assert!(report.acceleration_error < 1e-14);
}
