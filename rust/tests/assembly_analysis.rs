//! C++ ChAssemblyAnalysis reference from slider-assembly.sh BUILD OUT --assembly.
use chrono_rs::{
    constrained_hht::{
        AssemblyExit, AssemblyLevel, AssemblySettings, Constraint, Model, SliderAssembly,
        SliderJoint, SliderPendulum, State,
    },
    linear::LinearError,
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

#[test]
fn all_levels_and_exit_reports() {
    let mut records = include_str!("assembly-analysis.csv").lines();
    let mut worst = [0f64; 5];
    for scenario in 0..5 {
        let mut settings = AssemblySettings::default();
        if scenario > 0 {
            settings.dt = 1. / 1024.;
        }
        if scenario >= 2 {
            settings.max_iterations = if scenario == 2 { 1 } else { 8 };
            settings.bias_interval = 1. / 4096.;
            settings.absolute_tolerance_residual = 1e-11;
            settings.absolute_tolerance_update = if scenario == 4 { 0.1 } else { 0. };
            settings.relative_tolerance_update = 0.;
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
                assert_eq!(r.len(), 54);
                let mut model = predictor(scenario, joint);
                let before = *model.state();
                let report = model.assemble(level, settings).unwrap();
                let state = model.state();
                let counts = model.step_counts();
                assert_eq!(state.time, before.time);
                assert_eq!(counts.solve_calls, report.solve_calls);
                assert_eq!(counts.iterations, report.position_solves as u64);
                assert_eq!(
                    r[..16],
                    [
                        f64::from(joint == SliderJoint::Mate),
                        scenario as f64,
                        action as f64,
                        settings.dt,
                        settings.max_iterations as f64,
                        settings.bias_interval,
                        settings.absolute_tolerance_residual,
                        settings.absolute_tolerance_update,
                        settings.relative_tolerance_update,
                        report.exit_flag as usize as f64,
                        state.time,
                        report.last_iterations as f64,
                        report.last_residual_norm(),
                        report.last_update_norm(),
                        report.solve_calls as f64,
                        counts.setup_calls as f64
                    ]
                );
                let planar = |v: [f64; 12]| [v[0], v[1], v[5], v[6], v[7], v[11]];
                let fields = planar(state.position)
                    .into_iter()
                    .chain(planar(state.velocity))
                    .chain(planar(state.acceleration))
                    .chain(state.multipliers)
                    .chain(report.multipliers);
                for (i, (x, y)) in fields.zip(&r[16..]).enumerate() {
                    let diff = (x - y).abs();
                    let group = match i {
                        0..=5 => 0,
                        6..=11 => 1,
                        12..=17 => 2,
                        18..=27 => 3,
                        _ => 4,
                    };
                    worst[group] = worst[group].max(diff);
                    assert!(
                        diff < if i < 12 { 2e-12 } else { 1e-9 },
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
    eprintln!("worst q/v/a/physical/assembly {worst:?}");
}

struct Moving;
impl Model<1, 1> for Moving {
    fn inertia(&self) -> [f64; 1] {
        [2.]
    }
    fn forces(&self, _: f64, _: &[f64; 1], v: &[f64; 1]) -> [f64; 1] {
        [-v[0]]
    }
    fn constraints(&self, t: f64, q: &[f64; 1]) -> [Constraint<1>; 1] {
        [Constraint {
            value: q[0] - t * t,
            jacobian: [1.],
        }]
    }
    fn constraint_time_derivatives(&self, t: f64, _: &[f64; 1]) -> [f64; 1] {
        [-2. * t]
    }
}

#[test]
fn moving_guide_relative_update_and_velocity_projection() {
    let initial = State {
        time: 2.,
        position: [3.5],
        velocity: [-1.],
        acceleration: [7.],
        multipliers: [8.],
    };
    let settings = AssemblySettings {
        relative_tolerance_update: 0.2,
        bias_interval: 1. / 4096.,
        dt: 1. / 1024.,
        ..Default::default()
    };
    let mut a = initial;
    let report = a.assemble(&Moving, AssemblyLevel::Full, settings).unwrap();
    assert_eq!(report.exit_flag, AssemblyExit::RelTolUpdate);
    assert_eq!(report.last_iterations, 0);
    assert_eq!(report.solve_calls, 3);
    assert!((a.position[0] - 4.).abs() < 1e-14);
    assert!((a.velocity[0] - 4.).abs() < 1e-14);
    assert!((a.acceleration[0] - 2.).abs() < 2e-11);
    assert!((a.multipliers[0] - 8.).abs() < 2e-11);
    let mut b = initial;
    b.assemble(&Moving, AssemblyLevel::Velocity, settings)
        .unwrap();
    assert_eq!(b.position, initial.position);
    assert_eq!(b.acceleration, initial.acceleration);
    assert_eq!(b.multipliers, initial.multipliers);
    assert!((b.velocity[0] - 4.).abs() < 1e-14);
    let mut c = initial;
    c.assemble(&Moving, AssemblyLevel::Acceleration, settings)
        .unwrap();
    assert_eq!(c.velocity, initial.velocity);
    assert!((c.acceleration[0] - 2.).abs() < 1e-13);
    assert!((c.multipliers[0] - 3.).abs() < 1e-13);
}

#[test]
fn invalid_assembly_does_not_modify_state_or_counts() {
    assert_eq!(AssemblyLevel::from_mask(7), Some(AssemblyLevel::Full));
    assert_eq!(AssemblyLevel::from_mask(8), None);
    let mut a = predictor(2, SliderJoint::Lock);
    let before = a.clone();
    let base = AssemblySettings::default();
    for invalid in [
        AssemblySettings { dt: 0., ..base },
        AssemblySettings {
            dt: f64::NAN,
            ..base
        },
        AssemblySettings {
            max_iterations: 257,
            ..base
        },
        AssemblySettings {
            absolute_tolerance_residual: -1.,
            ..base
        },
        AssemblySettings {
            bias_interval: f64::INFINITY,
            ..base
        },
    ] {
        assert_eq!(
            a.assemble(AssemblyLevel::Full, invalid),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(
        a.assemble(
            AssemblyLevel::Full,
            AssemblySettings {
                bias_interval: f64::MAX,
                ..base
            }
        ),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(a.state(), before.state());
    assert_eq!(a.counts(), before.counts());
}
