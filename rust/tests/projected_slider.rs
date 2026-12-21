//! Full ChSystem traces from src/tests/rust/slider-assembly.sh BUILD OUT --projected.
use chrono_rs::{
    chrono_archive::{ExplicitArchive, ProjectedExplicitArchive},
    constrained_hht::{Constraint, Model, SliderAssembly, SliderJoint, SliderPendulum, State},
    linear::LinearError,
    solver::ChronoPsor,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper, Projection},
};

const METHODS: [ExplicitMethod; 6] = [
    ExplicitMethod::EulerI,
    ExplicitMethod::EulerII,
    ExplicitMethod::SemiImplicitEuler,
    ExplicitMethod::RungeKutta,
    ExplicitMethod::Heun,
    ExplicitMethod::Leapfrog,
];

fn setup(joint: SliderJoint) -> SliderAssembly {
    SliderAssembly::new(SliderPendulum::default(), joint, 0., 0., 0.025, 6., true).unwrap()
}

fn numbers(s: &str) -> Vec<f64> {
    s.split(',').map(|x| x.parse().unwrap()).collect()
}

fn controls(max_iterations: usize, settings: Projection) -> Projection {
    Projection {
        solver: ChronoPsor {
            max_iterations,
            tolerance: 1e-9,
            omega: 0.95,
            sharpness: 0.9,
            warm_start: false,
        },
        ..settings
    }
}

#[test]
fn explicit_prediction_and_lumped_psor_projection() {
    let mut records = include_str!("projected-slider.csv").lines();
    let mut worst = [0f64; 5];
    for penalty in [false, true] {
        for (idx, method) in METHODS.into_iter().enumerate() {
            for joint in [SliderJoint::Lock, SliderJoint::Mate] {
                let kind = f64::from(joint == SliderJoint::Mate);
                let mut model = setup(joint);
                let mut stepper = ExplicitStepper {
                    method,
                    ..Default::default()
                };
                let (ck, cr) = if penalty { (1000., 3.5) } else { (0., 0.) };
                stepper
                    .set_constraints_as_penalty(penalty.then_some((ck, cr)))
                    .unwrap();
                assert_eq!(model.removed_constraints(), 1);
                for frame in 1..=12 {
                    let k = if (5..=8).contains(&frame) { 400. } else { 10. };
                    let projection = match frame {
                        1..=4 => controls(1, Projection::default()),
                        5..=8 => controls(
                            3,
                            Projection {
                                stabilization: 0.5,
                                max_recovery_speed: 0.0001,
                                ..Projection::default()
                            },
                        ),
                        _ => controls(
                            8,
                            Projection {
                                stabilization: 0.9,
                                max_recovery_speed: 0.5,
                                ..Projection::default()
                            },
                        ),
                    };
                    assert_eq!(projection.timestepper_type(), "CUSTOM");
                    let report = model
                        .step_projected(1. / 128., k, stepper, projection)
                        .unwrap();
                    let state = model.state();
                    assert_eq!(report.solve_calls, model.step_counts().solve_calls);
                    let r = numbers(records.next().unwrap());
                    assert_eq!(r.len(), 42);
                    assert_eq!(
                        r[37..41],
                        [
                            projection.stabilization,
                            projection.max_recovery_speed,
                            projection.solver.max_iterations as f64,
                            report.iterations as f64
                        ]
                    );
                    assert_eq!(model.step_counts().iterations, report.iterations as u64);
                    worst[4] = worst[4].max((report.max_violation - r[41]).abs());
                    assert!(worst[4] < 2e-12);
                    assert_eq!(
                        r[..9],
                        [
                            kind,
                            idx as f64,
                            ck,
                            cr,
                            frame as f64,
                            k,
                            state.time,
                            report.solve_calls as f64,
                            report.lumping_error
                        ]
                    );
                    let planar = |v: [f64; 12]| [v[0], v[1], v[5], v[6], v[7], v[11]];
                    let fields = planar(state.position)
                        .into_iter()
                        .chain(planar(state.velocity))
                        .chain(planar(state.acceleration))
                        .chain(state.multipliers);
                    for (i, (x, y)) in fields.zip(&r[9..]).enumerate() {
                        let diff = (x - y).abs();
                        let group = (i / 6).min(3);
                        worst[group] = worst[group].max(diff);
                        assert!(
                            diff < if i < 12 { 2e-12 } else { 2e-10 },
                            "{method:?} {joint:?} penalty {penalty} frame {frame} field {i}: {x} vs {y}"
                        );
                    }
                }
            }
        }
    }
    assert!(records.next().is_none());
    eprintln!("worst q/v/a/l/violation {worst:?}");
}

#[test]
fn projected_wrapper_archive_excludes_inner_method_and_stabilization() {
    for (id, text) in [
        include_str!("projected-archive-0.json"),
        include_str!("projected-archive-1.json"),
    ]
    .into_iter()
    .enumerate()
    {
        let a = ProjectedExplicitArchive::from_json(text).unwrap();
        assert!(ExplicitArchive::from_json(text).is_none());
        assert_eq!(a.penalty_id, (id == 1).then_some(1000000001));
        assert_eq!(
            a.penalty,
            (id == 1).then_some(ConstraintPenalty {
                stiffness: 123.,
                damping: 1.5,
                error: 0.
            })
        );
        let json = a.to_json().unwrap();
        assert_eq!(ProjectedExplicitArchive::from_json(&json), Some(a));
        for invalid in [
            json.replace("ChTimestepperExplicitProjected", "ChTimestepperLeapfrog"),
            json.replace("\"c_penalty\"", "\"stabilization\":0.75,\"c_penalty\""),
        ] {
            assert_ne!(invalid, json);
            assert!(ProjectedExplicitArchive::from_json(&invalid).is_none());
        }
        if let Some(out) = std::env::var_os("CHRONO_PROJECTED_REWRITE_DIR") {
            std::fs::write(
                std::path::Path::new(&out).join(format!("projected-archive-{id}.json")),
                json,
            )
            .unwrap();
        }
    }
}
#[test]
fn rejected_projected_step_preserves_state_and_cached_penalty_rows() {
    let mut a = setup(SliderJoint::Lock);
    let stepper = ExplicitStepper {
        method: ExplicitMethod::Heun,
        penalty: Some(ConstraintPenalty::default()),
    };
    for _ in 0..4 {
        a.step_projected(1. / 128., 10., stepper, Projection::default())
            .unwrap();
    }
    let mut b = a.clone();
    let before = *a.state();
    assert_eq!(
        a.step_projected(1e100, f64::MAX, stepper, Projection::default()),
        Err(LinearError::NumericalBreakdown)
    );
    for invalid in [
        controls(0, Projection::default()),
        controls(100001, Projection::default()),
        Projection {
            stabilization: f64::NAN,
            ..Projection::default()
        },
        Projection {
            max_recovery_speed: -1.,
            ..Projection::default()
        },
    ] {
        assert_eq!(
            a.step_projected(1. / 128., 10., stepper, invalid),
            Err(LinearError::InvalidInput)
        );
    }
    assert_eq!(*a.state(), before);
    assert_eq!(a.counts(), b.counts());
    a.step_projected(1. / 128., 10., stepper, Projection::default())
        .unwrap();
    b.step_projected(1. / 128., 10., stepper, Projection::default())
        .unwrap();
    assert_eq!(a.state(), b.state());
}

#[test]
fn moving_constraint_and_inner_penalty_warm_start() {
    struct Moving;
    impl Model<1, 1> for Moving {
        fn inertia(&self) -> [f64; 1] {
            [2.]
        }
        fn forces(&self, _: f64, _: &[f64; 1], _: &[f64; 1]) -> [f64; 1] {
            [0.]
        }
        fn constraints(&self, t: f64, x: &[f64; 1]) -> [Constraint<1>; 1] {
            [Constraint {
                value: x[0] - t,
                jacobian: [1.],
            }]
        }
        fn constraint_time_derivatives(&self, _: f64, _: &[f64; 1]) -> [f64; 1] {
            [-1.]
        }
    }
    let mut state = State {
        time: 0.,
        position: [-1.],
        velocity: [0.],
        acceleration: [0.],
        multipliers: [99.],
    };
    let stepper = ExplicitStepper {
        penalty: Some(ConstraintPenalty {
            stiffness: 2.,
            ..Default::default()
        }),
        ..Default::default()
    };
    let projection = Projection {
        solver: ChronoPsor {
            max_iterations: 1,
            omega: 0.5,
            warm_start: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let report = state
        .step_projected(&Moving, 0.25, stepper, projection)
        .unwrap();
    // The predictor adds 0.25 and its reaction impulse adds 0.25
    // before a half-relaxed update towards guide velocity 1.
    assert_eq!(report.max_violation, 0.5);
    assert_eq!(state.velocity, [0.75]);
    assert_eq!(state.position, [-0.875]);
    assert_eq!(state.acceleration, [3.]);
    assert_eq!(state.multipliers, [6.]);
}
