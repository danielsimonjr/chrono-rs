//! Full ChSystem traces from src/tests/rust/slider-assembly.sh BUILD OUT --explicit.
use chrono_rs::{
    constrained_hht::{Constraint, Model, SliderAssembly, SliderJoint, SliderPendulum, State},
    linear::LinearError,
    timestepper::{ConstraintPenalty, ExplicitMethod, ExplicitStepper},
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

#[test]
fn direct_and_lumped_constraint_reactions_and_bias() {
    let mut records = include_str!("explicit-slider.csv").lines();
    let mut bias = include_str!("explicit-slider-bias.csv").lines();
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
                    let report = model.step_explicit(1. / 128., k, stepper).unwrap();
                    let state = model.state();
                    assert_eq!(report.solve_calls, model.step_counts().solve_calls);
                    let r = numbers(records.next().unwrap());
                    assert_eq!(r.len(), 37);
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
                let r = numbers(bias.next().unwrap());
                assert_eq!(r.len(), 23);
                assert_eq!(r[..3], [kind, idx as f64, f64::from(penalty)]);
                let before = *model.state();
                for (forward, expected) in [(false, &r[3..13]), (true, &r[13..])] {
                    let result = model.constraint_bias(1. / 12800., forward).unwrap();
                    for (x, y) in result.into_iter().zip(expected) {
                        let diff = (x - y).abs();
                        worst[4] = worst[4].max(diff);
                        assert!(diff < 2e-10, "bias {x} vs {y}");
                    }
                }
                assert_eq!(*model.state(), before);
            }
        }
    }
    assert!(records.next().is_none() && bias.next().is_none());
    eprintln!("worst q/v/a/l/bias {worst:?}");
}

#[test]
fn time_dependent_constraint_and_coefficient_scope() {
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
                value: x[0] - t * t,
                jacobian: [1.],
            }]
        }
        fn constraint_time_derivatives(&self, t: f64, _: &[f64; 1]) -> [f64; 1] {
            [-2. * t]
        }
    }
    let initial = State {
        time: 1.,
        position: [1.5],
        velocity: [0.],
        acceleration: [0.],
        multipliers: [0.],
    };
    for forward in [true, false] {
        assert_eq!(
            initial.constraint_bias(&Moving, 0., forward).unwrap(),
            [-2.]
        );
    }
    let mut s = initial;
    s.step_explicit(&Moving, 0.125, ExplicitStepper::default())
        .unwrap();
    assert!((s.acceleration[0] - 2.).abs() < 1e-14);
    assert!((s.multipliers[0] - 4.).abs() < 1e-14);
    for damping in [0., 3.5] {
        let mut s = initial;
        s.step_explicit(
            &Moving,
            0.125,
            ExplicitStepper {
                penalty: Some(ConstraintPenalty {
                    stiffness: 4.,
                    damping,
                    error: 0.,
                }),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(s.acceleration, [-1.]);
        assert_eq!(s.multipliers, [-2.]);
    }
}

#[test]
fn rejected_explicit_step_preserves_state_and_cached_penalty_rows() {
    let mut a = setup(SliderJoint::Lock);
    let stepper = ExplicitStepper {
        method: ExplicitMethod::Heun,
        penalty: Some(ConstraintPenalty::default()),
    };
    for _ in 0..4 {
        a.step_explicit(1. / 128., 10., stepper).unwrap();
    }
    let mut b = a.clone();
    let before = *a.state();
    assert_eq!(
        a.step_explicit(1e100, f64::MAX, stepper),
        Err(LinearError::NumericalBreakdown)
    );
    assert_eq!(*a.state(), before);
    assert_eq!(a.counts(), b.counts());
    a.step_explicit(1. / 128., 10., stepper).unwrap();
    b.step_explicit(1. / 128., 10., stepper).unwrap();
    assert_eq!(a.state(), b.state());
}
