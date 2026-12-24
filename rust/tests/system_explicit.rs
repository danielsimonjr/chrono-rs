//! Original ChTimestepper::Advance on two active rigid bodies and a support.
#[path = "common/free_bodies.rs"]
mod free_bodies;
use chrono_rs::{
    joints::{Joint, Mode},
    math::Vec3,
    physics::{Body, Error, System},
    timestepper::{ExplicitMethod, ExplicitStepper},
};
use free_bodies::world;

#[test]
fn explicit_six_methods_over_variable_steps() {
    let mut rows = include_str!("system-explicit.csv").lines();
    let mut solves = 0;
    let mut worst = 0f64;
    for model in [1, 2, 5, 7] {
        for (index, method) in [
            ExplicitMethod::EulerI,
            ExplicitMethod::EulerII,
            ExplicitMethod::SemiImplicitEuler,
            ExplicitMethod::RungeKutta,
            ExplicitMethod::Heun,
            ExplicitMethod::Leapfrog,
        ]
        .into_iter()
        .enumerate()
        {
            let mut stepper = ExplicitStepper {
                method,
                ..Default::default()
            };
            if model & 4 != 0 {
                stepper
                    .set_constraints_as_penalty(Some((500., 0.)))
                    .unwrap();
            }
            let mut sys = world(model);
            let slot = sys.body_mut(0).unwrap().add_accumulator().unwrap();
            for stage in 0..=8 {
                let row: Vec<_> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse::<f64>().unwrap())
                    .collect();
                assert_eq!(row.len(), 45);
                assert_eq!(row[..3], [f64::from(model), index as f64, f64::from(stage)]);
                if stage == 0 {
                    sys.state_scatter_packed(&row[7..33], 0.).unwrap();
                    sys.state_scatter_acceleration(&row[33..]).unwrap();
                } else {
                    if stage == 3 {
                        assert!(sys.body_mut(0).unwrap().accumulate_torque(
                            slot,
                            Vec3::new(1.25, -0.25, 0.75),
                            true
                        ));
                    }
                    if stage == 6 {
                        assert!(sys.body_mut(0).unwrap().empty_accumulator(slot));
                    }
                    let report = sys.step_explicit(row[3], stepper).unwrap();
                    assert_eq!(report.solve_calls as f64, row[5]);
                    assert_eq!(report.lumping_error, row[6]);
                    solves += report.solve_calls;
                }
                let state = sys.state_gather().unwrap();
                assert_eq!(state.time, row[4]);
                let mut result = state.packed();
                result.extend(sys.state_gather_acceleration().unwrap());
                for (i, (a, b)) in result.iter().zip(&row[7..]).enumerate() {
                    worst = worst.max((a - b).abs());
                    assert!(
                        (a - b).abs() < 2e-13,
                        "{model}/{method:?}/{stage} component {i}: {a} vs {b}"
                    );
                }
                if stage == 4 {
                    sys = System::from_checkpoint(&sys.checkpoint().unwrap()).unwrap();
                }
            }
        }
    }
    assert_eq!(solves, 320);
    assert!(rows.next().is_none());
    eprintln!("Largest explicit component difference {worst:e}");
}

#[test]
fn stage_failure_preserves_queued_load_and_time() {
    let mut sys = System::default();
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.apply_force(Vec3::X);
    sys.add_body(body);
    let before = sys.checkpoint().unwrap();
    let stepper = ExplicitStepper {
        method: ExplicitMethod::RungeKutta,
        ..Default::default()
    };
    // The first RK stage is finite. The next predicted position overflows.
    for dt in [0., -1., f64::NAN, 1e155] {
        assert!(sys.step_explicit(dt, stepper).is_err());
        assert_eq!(sys.checkpoint().unwrap(), before);
    }
    sys.step_explicit(0.125, stepper).unwrap();
    assert_eq!(sys.body(0).unwrap().velocity, 0.125 * Vec3::X);
    assert_eq!(sys.applied_load(0).unwrap().force, Vec3::X);
    sys.step_explicit(0.125, stepper).unwrap();
    assert_eq!(sys.body(0).unwrap().velocity, 0.125 * Vec3::X);
    assert_eq!(sys.applied_load(0).unwrap().force, Vec3::ZERO);
    sys.add_body(Body::new(1., Vec3::Y).unwrap());
    sys.joints.push(Joint::Distance {
        a: 0,
        b: 1,
        length: 1.,
        mode: Mode::MaxDistance,
    });
    assert_eq!(
        sys.step_explicit(0.125, stepper),
        Err(Error::ConstraintFailure)
    );
}
