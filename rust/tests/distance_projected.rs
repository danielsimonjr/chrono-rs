//! ChTimestepperExplicitProjected with bilateral and unilateral ChLinkDistance.
#[path = "common/distance_constraints.rs"]
mod distance_constraints;
use chrono_rs::{
    solver::ChronoPsor,
    timestepper::{ExplicitMethod, ExplicitStepper, Projection},
};
use distance_constraints::{fixture, near};

#[test]
fn six_projected_methods() {
    let mut rows = include_str!("distance-projected.csv").lines();
    let mut peak = 0f64;
    let mut solves = 0;
    let mut iterations = 0;
    for model in 0..3 {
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
            for penalty in [false, true] {
                let mut sys = fixture(model);
                let mut stepper = ExplicitStepper {
                    method,
                    penalty: None,
                };
                if penalty {
                    stepper.set_constraints_as_penalty(Some((20., 3.))).unwrap();
                }
                for stage in 0..5 {
                    let row: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|s| s.parse().unwrap())
                        .collect();
                    assert_eq!(row.len(), 58);
                    assert_eq!(
                        &row[..4],
                        &[
                            model as f64,
                            index as f64,
                            u8::from(penalty) as f64,
                            stage as f64
                        ]
                    );
                    if stage == 0 {
                        sys.state_scatter_packed(&row[14..40], row[13]).unwrap();
                        sys.state_scatter_acceleration(&row[40..52]).unwrap();
                        continue;
                    }
                    let settings = Projection {
                        stabilization: row[5],
                        max_recovery_speed: row[6],
                        solver: ChronoPsor {
                            max_iterations: row[7] as usize,
                            tolerance: row[8],
                            omega: 0.95,
                            sharpness: 0.9,
                            warm_start: row[9] != 0.,
                        },
                    };
                    let report = sys.step_projected(row[4], stepper, settings).unwrap();
                    assert_eq!(report.solve_calls, row[10] as u64);
                    assert_eq!(report.iterations, row[11] as usize);
                    near(&[report.max_violation], &row[12..13], 2e-12);
                    solves += report.solve_calls;
                    iterations += report.iterations;
                    assert_eq!(sys.time(), row[13]);
                    near(&sys.state_gather().unwrap().packed(), &row[14..40], 2e-12);
                    peak = peak.max(near(
                        &sys.state_gather_acceleration().unwrap(),
                        &row[40..52],
                        2e-10,
                    ));
                    peak = peak.max(near(
                        &sys.state_gather_reactions().unwrap(),
                        &row[52..55],
                        2e-10,
                    ));
                    let tensions = [0, 1, 2].map(|i| sys.distance_reaction(i).unwrap());
                    peak = peak.max(near(&tensions, &row[55..], 2e-10));
                }
            }
        }
    }
    assert_eq!((solves, iterations), (384, 2311));
    assert!(rows.next().is_none());
    println!("{solves} solves, {iterations} projection iterations, peak difference {peak:e}");
}

#[test]
fn rejected_projection_preserves_state_and_reactions() {
    let mut sys = fixture(1);
    let stepper = ExplicitStepper::default();
    sys.state_scatter_reactions(&[1., -1., 0.]).unwrap();
    let before = sys.checkpoint().unwrap();
    let invalid = Projection {
        stabilization: 1.1,
        ..Default::default()
    };
    assert!(sys.step_projected(0.001, stepper, invalid).is_err());
    // The inner prediction succeeds but impulses cannot be converted to
    // finite forces with an overflowing reciprocal step.
    assert!(sys
        .step_projected(1e-310, stepper, Projection::default())
        .is_err());
    assert_eq!(sys.checkpoint().unwrap(), before);
    assert_eq!(sys.state_gather_reactions().unwrap(), [1., -1., 0.]);
}
