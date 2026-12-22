//! Direct ChSolverSparseLU and penalty ChSolverLumped trajectories.
#[path = "common/distance_constraints.rs"]
mod distance_constraints;
use chrono_rs::{
    physics::System,
    timestepper::{ExplicitMethod, ExplicitStepper},
};
use distance_constraints::{fixture, near};

fn equilibrium(
    sys: &System,
    dv: &[f64],
    multipliers: &[f64],
    factor: f64,
    rhs: &[f64],
    qc: Option<&[f64]>,
) {
    let mut residual = [0.; 12];
    sys.load_residual_mv(&mut residual, dv, factor).unwrap();
    sys.load_residual_cql(&mut residual, multipliers, -1.)
        .unwrap();
    near(&residual, rhs, 2e-13);
    if let Some(qc) = qc {
        let mut gap = qc.to_vec();
        sys.load_constraint_cqv(&mut gap, dv, 1.).unwrap();
        near(&gap, &[0.; 3], 5e-11);
    }
}

#[test]
fn coupled_corrections_and_trajectories() {
    let mut rows = include_str!("distance-solve.csv").lines();
    let mut peak = 0f64;
    let mut solves = 0;
    for model in 0..2 {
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
            let mut sys = fixture(0);
            let mut stepper = ExplicitStepper {
                method,
                penalty: None,
            };
            if model == 1 {
                stepper.set_constraints_as_penalty(Some((20., 3.))).unwrap();
            }
            for stage in 0..6 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 135);
                assert_eq!(&row[..3], &[model as f64, index as f64, stage as f64]);
                let (dt, t, factor) = (row[3], row[4], row[5]);
                if stage == 0 {
                    sys.state_scatter_packed(&row[6..32], t).unwrap();
                    sys.state_scatter_acceleration(&row[32..44]).unwrap();
                    near(&sys.state_gather_reactions().unwrap(), &[0.; 3], 1e-14);
                }
                let state = sys.state_gather().unwrap();
                assert_eq!(state.time, t);
                let (rhs, qc) = (&row[44..56], &row[56..59]);
                if model == 0 {
                    let (dv, l) = sys
                        .state_solve_correction_with_reactions(rhs, qc, factor)
                        .unwrap();
                    near(&dv, &row[59..71], 2e-11);
                    near(&l, &row[71..74], 2e-11);
                    equilibrium(&sys, &dv, &l, factor, rhs, Some(qc));
                }
                let before = sys.state_gather_reactions().unwrap();
                let (a, l) = sys
                    .state_solve_a_with_reactions(
                        &state.x,
                        &state.v,
                        t,
                        dt,
                        stage % 2 == 1,
                        stepper.penalty,
                    )
                    .unwrap();
                peak = peak.max(near(&a, &row[74..86], 2e-10));
                peak = peak.max(near(&l, &row[86..89], 2e-10));
                assert_eq!(before, sys.state_gather_reactions().unwrap());
                let mut force = [0.; 12];
                sys.load_residual_f(&mut force, 1.).unwrap();
                let mut bias = [0.; 3];
                sys.load_constraint_bias(&mut bias, 1., dt / 100., false)
                    .unwrap();
                equilibrium(
                    &sys,
                    &a,
                    &l,
                    1.,
                    &force,
                    if model == 0 { Some(&bias) } else { None },
                );
                let report = sys.step_explicit(dt, stepper).unwrap();
                solves += report.solve_calls;
                assert_eq!(report.solve_calls, row[89] as u64);
                assert_eq!(sys.time(), row[90]);
                near(&sys.state_gather().unwrap().packed(), &row[91..117], 2e-10);
                peak = peak.max(near(
                    &sys.state_gather_acceleration().unwrap(),
                    &row[117..129],
                    2e-10,
                ));
                peak = peak.max(near(
                    &sys.state_gather_reactions().unwrap(),
                    &row[129..132],
                    2e-10,
                ));
                let tension = [0, 1, 2].map(|id| sys.distance_reaction(id).unwrap());
                peak = peak.max(near(&tension, &row[132..], 2e-10));
            }
        }
    }
    assert!(rows.next().is_none());
    assert_eq!(solves, 120);
    println!("{solves} stage solves, peak difference {peak:e}");
}

#[test]
fn signed_reaction_transfer_and_rollback() {
    let mut limits = fixture(1);
    limits.state_scatter_reactions(&[1., 2., -3.]).unwrap();
    assert_eq!(
        [0, 1, 2].map(|i| limits.distance_reaction(i).unwrap()),
        [1., -2., 3.]
    );
    assert!(limits.state_scatter_reactions(&[f64::NAN, 1., 2.]).is_err());
    assert!(limits.state_scatter_reactions(&[0.]).is_err());
    assert_eq!(limits.state_gather_reactions().unwrap(), [1., 2., -3.]);
    let mut sys = fixture(0);
    sys.joints.push(sys.joints[2]);
    sys.state_scatter_reactions(&[1.; 4]).unwrap();
    let mut state = sys.state_gather().unwrap();
    state.x[0] = 1.;
    let before = sys.checkpoint().unwrap();
    assert!(sys
        .state_solve_a(&state.x, &state.v, 1., 0.01, true)
        .is_err());
    assert!(sys
        .state_solve_correction_with_reactions(&[0.; 12], &[0.; 3], 1.)
        .is_err());
    assert!(sys.step_explicit(0.01, ExplicitStepper::default()).is_err());
    assert_eq!(sys.checkpoint().unwrap(), before);
    assert_eq!(sys.state_gather_reactions().unwrap(), [1.; 4]);
}

#[test]
fn packed_solve_restores_bias_pose_after_loading_current_forces() {
    let mut sys = fixture(0);
    let mut trial = sys.state_gather().unwrap();
    trial.x[0] = -0.75;
    trial.x[7] = 2.5;
    trial.v[4] = 1.;
    trial.v[5] = 2.;
    let y = trial.packed();
    let dydt = sys.state_solve(&y, 0.75, 0.01, false).unwrap();
    assert_eq!(&dydt[..12], &trial.v);
    assert_eq!(sys.state_gather().unwrap().packed(), y);
    assert_eq!(sys.time(), 0.75);
    // Trial velocities generate a gyro torque, but scatter=false has
    // already loaded the original rest state's zero forces before bias.
    let mut lhs = [0.; 12];
    sys.load_residual_mv(&mut lhs, &dydt[12..], 1.).unwrap();
    assert!(lhs[3].abs() > 0.);
    let mut bias = [0.; 3];
    sys.load_constraint_bias(&mut bias, 1., 0.0001, false)
        .unwrap();
    let (a, l) = sys
        .state_solve_correction_with_reactions(&[0.; 12], &bias, 1.)
        .unwrap();
    near(&dydt[12..], &a, 1e-13);
    equilibrium(&sys, &a, &l, 1., &[0.; 12], Some(&bias));
}
