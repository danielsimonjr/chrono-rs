//! One 10 ms step of the HMMWV Pitman arm (ChPitmanArm read with ReadSteeringJSON) on a fixed chassis, replayed against
//! the solvers of src/tests/rust/pitman-solvers.sh. Chrono's ChSolverSparseQR and ChSolverMINRES both solve the
//! bilateral system exactly (rows 0 and 1 agree to 3e-17); Rust solves it with the Barzilai-Borwein projection, which
//! `setJointSolver("minres")` selects. ChSolverPSOR (row 4) is replayed with `Solver::ChronoPsor`.
use chrono_rs::{
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    steering::{set_steering, steering_state, PitmanSpec},
};

// Tolerances, declared before the comparison. The exact solves differ from SparseQR and MINRES by up to 5.0e-9 m in
// position and 2.6e-6 m/s or rad/s in velocity, and the PSOR sweeps by up to 5.3e-9 m and 2.6e-6. The gap does not come
// from the motor step: it is the same with the steering input 0.01, 0.001 and 0.0001 (pitman-solvers.sh run with these
// inputs). It is the motion of the steering link in the first step: Chrono gives the link an angular velocity of
// 2.57e-6 rad/s about Y and 5e-7 m/s, which Rust does not, as when the step closes a small violation of the initial
// assembly that Rust does not see in its rows. The motor angle agrees to 2e-10 rad.
const POSITION: f64 = 1e-8;
const VELOCITY: f64 = 5e-6;
const STEERING: f64 = 0.01;
const DT: f64 = 0.01;

/// Motor angle and rate (Chrono's sign), then the steering link and the Pitman arm: position, velocity, angular velocity.
fn step(solver: Solver) -> Option<Vec<f64>> {
    let text = include_str!("../../data/vehicle/hmmwv/steering/HMMWV_PitmanArm.json");
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = solver;
    let mut chassis = Body::new(2000., Vec3::ZERO).ok()?;
    chassis.fixed = true;
    let chassis = world.add_body(chassis);
    let frame = Frame::new(
        Vec3::new(1.24498, 0., 0.101322),
        Quat::new(0.98699637, 0., 0.16074256, 0.),
    );
    let pitman = PitmanSpec::from_json(text)?.install(&mut world, chassis, frame)?;
    assert!(set_steering(&mut world, pitman.actuator, STEERING));
    world.step(DT).ok()?;
    let s = steering_state(&world, pitman.actuator)?;
    // Rust measures the arm angle about the opposite axis of the Chrono motor.
    let mut out = vec![-s.displacement, -s.velocity];
    for id in [pitman.link, pitman.arm] {
        let b = &world.bodies()[id];
        for v in [b.position, b.velocity, b.angular_velocity] {
            out.extend([v.x, v.y, v.z]);
        }
    }
    Some(out)
}

fn reference() -> Vec<Vec<f64>> {
    include_str!("pitman-solvers.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Largest position and velocity error of `got` against a reference row (without its solver index).
fn errors(got: &[f64], row: &[f64]) -> (f64, f64) {
    assert_eq!(got.len() + 1, row.len());
    let (mut position, mut velocity) = (0_f64, 0_f64);
    for (i, (a, b)) in got.iter().zip(&row[1..]).enumerate() {
        let e = (a - b).abs();
        // Index 0 is the motor angle; per body 0..3 is the position, the rest velocities.
        if i == 0 || (i >= 2 && (i - 2) % 9 < 3) {
            position = position.max(e);
        } else {
            velocity = velocity.max(e);
        }
    }
    (position, velocity)
}

#[test]
fn minres_and_psor_match_chrono() {
    let rows = reference();
    assert_eq!(rows.len(), 6);
    let exact = step(Solver::BarzilaiBorwein).unwrap();
    for (solver, row) in [
        (Solver::BarzilaiBorwein, 0),
        (Solver::BarzilaiBorwein, 1),
        (Solver::ChronoPsor, 4),
    ] {
        let got = if row == 4 {
            step(solver).unwrap()
        } else {
            exact.clone()
        };
        let (p, v) = errors(&got, &rows[row]);
        eprintln!("pitman-solvers row {row}: position {p:.2e}, velocity {v:.2e}");
        assert!(p <= POSITION && v <= VELOCITY, "row {row}: {p:e} {v:e}");
    }
    // The motor reaches its target, the steering input times the maximum angle of 30 degrees, within one step.
    let target = STEERING * 30f64.to_radians();
    assert!((exact[0] - target).abs() < 2e-8 && (exact[1] - target / DT).abs() < 2e-6);
    // The PSOR sweeps stop 15 % short of it, in Chrono as here.
    assert!((rows[4][2] - target / DT).abs() > 0.07);
}

#[test]
fn chrono_apgd_stalls_on_the_pitman_rows() {
    // ChSolverAPGD keeps its first iterate (best projected gradient 0.05745 from the first iteration on): 50 and 1000
    // iterations give the same step, 9.2 % above the target rate. Rust's APGD runs on rows of another scale and sign and
    // is not compared here (PARITY.md).
    let rows = reference();
    assert_eq!(rows[2][1..], rows[3][1..]);
    assert!((rows[2][2] / (STEERING * 30f64.to_radians() / DT) - 1.).abs() > 0.09);
}
