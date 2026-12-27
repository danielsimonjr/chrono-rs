//! One 10 ms step of the HMMWV Pitman arm (ChPitmanArm read with ReadSteeringJSON) on a fixed chassis, replayed against
//! the solvers of src/tests/rust/pitman-solvers.sh. Chrono's ChSolverSparseQR and ChSolverMINRES both solve the
//! bilateral system exactly (rows 0 and 1 agree to 3e-17); Rust solves it with the Barzilai-Borwein projection, which
//! `setJointSolver("minres")` selects, and with all three Krylov methods. ChSolverPSOR (row 4) is replayed with `Solver::ChronoPsor`.
use chrono_rs::{
    joints::{Joint, Mode, Solver},
    linear::IterativeLsMethod::{Bicgstab, Gmres, Minres},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    steering::{set_steering, steering_state, PitmanSpec},
};

// Tolerances, declared before the comparison. ChSolverSparseQR and ChSolverMINRES agree to 3e-17. The Barzilai-Borwein
// projection of `setJointSolver("minres")` stops 9.6e-13 m and 9.6e-11 m/s from that exact solve; ChronoPsor follows
// ChSolverPSOR to 1.2e-16 m and 5.6e-14 m/s. The mounting rotation is a unit quaternion: Chrono uses a rotation of norm
// 1 + 2.5e-9 as it is, Rust normalizes it, and the steps then differ by 5e-9 m and 2.6e-6 m/s whatever the solver.
const POSITION: f64 = 2e-12;
const VELOCITY: f64 = 2e-10;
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
        Quat::new(0.9869963675381692, 0., 0.16074255959906542, 0.),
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
        // All three solve the same bilateral equations. Row 1 is C++ MINRES.
        (Solver::Krylov(Gmres), 1),
        (Solver::Krylov(Bicgstab), 1),
        (Solver::Krylov(Minres), 1),
        (Solver::ChronoPsor, 4),
    ] {
        let got = if solver == Solver::BarzilaiBorwein {
            exact.clone()
        } else {
            step(solver).unwrap()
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
fn krylov_keeps_momentum_and_refuses_one_sided_rows() {
    for method in [Gmres, Bicgstab, Minres] {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = Solver::Krylov(method);
        for (x, mass, speed) in [(0., 2., 2.), (1., 3., -1.)] {
            let mut body = Body::new(mass, Vec3::X * x).unwrap();
            body.velocity = Vec3::X * speed;
            world.add_body(body);
        }
        let rod = |mode| Joint::Distance {
            a: 0,
            b: 1,
            length: 1.,
            mode,
        };
        world.joints.push(rod(Mode::Rod));
        world.step(DT).unwrap();
        for b in world.bodies() {
            assert!((b.velocity.x - 0.2).abs() < 1e-12);
        }
        world.joints[0] = rod(Mode::MaxDistance);
        let before = world.checkpoint().unwrap();
        assert!(world.step(DT).is_err());
        assert_eq!(
            world.step_failure(),
            Some(chrono_rs::physics::StepFailure::UnsupportedKrylov)
        );
        assert_eq!(before, world.checkpoint().unwrap());
    }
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
