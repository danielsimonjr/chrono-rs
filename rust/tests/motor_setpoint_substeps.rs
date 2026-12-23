//! Replay motors driven by a ChFunctionSetpoint that is commanded only every fourth step against compiled
//! ChLinkMotorRotationAngle (scene 0, `Drive::angular_steering` on a `Joint::lock_revolute`) and ChLinkMotorLinearPosition
//! with the FREE guide (scene 1, `Drive::linear_position` with a `MotorFunction::Setpoint`). SetSetpoint takes the rate
//! over the time since its previous call, the function holds value and rate through the steps without a call, and a
//! second call at the same time keeps the rate (step 21); no call from step 49 on. The residual is the one of the last
//! Update, as in motor_setpoint_residual.rs. Scene 2 is scene 0 with 6.5 times the schedule (travel 6 rad): the motor
//! turns beyond pi, which the residual of the quaternion holds. 60 steps of 1 ms. Each row also holds the value and rate of the function,
//! compared with `Drive::setpoint`. The tolerance, declared before the comparison, is 1e-11 relative to the larger of
//! one and the expected value.
use std::f64::consts::TAU;

use chrono_rs::{
    drive::Drive,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::{MotorFunction, SetpointState},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("motor-setpoint-substeps.csv");
const TOLERANCE: f64 = 1e-11;
const DT: f64 = 1e-3;
/// Steering travel of the angle drive in radians: the command is minus the setpoint over it, because
/// ChLinkMotorRotationAngle turns frame 1 by the function and the drive measures B relative to A.
fn travel(scene: usize) -> f64 {
    if scene == 2 {
        6.
    } else {
        1.
    }
}

/// The schedule of the generator is scaled per scene.
fn scale(scene: usize) -> f64 {
    [1., 0.5, 6.5][scene]
}

fn world(scene: usize) -> System {
    let mut w = System::new(Vec3::ZERO);
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    w.joint_solver = Solver::ChronoPsor;
    let mut body = Body::new(if scene == 1 { 3. } else { 2. }, Vec3::ZERO).unwrap();
    body.inertia = Vec3::new(0.1, 0.1, 0.2);
    w.add_body(body);
    let mut truss = Body::new(1., Vec3::ZERO).unwrap();
    truss.fixed = true;
    w.add_body(truss);
    if scene != 1 {
        let frame = Frame::new(Vec3::ZERO, Quat::IDENTITY);
        let hinge = Joint::lock_revolute(0, 1, frame, w.bodies()).unwrap();
        let motor = Drive::angular_steering(0, 1, Vec3::Z, travel(scene), w.bodies()).unwrap();
        w.joints.extend([hinge, Joint::Drive(motor)]);
    } else {
        let law = MotorFunction::Setpoint(SetpointState::default());
        let motor =
            Drive::linear_position(1, 0, Vec3::ZERO, Vec3::Z, law, 0.6, w.bodies()).unwrap();
        w.joints.push(Joint::Drive(motor));
    }
    w
}

fn motor(w: &mut System) -> &mut Drive {
    let Some(Joint::Drive(drive)) = w.joints.last_mut() else {
        panic!("the motor is the last joint")
    };
    drive
}

fn command(w: &mut System, scene: usize, setpoint: f64) {
    let drive = motor(w);
    if scene != 1 {
        assert!(drive.set_steering(-setpoint / travel(scene)));
    } else {
        assert!(drive.set_position_setpoint(setpoint));
    }
}

/// The value and rate of the function in the units of the C++ (radians or metres).
fn function(w: &mut System, scene: usize) -> [f64; 2] {
    let state = motor(w).setpoint().unwrap();
    let scale = if scene == 1 { 1. } else { -travel(scene) };
    [scale * state.value, scale * state.rate]
}

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// The steps before which the generator calls SetSetpoint.
fn called(step: usize) -> bool {
    (step - 1).is_multiple_of(4) && step < 49
}

#[test]
fn replays_the_cpp_setpoint_motors_between_commands() {
    let rows = rows();
    assert_eq!(rows.len(), 180);
    assert!(rows.iter().all(|v| v.len() == 19));
    let mut worst = 0f64;
    for scene in 0..3 {
        let mut w = world(scene);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let step = v[1] as usize;
            if called(step) {
                if step == 21 {
                    command(&mut w, scene, scale(scene) * 0.9);
                }
                command(&mut w, scene, v[3]);
            }
            w.step(DT).unwrap();
            let b = &w.bodies()[0];
            let q = b.orientation;
            let sign = if q.w * v[6] < 0. { -1. } else { 1. };
            let mut actual = vec![w.time()];
            actual.extend(function(&mut w, scene));
            let b = &w.bodies()[0];
            // The motor coordinate: the rotor angle about Z, or the slider travel along Z. GetMotorAngle counts the
            // turns, so the angle takes the turn of the expected value.
            actual.push(if scene == 1 {
                b.position.z
            } else {
                let angle = 2. * (q.z * sign).atan2(q.w * sign);
                angle + TAU * ((v[5] - angle) / TAU).round()
            });
            actual.extend([q.w, q.x, q.y, q.z].map(|x| sign * x));
            actual.extend([b.position.x, b.position.y, b.position.z]);
            actual.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
            let omega = b.angular_velocity;
            actual.extend([omega.x, omega.y, omega.z]);
            for (i, (a, e)) in actual.iter().zip(&v[2..]).enumerate() {
                let error = (a - e).abs() / e.abs().max(1.);
                worst = worst.max(error);
                assert!(
                    error < TOLERANCE,
                    "scene {scene} step {step} field {i}: {a} vs {e}"
                );
            }
        }
    }
    println!(
        "motor-setpoint-substeps: {} samples, largest error {worst:e}",
        rows.len()
    );
}

/// The closed form of ChFunctionSetpoint::SetSetpoint: a call after steps of 1 and 3 ms takes the rate over the 4 ms
/// since the previous call; a second call at the same time keeps that rate and becomes the base of the next one.
#[test]
fn a_command_takes_the_rate_over_the_time_since_the_last_one() {
    let mut state = SetpointState::default();
    assert!(state.command(0.2));
    assert_eq!(state.rate, 0.);
    for _ in 0..4 {
        state.advance(DT);
    }
    assert!(state.command(0.3));
    assert_eq!(state.rate, (0.3 - 0.2) / (4. * DT));
    assert!(state.command(0.1));
    assert_eq!((state.value, state.rate), (0.1, (0.3 - 0.2) / (4. * DT)));
    state.advance(DT);
    assert!(state.command(0.15));
    assert_eq!(state.rate, (0.15 - 0.1) / DT);
    let before = state;
    assert!(!state.command(f64::NAN));
    assert_eq!(state, before);
    // A rate that overflows is refused with the state unchanged.
    state.advance(1e-300);
    let before = state;
    assert!(!state.command(1e300));
    assert_eq!(state, before);
}

#[test]
fn a_rejected_command_leaves_the_drive_unchanged() {
    for scene in 0..3 {
        let mut w = world(scene);
        command(&mut w, scene, 0.1);
        w.step(DT).unwrap();
        let before = *motor(&mut w);
        let drive = motor(&mut w);
        assert!(!drive.set_position_setpoint(f64::NAN));
        assert!(!drive.set_steering(f64::NAN) && !drive.set_steering(1.5));
        assert_eq!(*drive, before);
    }
}
