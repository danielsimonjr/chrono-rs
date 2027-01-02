//! Replay motors driven by a ChFunctionSetpoint that is commanded only every fourth step against compiled
//! ChLinkMotorRotationAngle (scene 0, `Drive::angular_steering` on a `Joint::lock_revolute`) and ChLinkMotorLinearPosition
//! with the FREE guide (scene 1, `Drive::linear_position` with a `MotorFunction::Setpoint`). SetSetpoint takes the rate
//! over the time since its previous call, the function holds value and rate through the steps without a call, and a
//! second call at the same time keeps the rate (step 21); no call from step 49 on. The residual is the one of the last
//! Update, as in motor_setpoint_residual.rs. Scene 2 is scene 0 with 6.5 times the schedule (travel 6 rad): the motor
//! turns beyond pi, which the residual of the quaternion holds. Scene 3 is scene 0 commanded before every step from
//! step 3 on (the first call at the summed time of two steps takes the rate y / x), with two calls before steps 30 and
//! 50 and none before steps 40 to 44. 60 steps of 1 ms. Each row also holds the value and rate of the function,
//! compared with `Drive::setpoint` bit for bit: the rate is the difference of the setpoints over the difference of the
//! summed system times (ChFunctionSetpoint.cpp:42-46), which differs from the difference over the time stepped since
//! the last call in the last bits. The other columns have a tolerance, declared before the comparison, of 1e-11
//! relative to the larger of one and the expected value.
use std::f64::consts::TAU;

use chrono_rs::{
    chrono_io::{
        output::{OutputFormat, OutputMode},
        output_database::OutputDatabase,
    },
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
    [1., 0.5, 6.5, 1.][scene]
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
        assert!(drive.set_angle_setpoint(-setpoint));
    } else {
        assert!(drive.set_position_setpoint(setpoint));
    }
}

/// The value and rate of the function in the units of the C++ (radians or metres).
fn function(w: &mut System, scene: usize) -> [f64; 2] {
    let state = motor(w).setpoint().unwrap();
    let sign = if scene == 1 { 1. } else { -1. };
    [sign * state.value, sign * state.rate]
}

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

/// The setpoints that the generator gives SetSetpoint before a step.
fn calls(scene: usize, step: usize, scheduled: f64) -> Vec<f64> {
    let (called, twice, first) = if scene == 3 {
        (
            step >= 3 && !(40..=44).contains(&step),
            step == 30 || step == 50,
            0.7,
        )
    } else {
        (
            (step - 1).is_multiple_of(4) && step < 49,
            step == 21,
            scale(scene) * 0.9,
        )
    };
    match (called, twice) {
        (false, _) => vec![],
        (true, false) => vec![scheduled],
        (true, true) => vec![first, scheduled],
    }
}

/// The setpoint of scene 3 before step `k`.
fn every_step(k: usize) -> f64 {
    let n = k as f64 - 3.;
    0.1 + 0.02 * n - 0.0003 * n * n
}

#[test]
fn replays_the_cpp_setpoint_motors_between_commands() {
    let rows = rows();
    assert_eq!(rows.len(), 240);
    assert!(rows.iter().all(|v| v.len() == 19));
    let mut worst = 0f64;
    for scene in 0..4 {
        let mut w = world(scene);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let step = v[1] as usize;
            let scheduled = if scene == 3 { every_step(step) } else { v[3] };
            for setpoint in calls(scene, step, scheduled) {
                command(&mut w, scene, setpoint);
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
            // The held value and rate of the function, exactly (the drive holds the negated angle, so zero may be -0).
            assert!(
                actual[1] == v[3] && actual[2] == v[4],
                "scene {scene} step {step}: function {:?} vs {:?}",
                &actual[1..3],
                &v[3..5]
            );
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

/// The C++ angle motor reports the moving frame relative to the truss.
/// The drive in these scenes uses the opposite convention. Unlike the
/// body pose check above, the number of turns must come from the system.
#[test]
fn setpoint_output_keeps_turns_and_projects_the_last_reaction() {
    let commands = rows();
    let mut trace = include_str!("system-output-setpoint.csv").lines();
    let mut worst = [0.0_f64; 3];
    for scene in 0..4 {
        let mut w = world(scene);
        for v in commands.iter().filter(|v| v[0] as usize == scene) {
            let step = v[1] as usize;
            let scheduled = if scene == 3 { every_step(step) } else { v[3] };
            for setpoint in calls(scene, step, scheduled) {
                command(&mut w, scene, setpoint);
            }
            w.step(DT).unwrap();
            let expected: Vec<f64> = trace
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(expected.len(), 5);
            assert_eq!(expected[..2], v[..2]);
            let reading = |system: &System| {
                let frame = system.output_components().unwrap();
                // The snapshot below is compared at full precision with C++.
                // Check that the public writer forwards it at this frame and system time.
                let mut actual =
                    OutputDatabase::new(OutputFormat::Ascii, OutputMode::Frames, false).unwrap();
                let mut expected = actual.clone();
                system.write_output(step as i32, &mut actual).unwrap();
                expected
                    .write(step as i32, system.time(), &[&frame], &[])
                    .unwrap();
                assert_eq!(actual.finish().unwrap(), expected.finish().unwrap());
                let (motors, sign) = if scene == 1 {
                    (frame.lin_motors, 1.)
                } else {
                    (frame.rot_motors, -1.)
                };
                assert_eq!(motors.len(), 1);
                let m = &motors[0];
                [m.pos, m.vel, m.load].map(|x| sign * x)
            };
            let actual = reading(&w);
            w = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
            assert_eq!(reading(&w), actual);
            for (i, (x, y)) in actual.iter().zip(&expected[2..]).enumerate() {
                let error = (x - y).abs();
                worst[i] = worst[i].max(error);
                assert!(
                    error < 1e-9 + TOLERANCE * y.abs(),
                    "{scene} step {step}, field {i}: {x} vs {y}"
                );
            }
        }
    }
    assert_eq!(trace.next(), None);
    println!("setpoint output: 240 frames, maximum absolute errors {worst:?}");
}

/// The closed form of ChFunctionSetpoint::SetSetpoint at the summed system time x: a call at x = 0 keeps the rate
/// (last_x starts at 0); a call after four steps takes the rate over x - last_x, the difference of the sums; a second
/// call at the same time keeps that rate and becomes the base of the next one. A step too short to move the summed time
/// leaves x where it was, so the next call keeps the rate, as the C++ comparison x > last_x does.
#[test]
fn a_command_takes_the_rate_over_the_time_since_the_last_one() {
    let mut state = SetpointState::default();
    assert!(state.command(0.2));
    assert_eq!(state.rate, 0.);
    let mut time = 0f64;
    for _ in 0..4 {
        state.advance(DT);
        time += DT;
    }
    assert_eq!(state.clock, time);
    assert!(state.command(0.3));
    assert_eq!(state.rate, (0.3 - 0.2) / time);
    assert!(state.command(0.1));
    assert_eq!((state.value, state.rate), (0.1, (0.3 - 0.2) / time));
    state.advance(DT);
    let last = time;
    time += DT;
    assert!(state.command(0.15));
    assert_eq!(state.rate, (0.15 - 0.1) / (time - last));
    // Over many steps the difference of the sums leaves 1 ms in the last bit, and the rate follows it.
    let mut found = false;
    for _ in 0..10_000 {
        let (last, old) = (state.clock, state.value);
        state.advance(DT);
        let next = old + 1e-4;
        assert!(state.command(next));
        assert_eq!(state.rate, (next - old) / (state.clock - last));
        found |= state.clock - last != DT;
    }
    assert!(found);
    let before = state;
    assert!(!state.command(f64::NAN));
    assert_eq!(state, before);
    // A step below the last bit of the time leaves x unchanged: the call keeps the rate.
    state.advance(1e-300);
    let rate = state.rate;
    assert!(state.command(1e300) && state.rate == rate);
    // A rate that overflows is refused with the state unchanged.
    let mut fresh = SetpointState::default();
    fresh.advance(1e-300);
    let before = fresh;
    assert!(!fresh.command(1e300));
    assert_eq!(fresh, before);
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
