//! Replay motors driven by a ChFunctionSetpoint that changes between steps against compiled ChLinkMotorRotationAngle
//! (scene 0, `Drive::angular_steering` on a `Joint::lock_revolute`) and ChLinkMotorLinearPosition with the FREE guide
//! (scene 1, `Drive::linear_position` with a `MotorFunction::Setpoint`). Without contacts Chrono loads the residual of
//! the last Update, so each step corrects toward the previous setpoint and follows the rate of the new one; the first
//! step is preceded by a fresh Update and its correction is clamped at 0.6. 90 steps of 1 ms each; the schedule holds,
//! ramps up, reverses through zero and holds again. The tolerance, declared before the comparison, is 1e-11 relative to
//! the larger of one and the expected value.
use chrono_rs::{
    drive::Drive,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::{MotorFunction, SetpointState},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("motor-setpoint-residual.csv");
const TOLERANCE: f64 = 1e-11;
/// Steering travel of the angle drive in radians: the command is minus the setpoint over it, because
/// ChLinkMotorRotationAngle turns frame 1 by the function and the drive measures B relative to A.
const TRAVEL: f64 = 1.;

fn world(scene: usize) -> System {
    let mut w = System::new(Vec3::ZERO);
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    w.joint_solver = Solver::ChronoPsor;
    let mut body = Body::new(if scene == 0 { 2. } else { 3. }, Vec3::ZERO).unwrap();
    body.inertia = Vec3::new(0.1, 0.1, 0.2);
    w.add_body(body);
    let mut truss = Body::new(1., Vec3::ZERO).unwrap();
    truss.fixed = true;
    w.add_body(truss);
    if scene == 0 {
        let frame = Frame::new(Vec3::ZERO, Quat::IDENTITY);
        let hinge = Joint::lock_revolute(0, 1, frame, w.bodies()).unwrap();
        // The residual of the last Update is the default, as compiled.
        let motor = Drive::angular_steering(0, 1, Vec3::Z, TRAVEL, w.bodies()).unwrap();
        assert!(motor.stale_residual());
        w.joints.extend([hinge, Joint::Drive(motor)]);
    } else {
        let law = MotorFunction::Setpoint(SetpointState::default());
        let motor =
            Drive::linear_position(1, 0, Vec3::ZERO, Vec3::Z, law, 0.6, w.bodies()).unwrap();
        assert!(motor.stale_residual());
        w.joints.push(Joint::Drive(motor));
    }
    w
}

fn command(w: &mut System, scene: usize, setpoint: f64) {
    let Some(Joint::Drive(drive)) = w.joints.last_mut() else {
        panic!("the motor is the last joint")
    };
    if scene == 0 {
        assert!(drive.set_steering(-setpoint / TRAVEL));
    } else {
        assert!(drive.set_position_setpoint(setpoint));
    }
}

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

#[test]
fn replays_the_cpp_setpoint_motors() {
    let rows = rows();
    assert_eq!(rows.len(), 180);
    let mut worst = 0f64;
    for scene in 0..2 {
        let mut w = world(scene);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let step = v[1] as usize;
            command(&mut w, scene, v[3]);
            w.step(1e-3).unwrap();
            let b = &w.bodies()[0];
            let q = b.orientation;
            let sign = if q.w * v[5] < 0. { -1. } else { 1. };
            let mut actual = vec![w.time()];
            actual.extend([q.w, q.x, q.y, q.z].map(|x| sign * x));
            actual.extend([b.position.x, b.position.y, b.position.z]);
            actual.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
            let omega = b.angular_velocity;
            actual.extend([omega.x, omega.y, omega.z]);
            let mut expected = vec![v[2]];
            expected.extend(&v[5..18]);
            // The motor coordinate: the rotor angle about Z, or the slider travel along Z.
            actual.push(if scene == 0 {
                2. * (q.z * sign).atan2(q.w * sign)
            } else {
                b.position.z
            });
            expected.push(v[4]);
            for (i, (a, e)) in actual.iter().zip(&expected).enumerate() {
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
        "motor-setpoint-residual: {} samples, largest error {worst:e}",
        rows.len()
    );
}

/// After a hold the motor sits on its setpoint; a new setpoint then moves it by
/// exactly the rate times the step and leaves the old residual of zero, so the
/// motor reaches the new value only one step later. With the residual of the new
/// setpoint it would also correct the whole jump in the same step.
#[test]
fn a_new_setpoint_is_reached_one_step_later() {
    let mut w = world(1);
    for _ in 0..40 {
        command(&mut w, 1, 0.01);
        w.step(1e-3).unwrap();
    }
    let z0 = w.bodies()[0].position.z;
    assert!((z0 - 0.01).abs() < 1e-12, "{z0}");
    command(&mut w, 1, 0.0105);
    w.step(1e-3).unwrap();
    let speed = w.bodies()[0].velocity.z;
    assert!((speed - 0.5).abs() < 1e-9, "{speed}");
    command(&mut w, 1, 0.0105);
    w.step(1e-3).unwrap();
    assert!((w.bodies()[0].position.z - 0.0105).abs() < 1e-12);
    assert!(w.bodies()[0].velocity.z.abs() < 1e-9);
}

/// With the switch off, the step corrects toward the new setpoint, the order of a
/// caller that runs ChSystem::Update after the command: the jump of 0.5 mm is then
/// removed in the same step (0.5 m/s, under the recovery clamp of 0.6 m/s).
#[test]
fn without_the_stale_residual_the_new_setpoint_is_corrected_at_once() {
    let mut w = world(1);
    for _ in 0..40 {
        command(&mut w, 1, 0.01);
        w.step(1e-3).unwrap();
    }
    let Some(Joint::Drive(drive)) = w.joints.last_mut() else {
        panic!()
    };
    assert!(drive.set_stale_residual(false) && !drive.stale_residual());
    command(&mut w, 1, 0.0105);
    w.step(1e-3).unwrap();
    // The rate of the setpoint (0.5 m/s) plus the correction of the jump (0.5 m/s).
    let speed = w.bodies()[0].velocity.z;
    assert!((speed - 1.0).abs() < 1e-9, "{speed}");
}

#[test]
fn rejects_bad_setpoints_and_other_drives() {
    let mut w = world(1);
    let Some(Joint::Drive(drive)) = w.joints.last_mut() else {
        panic!()
    };
    let before = *drive;
    assert!(!drive.set_position_setpoint(f64::NAN));
    assert!(!drive.set_position_setpoint(f64::INFINITY));
    assert_eq!(*drive, before);
    let mut angle = world(0);
    let Some(Joint::Drive(steering)) = angle.joints.last_mut() else {
        panic!()
    };
    let before = *steering;
    assert!(!steering.set_position_setpoint(0.1));
    assert_eq!(*steering, before);
}

/// The switch is refused, with the drive unchanged, for drives without a commanded angle or setpoint,
/// and it survives a checkpoint: the restored world takes the same next step.
#[test]
fn the_stale_residual_is_kept_by_checkpoints_and_refused_elsewhere() {
    let w = world(0);
    let mut speed = Drive::rotation(0, 1, Vec3::Z, 1., None, w.bodies()).unwrap();
    let before = speed;
    assert!(!speed.set_stale_residual(true));
    assert_eq!(speed, before);
    let mut constant = Drive::angular_constant(0, 1, Vec3::Z, 1., w.bodies()).unwrap();
    // ChLinkMotorRotationAngle reads a ChFunctionConst in Update only, as it does a ChFunctionSetpoint.
    assert!(!constant.stale_residual());
    assert!(constant.set_stale_residual(true) && constant.stale_residual());
    let law = MotorFunction::Constant(0.1);
    let mut ramp = Drive::linear_position(1, 0, Vec3::ZERO, Vec3::Z, law, 0.6, w.bodies()).unwrap();
    assert!(!ramp.set_stale_residual(true) && !ramp.stale_residual());
    for scene in 0..2 {
        let mut w = world(scene);
        // Before the first step (no history yet) and after two steps.
        for steps in [0, 2] {
            for k in 0..steps {
                command(&mut w, scene, 0.1 * (k + 1) as f64);
                w.step(1e-3).unwrap();
            }
            let bytes = w.checkpoint().unwrap();
            // Drive tags 16 and 14: every cut file is refused.
            for n in 0..bytes.len() {
                assert!(System::from_checkpoint(&bytes[..n]).is_none());
            }
            let mut restored = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(restored.joints, w.joints);
            let mut next = w.clone();
            command(&mut next, scene, 0.35);
            command(&mut restored, scene, 0.35);
            next.step(1e-3).unwrap();
            restored.step(1e-3).unwrap();
            let (a, b) = (&next.bodies()[0], &restored.bodies()[0]);
            assert_eq!((a.position, a.velocity), (b.position, b.velocity));
            assert_eq!(a.angular_velocity, b.angular_velocity);
        }
    }
}
