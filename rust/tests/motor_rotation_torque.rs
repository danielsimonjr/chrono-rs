//! Replay GetMotorTorque and GetReaction2 of ChLinkMotorRotationSpeed from `motor-rotation-torque.csv`
//! (src/tests/rust/motor-rotation-torque.sh) in the two scenes of motor-rotation-speed.csv: the offset start at the
//! recovery clamp, the speed steps 2, 0 and -1.5 rad/s, a fixed and a free stator.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("motor-rotation-torque.csv");
/// The states of motor_rotation_speed.rs agree to 1e-11 relative; a multiplier is an impulse divided by the step of
/// 5e-3 s, so a reaction carries 1e-11 / 5e-3 = 2e-9 relative to the larger of one and the expected value.
const TOLERANCE: f64 = 2e-9;

fn frame() -> Frame {
    Frame::new(Vec3::new(0.5, 0., 0.), Quat::from_axis_angle(Vec3::X, 0.7))
}

/// Stator 0, rotor 1, motor 0.
fn world(free: bool, offset: f64) -> System {
    let mut w = System::new(Vec3::new(0., 0., -9.81));
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    w.joint_solver = Solver::ChronoPsor;
    let mut stator = Body::new(3., Vec3::ZERO).unwrap();
    stator.inertia = Vec3::new(0.6, 0.5, 0.4);
    stator.fixed = !free;
    let mut rotor = Body::new(2., Vec3::new(0.5, 0., 0.)).unwrap();
    rotor.inertia = Vec3::new(0.3, 0.4, 0.5);
    if free {
        stator.angular_velocity = Vec3::new(0.2, -0.1, 0.3);
        rotor.angular_velocity = Vec3::new(0.2, -0.1, 0.3);
    }
    w.add_body(stator);
    w.add_body(rotor);
    let motor = Joint::rotation_speed(1, 0, frame(), 2., offset, w.bodies()).unwrap();
    w.joints.push(motor);
    w
}

fn speed(step: usize) -> f64 {
    match step {
        ..=20 => 2.,
        21..=30 => 0.,
        _ => -1.5,
    }
}

#[test]
fn replays_the_cpp_motor_torque() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 120);
    let mut worst = 0f64;
    for (scene, (free, offset)) in [(false, 0.3), (true, -0.2)].into_iter().enumerate() {
        let mut w = world(free, offset);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            let step = v[1] as usize;
            assert!(w.joints[0].set_rotation_speed(speed(step)));
            w.step(5e-3).unwrap();
            let reaction = w.link_reaction(0).unwrap();
            let torque = w.joints[0]
                .rotation_speed_torque(reaction, w.bodies())
                .unwrap();
            let (force, moment) = w.joints[0]
                .rotation_speed_reaction(reaction, w.bodies())
                .unwrap();
            let actual = [
                torque, force.x, force.y, force.z, moment.x, moment.y, moment.z,
            ];
            for (i, (a, e)) in actual.iter().zip(&v[2..]).enumerate() {
                worst = worst.max((a - e).abs() / e.abs().max(1.));
                assert!(
                    (a - e).abs() < TOLERANCE * e.abs().max(1.),
                    "scene {scene} step {step} field {i}: {a} vs {e}"
                );
            }
        }
    }
    println!(
        "motor-rotation-torque: {} samples, largest error {worst:e}",
        rows.len()
    );
}

#[test]
fn other_joints_and_reactions_are_rejected() {
    let mut w = world(false, 0.);
    w.step(5e-3).unwrap();
    let reaction = w.link_reaction(0).unwrap().clone();
    let bodies = w.bodies();
    let weld = Joint::weld_at(1, 0, Vec3::new(0.5, 0., 0.), bodies).unwrap();
    assert_eq!(weld.rotation_speed_torque(&reaction, bodies), None);
    let mut short = reaction.clone();
    short.multipliers.pop();
    assert_eq!(w.joints[0].rotation_speed_torque(&short, bodies), None);
    let mut bad = reaction;
    bad.multipliers[5] = f64::NAN;
    assert_eq!(w.joints[0].rotation_speed_torque(&bad, bodies), None);
}
