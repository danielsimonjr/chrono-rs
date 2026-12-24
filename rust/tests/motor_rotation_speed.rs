//! Replay ChLinkMotorRotationSpeed: a rotor on a fixed stator with an angle offset that starts at the recovery clamp,
//! and a rotor on a free spinning stator, on a frame tilted about X; the speed steps from 2 rad/s to zero to -1.5 rad/s.
//! The tolerance, declared before the comparison, is 1e-11 relative to the larger of one and the expected value.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("motor-rotation-speed.csv");
const TOLERANCE: f64 = 1e-11;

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
fn replays_the_cpp_motor() {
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
            let mut actual = vec![
                w.time(),
                w.joints[0].rotation_speed_rate(w.bodies()).unwrap(),
            ];
            for (i, at) in [(1, 4), (0, 17)] {
                let b = &w.bodies()[i];
                let q = [
                    b.orientation.w,
                    b.orientation.x,
                    b.orientation.y,
                    b.orientation.z,
                ];
                let dot: f64 = q.iter().zip(&v[at + 3..at + 7]).map(|(a, e)| a * e).sum();
                actual.extend([b.position.x, b.position.y, b.position.z]);
                actual.extend(q.map(|c| if dot < 0. { -c } else { c }));
                let (u, s) = if b.fixed {
                    (Vec3::ZERO, Vec3::ZERO)
                } else {
                    (b.velocity, b.angular_velocity)
                };
                actual.extend([u.x, u.y, u.z, s.x, s.y, s.z]);
            }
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
        "motor-rotation-speed: {} samples, largest error {worst:e}",
        rows.len()
    );
}
