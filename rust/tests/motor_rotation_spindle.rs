//! Replay ChLinkMotorRotationSpeed with each spindle constraint (`Joint::rotation_speed_spindle`): REVOLUTE, FREE,
//! CYLINDRICAL and OLDHAM against the compiled motor of src/tests/rust/motor-rotation-spindle.sh, a rotor under gravity
//! on a fixed stator with a tilted motor frame and an initial motion in every freedom. 120 steps of 1 ms with the
//! linearized implicit Euler and a PSOR solver of 2000 sweeps with tolerance zero. The tolerance, declared before the
//! comparison, is 1e-11 relative to the larger of one and the expected value; the motor torque (an impulse divided by
//! the step) has 1e-10.
use chrono_rs::{
    coupled::Spindle,
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const CSV: &str = include_str!("motor-rotation-spindle.csv");
const TOLERANCE: f64 = 1e-11;
const TORQUE_TOLERANCE: f64 = 1e-10;
const SPINDLES: [Spindle; 4] = [
    Spindle::Revolute,
    Spindle::Free,
    Spindle::Cylindrical,
    Spindle::Oldham,
];

fn frame() -> Frame {
    let axis = Vec3::new(1., 1., 0.).normalized();
    Frame::new(Vec3::new(0.2, 0., 0.), Quat::from_axis_angle(axis, 0.4))
}

fn world(spindle: Spindle) -> System {
    let mut w = System::new(Vec3::new(0., -9.81, -3.));
    let settings = ChronoPsor {
        max_iterations: 2000,
        tolerance: 0.,
        ..Default::default()
    };
    assert!(w.set_nsc(Some(Nsc::default())) && w.set_chrono_psor_settings(settings));
    w.joint_solver = Solver::ChronoPsor;
    let mut rotor = Body::new(2., Vec3::new(0.3, 0.1, -0.2)).unwrap();
    rotor.inertia = Vec3::new(0.1, 0.2, 0.3);
    w.add_body(rotor);
    let mut stator = Body::new(1., Vec3::ZERO).unwrap();
    stator.fixed = true;
    w.add_body(stator);
    let motor = Joint::rotation_speed_spindle(0, 1, frame(), 2., 0., spindle, w.bodies());
    w.joints.push(motor.unwrap());
    let rotor = w.body_mut(0).unwrap();
    rotor.angular_velocity = Vec3::new(0.5, -1., 0.3);
    rotor.velocity = Vec3::new(0.2, 0., 0.1);
    w
}

#[test]
fn replays_the_cpp_spindles() {
    let rows: Vec<Vec<f64>> = CSV
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 480);
    let mut worst = [0f64; 2];
    for (scene, &spindle) in SPINDLES.iter().enumerate() {
        let mut w = world(spindle);
        for v in rows.iter().filter(|v| v[0] as usize == scene) {
            w.step(1e-3).unwrap();
            let b = &w.bodies()[0];
            let q = b.orientation;
            let s = if q.w * v[6] < 0. { -1. } else { 1. };
            let motor = &w.joints[0];
            let mut actual = vec![w.time(), b.position.x, b.position.y, b.position.z];
            actual.extend([q.w, q.x, q.y, q.z].map(|x| s * x));
            actual.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
            let omega = b.angular_velocity;
            actual.extend([omega.x, omega.y, omega.z]);
            actual.push(motor.rotation_speed_rate(w.bodies()).unwrap());
            let reaction = w.link_reaction(0).unwrap();
            actual.push(motor.rotation_speed_torque(&reaction, w.bodies()).unwrap());
            for (i, (a, e)) in actual.iter().zip(&v[2..]).enumerate() {
                let kind = usize::from(i + 1 == actual.len());
                let tolerance = [TOLERANCE, TORQUE_TOLERANCE][kind];
                let error = (a - e).abs() / e.abs().max(1.);
                worst[kind] = worst[kind].max(error);
                assert!(
                    error < tolerance,
                    "scene {scene} step {} field {i}: {a} vs {e}",
                    v[1]
                );
            }
        }
    }
    println!(
        "motor-rotation-spindle: {} samples, largest error {:e} (torque {:e})",
        rows.len(),
        worst[0],
        worst[1]
    );
}

/// SetSpindleConstraint between steps, at the tolerances of the fixed spindles: each change also crosses a checkpoint.
#[test]
fn replays_a_spindle_that_changes_between_steps() {
    let mut w = world(Spindle::Revolute);
    let codes = [
        Spindle::Free,
        Spindle::Revolute,
        Spindle::Cylindrical,
        Spindle::Oldham,
    ];
    let mut current = 1;
    let mut worst = [0f64; 2];
    let rows = include_str!("motor-rotation-spindle-switch.csv").lines();
    for (i, line) in rows.enumerate() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!((v.len(), v[1] as usize), (18, i + 1));
        if v[0] as usize != current {
            current = v[0] as usize;
            assert!(w.joints[0].set_rotation_spindle(codes[current]));
            assert!(w.joints[0]
                .rotation_speed_torque(&w.link_reaction(0).unwrap(), w.bodies())
                .is_none());
            w = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
        }
        w.step(1e-3).unwrap();
        let (b, motor) = (&w.bodies()[0], &w.joints[0]);
        let (p, q, u, o) = (b.position, b.orientation, b.velocity, b.angular_velocity);
        let rate = motor.rotation_speed_rate(w.bodies()).unwrap();
        let reaction = w.link_reaction(0).unwrap();
        let torque = motor.rotation_speed_torque(&reaction, w.bodies()).unwrap();
        let actual = [
            w.time(),
            p.x,
            p.y,
            p.z,
            q.w,
            q.x,
            q.y,
            q.z,
            u.x,
            u.y,
            u.z,
            o.x,
            o.y,
            o.z,
            rate,
            torque,
        ];
        for (field, (a, e)) in actual.iter().zip(&v[2..]).enumerate() {
            let kind = usize::from(field == 15);
            let error = (a - e).abs() / e.abs().max(1.);
            worst[kind] = worst[kind].max(error);
            let tolerance = [TOLERANCE, TORQUE_TOLERANCE][kind];
            assert!(
                error < tolerance,
                "step {} field {field}: {a} vs {e}",
                i + 1
            );
        }
    }
    assert_eq!(
        include_str!("motor-rotation-spindle-switch.csv")
            .lines()
            .count(),
        150
    );
    println!(
        "motor-rotation-spindle-switch: largest error {:e} (torque {:e})",
        worst[0], worst[1]
    );
    let mut ball = Joint::spherical(0, 1, Vec3::ZERO, w.bodies()).unwrap();
    assert!(!ball.set_rotation_spindle(Spindle::Free));
}

/// Each spindle keeps its rows through a checkpoint, and a bad spindle code is refused.
#[test]
fn checkpoints_keep_the_spindle() {
    for spindle in SPINDLES {
        let mut w = world(spindle);
        w.step(1e-3).unwrap();
        let restored = System::from_checkpoint(&w.checkpoint().unwrap()).unwrap();
        assert_eq!(restored.joints, w.joints);
        let mut next = restored;
        w.step(1e-3).unwrap();
        next.step(1e-3).unwrap();
        assert_eq!(w.bodies()[0].position, next.bodies()[0].position);
        assert_eq!(
            w.bodies()[0].angular_velocity,
            next.bodies()[0].angular_velocity
        );
    }
}

#[test]
fn rejects_bad_motors() {
    let w = world(Spindle::Free);
    for spindle in SPINDLES {
        assert!(
            Joint::rotation_speed_spindle(0, 0, frame(), 1., 0., spindle, w.bodies()).is_none()
        );
        assert!(
            Joint::rotation_speed_spindle(0, 7, frame(), 1., 0., spindle, w.bodies()).is_none()
        );
        let speed = Joint::rotation_speed_spindle(0, 1, frame(), f64::NAN, 0., spindle, w.bodies());
        assert!(speed.is_none());
    }
}
