//! ChLinkMotorLinearForce and ChLinkMotorLinearPosition on a ChLinkLockPrismatic guide.
//! Positions, velocities and travel match C++ within 1e-13, reactions and motor
//! forces within 1e-10 (the PSOR settings of the prismatic limit fixture).
use chrono_rs::{
    drive::Drive,
    joints::{Joint, Solver},
    loads::Modulation,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::MotorFunction,
    solver::ChronoPsor,
};
const DT: f64 = 1. / 128.;

fn law(scene: usize) -> (Modulation, MotorFunction) {
    match scene {
        0 => (
            Modulation::Sine {
                amplitude: 8.,
                frequency_hz: 2.,
                phase: 0.3,
                shift: 1.,
            },
            MotorFunction::Constant(0.),
        ),
        1 => (
            Modulation::Ramp {
                intercept: 2.,
                slope: -0.5,
            },
            MotorFunction::Constant(0.),
        ),
        2 => (
            Modulation::Constant(0.),
            MotorFunction::Sine {
                amplitude: 0.05,
                frequency_hz: 1.5,
                phase: 0.,
                shift: 0.,
            },
        ),
        _ => (
            Modulation::Constant(0.),
            MotorFunction::Ramp {
                intercept: 0.,
                slope: 0.4,
            },
        ),
    }
}

fn setup(scene: usize) -> (System, Vec3, Vec3) {
    let position = scene >= 2;
    let moving = scene == 1 || scene == 3;
    let mut w = System::new(-10. * Vec3::Y);
    assert!(w.set_nsc(Some(Nsc::default())));
    w.joint_solver = Solver::ChronoPsor;
    assert!(w.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 100,
        ..Default::default()
    }));
    assert!(w.set_max_penetration_recovery_speed(Some(0.5)));
    let (q, anchor) = if moving {
        (Quat::new(0.5, 0.5, 0.5, 0.5), 0.125 * Vec3::Y)
    } else {
        (Quat::IDENTITY, Vec3::ZERO)
    };
    let axis = q.rotate(Vec3::Z);
    let mut guide = Body::new(6., Vec3::ZERO).unwrap();
    guide.inertia = Vec3::new(2., 3., 4.);
    guide.fixed = !moving;
    guide.orientation = q;
    let mut slider = Body::new(2., Vec3::ZERO).unwrap();
    slider.velocity = axis * if position { 0. } else { 0.75 };
    slider.orientation = q;
    slider.inertia = Vec3::new(0.25, 0.5, 1.);
    w.add_body(guide);
    w.add_body(slider);
    w.joints
        .push(Joint::prismatic(0, 1, anchor, axis, w.bodies()).unwrap());
    let (force, motion) = law(scene);
    if position {
        let drive = Drive::linear_position(0, 1, anchor, axis, motion, 0.6, w.bodies()).unwrap();
        w.joints.push(Joint::Drive(drive));
    } else {
        assert_eq!(w.add_linear_motor_force(0, 1, anchor, axis, force), Some(0));
    }
    (w, axis, anchor)
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

// GetMotorPos and GetMotorPosDt: slider marker travel and rate in the guide marker frame.
fn motion(w: &System) -> (f64, f64) {
    let Joint::Prismatic {
        local_a,
        local_b,
        axis_a,
        ..
    } = w.joints[0]
    else {
        unreachable!()
    };
    let (guide, slider) = (w.body(0).unwrap(), w.body(1).unwrap());
    let (p2, p1) = (
        guide.point_to_world(local_a),
        slider.point_to_world(local_b),
    );
    let axis = guide.direction_to_world(axis_a);
    let speed = |b: &Body, p: Vec3| {
        if b.fixed {
            Vec3::ZERO
        } else {
            b.velocity + b.angular_velocity.cross(p - b.position)
        }
    };
    let spin = if guide.fixed {
        Vec3::ZERO
    } else {
        guide.angular_velocity
    };
    let rate = axis.dot(speed(slider, p1) - speed(guide, p2) - spin.cross(p1 - p2));
    (w.prismatic_travel(0).unwrap(), rate)
}

#[test]
fn force_and_position_motors_match_chrono() {
    let mut rows = include_str!("motor-linear.csv").lines();
    let mut worst = 0f64;
    for scene in 0..4 {
        let (mut w, _, _) = setup(scene);
        let (force, _) = law(scene);
        for step in 1..=24 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 31);
            assert_eq!(
                &row[..4],
                &[scene as f64, f64::from(step), f64::from(step) * DT, 0.]
            );
            if step == 3 || step == 11 {
                let saved = w.checkpoint().unwrap();
                w = System::from_checkpoint(&saved).unwrap();
            }
            w.step(DT).unwrap();
            let guide = w.prismatic_reaction(0).unwrap();
            let motor = if scene < 2 {
                // GetMotorForce samples the law at the end of the step.
                force.value(f64::from(step) * DT).unwrap()
            } else {
                w.drive_reaction(1).unwrap()
            };
            let (travel, rate) = motion(&w);
            let mut values = vec![motor];
            for body in w.bodies() {
                for v in [body.position, body.velocity, body.angular_velocity] {
                    values.extend(xyz(v));
                }
            }
            values.extend(xyz(guide.force));
            values.extend(xyz(guide.torque));
            values.push(travel);
            values.push(rate);
            assert_eq!(values.len(), row.len() - 4);
            for (i, value) in (4..).zip(values) {
                worst = worst.max((value - row[i]).abs());
                // Motor force and the two reactions use the looser tolerance.
                let tol = if i == 4 || (22..28).contains(&i) {
                    1e-10
                } else {
                    1e-13
                };
                assert!(
                    (value - row[i]).abs() <= tol,
                    "scene {scene}, step {step}, column {i}: {value} vs {}",
                    row[i]
                );
            }
        }
    }
    assert!(rows.next().is_none());
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("motor_linear native worst error {worst:e}");
    }
}

#[test]
fn constant_force_accelerates_both_bodies_oppositely() {
    let mut w = System::new(Vec3::ZERO);
    w.add_body(Body::new(4., Vec3::ZERO).unwrap());
    w.add_body(Body::new(2., Vec3::ZERO).unwrap());
    assert_eq!(
        w.add_linear_motor_force(0, 1, Vec3::ZERO, Vec3::Z, Modulation::Constant(6.)),
        Some(0)
    );
    w.step(DT).unwrap();
    assert!((w.body(1).unwrap().velocity.z - 3. * DT).abs() < 1e-14);
    assert!((w.body(0).unwrap().velocity.z + 1.5 * DT).abs() < 1e-14);
}

#[test]
fn invalid_position_motors_are_rejected() {
    let (w, axis, anchor) = setup(2);
    let flat = MotorFunction::Constant(0.);
    let nan = MotorFunction::Constant(f64::NAN);
    for bad in [
        Drive::linear_position(0, 0, anchor, axis, flat, 0.6, w.bodies()),
        Drive::linear_position(0, 1, anchor, Vec3::ZERO, flat, 0.6, w.bodies()),
        Drive::linear_position(0, 1, anchor, axis, flat, -1., w.bodies()),
        Drive::linear_position(0, 1, anchor, axis, nan, 0.6, w.bodies()),
        Drive::linear_position(0, 7, anchor, axis, flat, 0.6, w.bodies()),
    ] {
        assert!(bad.is_none());
    }
    let saved = w.checkpoint().unwrap();
    assert!(System::from_checkpoint(&saved).is_some());
}
