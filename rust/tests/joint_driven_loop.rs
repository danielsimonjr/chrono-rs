//! Real ChSystemNSC closed loop. The reversed duplicate rod makes the
//! reaction split iteration- and order-dependent, even for consistent rows.
use chrono_rs::{
    drive::Drive,
    joints::{Joint, Mode, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 1024.;

fn assembly(tracked: bool) -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 12,
        tolerance: 0.,
        ..Default::default()
    }));
    let mount = Vec3::new(0., 0., 0.375);
    for (mass, p) in [
        (1., Vec3::ZERO),
        (2., mount),
        (1., Vec3::new(0.625, -0.125, 0.125)),
        (3., Vec3::new(1.25, 0.25, -0.375)),
    ] {
        let mut body = Body::new(mass, p).unwrap();
        body.fixed = p == Vec3::ZERO;
        body.inertia = Vec3::new(0.5, 0.5, 0.5);
        world.add_body(body);
    }
    world
        .joints
        .push(Joint::prismatic(0, 1, mount, Vec3::Z, world.bodies()).unwrap());
    let motor = if tracked {
        Drive::linear_tracked(0, 1, mount, Vec3::Z, 0., 0.6, world.bodies())
    } else {
        Drive::linear(0, 1, mount, Vec3::Z, 0., None, world.bodies())
    };
    world.joints.push(Joint::Drive(motor.unwrap()));
    let a = Vec3::new(0., 0.25, 0.125);
    let c = Vec3::new(1., 0.25, 0.5);
    let length = (c - a).norm();
    world
        .joints
        .push(Joint::distance_at(1, 3, a, c, length, Mode::Rod, world.bodies()).unwrap());
    for (i, x) in [(1, 0.25), (2, 1.)] {
        world.joints.push(
            Joint::universal(
                i,
                i + 1,
                Vec3::new(x, 0.125, 0.),
                Vec3::X,
                Vec3::Y,
                world.bodies(),
            )
            .unwrap(),
        );
    }
    world
        .joints
        .push(Joint::distance_at(3, 1, c, a, length, Mode::Rod, world.bodies()).unwrap());
    world
}

#[test]
fn compare_moving_support_and_redundant_reactions() {
    let mut original = include_str!("joint-driven-loop.csv").lines();
    compare(&mut original, None);
    assert!(original.next().is_none());
}

#[test]
fn low_recovery_limits_clip_the_redundant_loop_and_marker_rows() {
    let mut rows = include_str!("joint-limited-loop.csv").lines();
    for cap in [1. / 32., 1. / 512.] {
        compare(&mut rows, Some(cap));
    }
    assert!(rows.next().is_none());
}

fn compare(rows: &mut std::str::Lines<'_>, cap: Option<f64>) {
    for tracked in [false, true] {
        let mut world = assembly(tracked);
        assert!(world.set_max_penetration_recovery_speed(cap));
        let mut target = 0.;
        for step in 1..=128 {
            let speed = match step {
                1..=32 => 0.25,
                33..=64 => -0.375,
                65..=96 => 0.125,
                _ => 0.,
            };
            let Joint::Drive(motor) = &mut world.joints[1] else {
                unreachable!()
            };
            assert!(motor.set_speed(speed));
            world.step(DT).unwrap();
            target += speed * DT;
            let Joint::Drive(motor) = world.joints[1] else {
                unreachable!()
            };
            assert_eq!(motor.linear_target(), tracked.then_some(target));
            let pos = world.bodies()[1].position.z - 0.375;
            let mut actual = vec![
                f64::from(tracked),
                f64::from(step),
                speed,
                target,
                pos,
                world.drive_reaction(1).unwrap(),
                world.distance_reaction(2).unwrap(),
                world.distance_reaction(5).unwrap(),
            ];
            for b in &world.bodies()[1..] {
                let (p, v, q, w) = (b.position, b.velocity, b.orientation, b.angular_velocity);
                actual.extend([
                    p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z, w.x, w.y, w.z,
                ]);
            }
            if cap.is_some() {
                let r = world.prismatic_reactions(0).unwrap()[0];
                actual.extend([
                    r.force.x, r.force.y, r.force.z, r.torque.x, r.torque.y, r.torque.z,
                ]);
            }
            let reference: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            let reference = if let Some(limit) = cap {
                assert_eq!(reference[0], limit);
                &reference[1..]
            } else {
                &reference[..]
            };
            assert_eq!(reference.len(), actual.len());
            for (i, (x, y)) in actual.iter().zip(reference).enumerate() {
                let tol = match i {
                    0..=3 => 0.,
                    5..=7 | 47..=52 => 1e-8,
                    _ => 1e-10,
                };
                assert!(
                    (x - y).abs() <= tol,
                    "tracked {tracked} step {step} field {i}: {x} vs {y}"
                );
            }
            if step == 32 || step == 65 {
                let bytes = world.checkpoint().unwrap();
                world = System::from_checkpoint(&bytes).unwrap();
                assert_eq!(world.checkpoint().unwrap(), bytes);
                assert_eq!(world.max_penetration_recovery_speed(), cap);
            }
            if step == 128 {
                assert!(if tracked {
                    pos.abs() < 1e-9
                } else {
                    pos.abs() > 1e-7
                });
            }
        }
    }
}

#[test]
fn drift_uses_both_local_frames_clamps_only_the_correction_and_rolls_back() {
    let mut world = System::new(Vec3::ZERO);
    let mut ground = Body::new(1., Vec3::new(-1., 2., 0.)).unwrap();
    ground.fixed = true;
    ground.orientation = Quat::from_axis_angle(Vec3::Z, 0.73);
    world.add_body(ground);
    let p = Vec3::new(2., 2., 0.);
    world.add_body(Body::new(1., p).unwrap());
    let drive = |rate| Drive::linear_tracked(0, 1, p, Vec3::X, 2., rate, world.bodies());
    assert!(drive(-1.).is_none() && drive(f64::NAN).is_none());
    let motor = drive(0.125).unwrap();
    world.joints.push(Joint::Drive(motor));
    world.body_mut(1).unwrap().position += Vec3::X;
    let displaced = world.checkpoint().unwrap();
    for (cap, expected) in [(Some(0.), 2.), (Some(0.25), 1.75), (None, 1.875)] {
        world = System::from_checkpoint(&displaced).unwrap();
        assert!(world.set_max_penetration_recovery_speed(cap));
        world.step(0.25).unwrap();
        assert!((world.bodies()[1].velocity.x - expected).abs() < 1e-10);
    }
    let Joint::Drive(motor) = world.joints[0] else {
        unreachable!()
    };
    assert_eq!(motor.linear_target(), Some(0.5));
    let before = world.checkpoint().unwrap();
    assert!(world.step(f64::MAX).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
}

#[test]
fn distance_limits_preserve_slack_while_bilateral_bias_clips_both_ways() {
    for (mode, length, v, expected) in [
        (Mode::MaxDistance, 2., 1., 1.), // Moving outward but still slack.
        (Mode::MinDistance, 0.5, -1., -1.),
        (Mode::MaxDistance, 0.5, 0., -0.125),
        (Mode::MinDistance, 2., 0., 0.125),
        (Mode::Rod, 0.5, 0., -0.125),
        (Mode::Rod, 2., 0., 0.125),
    ] {
        let mut world = System::default();
        let mut ground = Body::new(1., Vec3::ZERO).unwrap();
        ground.fixed = true;
        world.add_body(ground);
        let mut tip = Body::new(1., Vec3::X).unwrap();
        tip.velocity = Vec3::X * v;
        world.add_body(tip);
        world.joints.push(Joint::Distance {
            a: 0,
            b: 1,
            length,
            mode,
        });
        assert!(world.set_max_penetration_recovery_speed(Some(0.125)));
        world.step(0.125).unwrap();
        assert!((world.bodies()[1].velocity.x - expected).abs() < 1e-10);
    }
}

#[test]
fn temporary_override_preserves_local_settings_and_bounce() {
    let mut world = System::default();
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    ground.radius = 0.5;
    world.add_body(ground);
    let mut tip = Body::new(1., Vec3::new(0.875, 0., 0.)).unwrap();
    tip.radius = 0.5;
    world.add_body(tip);
    world.joint_solver = Solver::ChronoPsor;
    let material = Nsc {
        friction: 0.,
        restitution: 0.5,
        max_recovery_speed: 0.5,
        recovery: 1.,
        ..Nsc::default()
    };
    assert!(world.set_nsc(Some(material)));
    let legacy = world.checkpoint().unwrap();
    assert_eq!(world.max_penetration_recovery_speed(), None);
    for (cap, incoming, expected) in [
        (Some(0.125), 0., 0.125),
        (Some(0.), 0., 0.),
        (Some(0.), -2., 1.),
        (None, 0., 0.5),
    ] {
        assert!(world.set_max_penetration_recovery_speed(cap));
        for bad in [-1., f64::NAN, f64::INFINITY] {
            assert!(!world.set_max_penetration_recovery_speed(Some(bad)));
            assert_eq!(world.max_penetration_recovery_speed(), cap);
        }
        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert_eq!(replay.nsc(), Some(material));
        assert_eq!(replay.max_penetration_recovery_speed(), cap);
        replay.body_mut(1).unwrap().velocity.x = incoming;
        replay.step(DT).unwrap();
        assert!((replay.bodies()[1].velocity.x - expected).abs() < 1e-10);
    }
    assert_eq!(world.checkpoint().unwrap(), legacy);
}
