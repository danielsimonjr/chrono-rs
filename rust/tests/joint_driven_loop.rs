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
    let mut rows = include_str!("joint-driven-loop.csv").lines();
    for tracked in [false, true] {
        let mut world = assembly(tracked);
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
            let reference: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(reference.len(), actual.len());
            for (i, (x, y)) in actual.iter().zip(reference).enumerate() {
                let tol = match i {
                    0..=3 => 0.,
                    5..=7 => 1e-8,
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
    assert!(rows.next().is_none());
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
    world.step(0.25).unwrap();
    assert!((world.bodies()[1].velocity.x - 1.875).abs() < 1e-10);
    let Joint::Drive(motor) = world.joints[0] else {
        unreachable!()
    };
    assert_eq!(motor.linear_target(), Some(0.5));
    let before = world.checkpoint().unwrap();
    assert!(world.step(f64::MAX).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
}
