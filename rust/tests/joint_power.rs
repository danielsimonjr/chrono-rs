//! Signed work and complete marker wrench powers against ChSystemNSC.
use chrono_rs::{
    drive::{Drive, MotorWork},
    joints::{Joint, Mode, Solver},
    math::Vec3,
    physics::{Body, Error, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 1. / 1024.;

fn system() -> System {
    let mut world = System::new(Vec3::ZERO);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 12,
        ..Default::default()
    }));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    world
}

fn assembly(tracked: bool) -> System {
    let mut w = system();
    for (mass, pos) in [
        (1.5, Vec3::new(0., 0., 0.125)),
        (2., Vec3::new(0., 0., 0.375)),
        (1., Vec3::new(0.625, -0.125, 0.125)),
        (3., Vec3::new(1.25, 0.25, -0.375)),
        (1., Vec3::X * 2.),
        (1., Vec3::X * 2.),
    ] {
        let mut body = Body::new(mass, pos).unwrap();
        body.inertia = Vec3::new(0.5, 0.5, 0.5);
        if pos.x == 2. {
            body.angular_velocity = Vec3::Z * 0.25;
        }
        w.add_body(body);
    }
    for (a, b) in [(0, 1), (1, 2)] {
        let point = w.bodies()[b].position;
        w.joints
            .push(Joint::prismatic(a, b, point, Vec3::Z, w.bodies()).unwrap());
        let motor = if tracked {
            Drive::linear_tracked(a, b, point, Vec3::Z, 0., 0.6, w.bodies())
        } else {
            Drive::linear(a, b, point, Vec3::Z, 0., None, w.bodies())
        };
        w.joints.push(Joint::Drive(motor.unwrap()));
    }
    let a = Vec3::new(0., 0.25, 0.125);
    let c = Vec3::new(1., 0.25, 0.5);
    let length = (c - a).norm();
    w.joints
        .push(Joint::distance_at(2, 4, a, c, length, Mode::Rod, w.bodies()).unwrap());
    for (i, x) in [(2, 0.25), (3, 1.)] {
        w.joints.push(
            Joint::universal(
                i,
                i + 1,
                Vec3::new(x, 0.125, 0.),
                Vec3::X,
                Vec3::Y,
                w.bodies(),
            )
            .unwrap(),
        );
    }
    w.joints
        .push(Joint::distance_at(4, 2, c, a, length, Mode::Rod, w.bodies()).unwrap());
    w.joints.push(Joint::Drive(
        Drive::rotation(5, 6, Vec3::Z, 0., None, w.bodies()).unwrap(),
    ));
    w
}

#[test]
fn nested_motors_and_free_spindle_exchange_power() {
    let mut lines = include_str!("joint-power.csv").lines();
    for tracked in [false, true] {
        let mut world = assembly(tracked);
        for id in [1, 3, 8] {
            assert!(world.set_motor_work_enabled(id, true));
            assert_eq!(world.motor_work(id), Some(MotorWork::default()));
        }
        for n in 1..=128 {
            let u = match n {
                1..=16 => 0.125,
                17..=48 => -0.25,
                49..=80 => 0.,
                _ => 0.125,
            };
            let v = match n {
                1..=32 => 0.25,
                33..=64 => -0.375,
                65..=96 => 0.125,
                _ => 0.,
            };
            for (id, speed) in [(1, u), (3, v), (8, 4. * v)] {
                let Joint::Drive(motor) = &mut world.joints[id] else {
                    unreachable!()
                };
                assert!(motor.set_speed(speed));
            }
            world.step(DT).unwrap();
            let b = world.bodies();
            let mut actual = vec![
                f64::from(tracked),
                f64::from(n),
                u,
                v,
                b[1].position.z,
                b[2].position.z,
                b[1].velocity.z,
                b[2].velocity.z,
                b[5].angular_velocity.z,
                b[6].angular_velocity.z,
                world.distance_reaction(4).unwrap(),
                world.distance_reaction(7).unwrap(),
            ];
            for id in [1, 3, 8] {
                let m = world.motor_work(id).unwrap();
                assert_eq!(world.drive_reaction(id), Some(m.effort));
                assert_eq!(m.power, m.effort * m.speed);
                assert!((m.power_a + m.power_b - m.power).abs() < 1e-10);
                assert!((m.work_a + m.work_b - m.work).abs() < 1e-12);
                actual.extend([
                    m.effort, m.speed, m.power, m.work, m.power_a, m.power_b, m.work_a, m.work_b,
                ]);
            }
            let row: Vec<f64> = lines
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), actual.len());
            for (i, (x, y)) in actual.iter().zip(row).enumerate() {
                let tol = match i {
                    0..=3 => 0.,
                    4..=9 => 1e-10,
                    10..=11 => 1e-8,
                    _ if matches!((i - 12) % 8, 1 | 3 | 6 | 7) => 1e-10,
                    _ => 1e-8,
                };
                assert!(
                    (x - y).abs() <= tol,
                    "tracked {tracked} step {n} field {i}: {x} vs {y}"
                );
            }
            if n == 32 || n == 97 {
                let prior = world.motor_work(3);
                assert!(world.set_motor_work_enabled(3, true));
                let bytes = world.checkpoint().unwrap();
                world = System::from_checkpoint(&bytes).unwrap();
                assert_eq!(world.motor_work(3), prior);
                assert_eq!(world.checkpoint().unwrap(), bytes);
            }
        }
    }
    assert!(lines.next().is_none());
}

#[test]
fn opt_in_rejects_non_motors_and_retains_legacy_checkpoint_layout() {
    let mut world = assembly(false);
    world.joints.push(Joint::Drive(
        Drive::gear(5, 6, Vec3::Z, Vec3::Z, 1., world.bodies()).unwrap(),
    ));
    let original = world.checkpoint().unwrap();
    for id in [0, 4, 9, 10, usize::MAX] {
        assert!(!world.set_motor_work_enabled(id, true));
        assert_eq!(world.motor_work(id), None);
    }
    assert!(world.set_motor_work_enabled(3, true));
    assert!(world.set_motor_work_enabled(3, false));
    assert_eq!(world.motor_work(3), None);
    assert_eq!(world.checkpoint().unwrap(), original);
}

#[test]
fn nonfinite_power_at_the_last_motor_rolls_back_all_samples_and_bodies() {
    let mut world = system();
    for (i, speed) in [(1, 1.), (2, 1e153)] {
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let motor = Drive::linear(0, i, Vec3::ZERO, Vec3::Z, speed, None, world.bodies()).unwrap();
        world.joints.push(Joint::Drive(motor));
        assert!(world.set_motor_work_enabled(i - 1, true));
    }
    let original = world.checkpoint().unwrap();
    assert_eq!(world.step(DT), Err(Error::ConstraintFailure));
    assert_eq!(world.checkpoint().unwrap(), original);
    assert!(world.set_motor_work_enabled(1, false));
    world.step(DT).unwrap();
    assert_eq!(world.motor_work(0).unwrap().work, 1.);
    assert_eq!(world.bodies()[2].velocity.z, 1e153);
}

#[test]
fn rotating_support_and_offset_marker_use_actual_speed_under_a_force_cap() {
    let mut world = system();
    for spin in [0.75, -0.5] {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        body.angular_velocity = Vec3::X * spin;
        world.add_body(body);
    }
    let motor = Drive::linear(1, 2, Vec3::Y, Vec3::Z, 10., Some(0.5), world.bodies()).unwrap();
    world.joints.push(Joint::Drive(motor));
    assert!(world.set_motor_work_enabled(0, true));
    for _ in 0..8 {
        world.step(1. / 32.).unwrap();
        let m = world.motor_work(0).unwrap();
        let a = &world.bodies()[1];
        let b = &world.bodies()[2];
        let point = b.position + b.direction_to_world(Vec3::Y);
        let relative = a.velocity_to_local(point, b.point_velocity(Vec3::Y));
        assert_eq!(m.effort, 0.5);
        assert!((m.speed - relative.z).abs() < 1e-14);
        assert!(m.power < 0.); // Countering the incoming motion despite a positive command.
        let support = a.direction_to_local(a.velocity_at(point));
        assert!((m.power_a + m.effort * support.z).abs() < 1e-14);
    }
}
