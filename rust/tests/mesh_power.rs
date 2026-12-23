//! Mesh contacts between a motor-driven plate and a spinning, loaded tip.
use chrono_rs::{
    drive::Drive,
    geometry::CollisionMesh,
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, ContactResistance, ContactWork, MeshContactMode, Nsc, System},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;

fn scene(resistance: bool) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.set_spring_damper();
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.125,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.01,
        ..Default::default()
    })));
    assert!(world.set_max_penetration_recovery_speed(Some(0.01)));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-power.sh uses no envelope unless the case sets one.
    ground.collision_envelope = 0.;
    ground.fixed = true;
    world.add_body(ground);
    for plate in [true, false] {
        let mut body = Body::new(if plate { 5. } else { 3. }, Vec3::ZERO).unwrap();
        // mesh-power.sh uses no envelope unless the case sets one.
        body.collision_envelope = 0.;
        let vertices = if plate {
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::new(0., 2., 0.),
            ]
        } else {
            body.position = Vec3::new(-0.0625, 0., 0.0625 - DT);
            body.angular_velocity = Vec3::new(0.5, 1., 2.);
            body.velocity = Vec3::new(0.125, 0.125, -0.125);
            vec![
                Vec3::new(0.0625, 0., 0.),
                Vec3::new(-0.2, 0.2, 0.25),
                Vec3::new(0.2, 0.2, 0.25),
            ]
        };
        body.mesh = Some(
            CollisionMesh::new(TriangleMesh::new(vertices, vec![[0, 1, 2]]).unwrap()).unwrap(),
        );
        body.mesh_sweep_radius = 1. / 32.;
        if resistance {
            body.resistance = ContactResistance {
                rolling: 1. / 32.,
                spinning: 1. / 64.,
            };
        }
        world.add_body(body);
    }
    world
        .joints
        .push(Joint::prismatic(0, 1, Vec3::ZERO, Vec3::X, world.bodies()).unwrap());
    let drive = Drive::linear(0, 1, Vec3::ZERO, Vec3::X, 0., None, world.bodies()).unwrap();
    world.joints.push(Joint::Drive(drive));
    assert!(world.set_motor_work_enabled(1, true));
    world
}

#[test]
fn measured_power_matches_chrono_wrenches_and_restart() {
    let mut rows = include_str!("mesh-power.csv").lines();
    for resistance in [false, true] {
        let mut world = scene(resistance);
        let initial = world.checkpoint().unwrap();
        assert!(!world.contact_work_enabled());
        assert_eq!(world.contact_work(1), None);
        world.set_contact_work_enabled(true);
        assert_eq!(world.contact_work(3), None);
        assert_eq!(world.contact_work(2), Some(ContactWork::default()));
        world = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert!(world.contact_work_enabled());
        world.set_contact_work_enabled(false);
        assert_eq!(world.checkpoint().unwrap(), initial);
        world.set_contact_work_enabled(true);
        for step in 1..=40 {
            let speed = match step {
                1..=8 => 0.5,
                9..=16 => -0.75,
                17..=24 => 0.25,
                _ => 0.,
            };
            let load = if step <= 28 { -96. } else { 1024. };
            let Joint::Drive(drive) = &mut world.joints[1] else {
                unreachable!()
            };
            assert!(drive.set_speed(speed));
            world.body_mut(2).unwrap().apply_force(Vec3::Z * load);
            world.step(DT).unwrap();
            let hits = world.contact_reports();
            let powers = world.contact_powers();
            assert_eq!(powers.len(), hits.len());
            let m = world.motor_work(1).unwrap();
            let mut actual = vec![
                f64::from(resistance),
                f64::from(step),
                speed,
                load,
                hits.len() as f64,
                m.effort,
                m.speed,
                m.power,
                m.work,
            ];
            for id in [1, 2] {
                let b = world.body(id).unwrap();
                let f = world.contact_load_at(id, b.position).unwrap();
                for v in [b.position, b.velocity, b.angular_velocity, f.force] {
                    actual.extend([v.x, v.y, v.z]);
                }
                let total = f.force.dot(b.velocity) + f.torque.dot(b.angular_velocity);
                assert!((world.contact_work(id).unwrap().power - total).abs() < 1e-10);
            }
            for id in [1, 2] {
                let w = world.contact_work(id).unwrap();
                assert_eq!(w.power, w.force_power + w.couple_power);
                assert_eq!(w.work, w.force_work + w.couple_work);
                actual.extend([
                    w.power,
                    w.force_power,
                    w.couple_power,
                    w.work,
                    w.force_work,
                    w.couple_work,
                ]);
            }
            for (r, p) in hits.iter().zip(powers) {
                let forward = r.hit.a == 1;
                for v in [r.force, r.torque] {
                    let x = if forward { v } else { -v };
                    actual.extend([x.x, x.y, x.z]);
                }
                actual.extend(if forward {
                    [p.power_a, p.power_b]
                } else {
                    [p.power_b, p.power_a]
                });
                actual.extend([p.normal, p.sliding, p.rolling, p.spinning]);
                assert!(
                    (p.power_a + p.power_b - p.normal - p.sliding - p.rolling - p.spinning).abs()
                        < 1e-10
                );
            }
            let expected: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(actual.len(), expected.len(), "{resistance} step {step}");
            for (i, (x, y)) in actual.iter().zip(expected).enumerate() {
                let tol = match i {
                    0..=4 => 0.,
                    6 | 8 | 9..=17 | 21..=29 | 36..=38 | 42..=44 => 1e-10,
                    _ => 1e-8,
                };
                assert!(
                    (x - y).abs() <= tol,
                    "{resistance} step {step} field {i}: {x} vs {y}"
                );
            }
            if step == 8 || step == 28 {
                let snapshot = powers.to_vec();
                let before = world.contact_work(2).unwrap();
                let saved = world.checkpoint().unwrap();
                let offset = |tag: &[u8; 4]| saved.windows(4).position(|s| s == tag).unwrap();
                assert!(offset(b"MW01") < offset(b"CW01"));
                assert!(offset(b"CW01") < offset(b"RC01"));
                world.set_contact_work_enabled(true);
                world.contacts().unwrap();
                assert!(world.step(-DT).is_err());
                assert_eq!(world.contact_powers(), snapshot);
                assert_eq!(world.contact_work(2), Some(before));
                assert_eq!(world.checkpoint().unwrap(), saved);
                world = System::from_checkpoint(&saved).unwrap();
                assert!(world.contact_powers().is_empty());
                assert!(world.contact_reports().is_empty());
                assert_eq!(
                    world.contact_work(2),
                    Some(ContactWork {
                        power: 0.,
                        force_power: 0.,
                        couple_power: 0.,
                        ..before
                    })
                );
                assert_eq!(world.motor_work(1), Some(m));
                assert_eq!(world.checkpoint().unwrap(), saved);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn opposite_contact_powers_cancel_only_in_the_body_totals() {
    let mut world = System::new(Vec3::ZERO);
    world.set_spring_damper();
    world.set_contact_work_enabled(true);
    world.contact_stiffness = 64.;
    world.contact_damping = 0.;
    for x in [-0.875, 0., 0.875] {
        let mut body = Body::new(1., Vec3::X * x).unwrap();
        // mesh-power.sh uses no envelope unless the case sets one.
        body.collision_envelope = 0.;
        body.fixed = x != 0.;
        body.radius = 0.5;
        if !body.fixed {
            body.velocity = Vec3::X * 0.25;
        }
        world.add_body(body);
    }
    world.step(DT).unwrap();
    assert_eq!(world.contact_powers().len(), 2);
    for (report, p) in world.contact_reports().iter().zip(world.contact_powers()) {
        let (side, expected) = if report.hit.a == 1 {
            (p.power_a, -report.force.x * 0.25)
        } else {
            (p.power_b, report.force.x * 0.25)
        };
        assert_eq!(expected.abs(), 2.);
        assert_eq!(side, expected);
        assert_eq!(p.normal, expected);
    }
    assert_eq!(world.contact_work(1), Some(ContactWork::default()));
}

#[test]
fn overflowing_power_requires_a_clean_retry() {
    let mut world = System::new(Vec3::ZERO);
    world.set_spring_damper();
    for x in [0., 0.875] {
        let mut body = Body::new(1., Vec3::X * x).unwrap();
        // mesh-power.sh uses no envelope unless the case sets one.
        body.collision_envelope = 0.;
        body.radius = 0.5;
        world.add_body(body);
    }
    world.set_contact_work_enabled(true);
    world.step(DT).unwrap();
    let last = world.contact_powers().to_vec();
    world.contact_stiffness = 1e160;
    let snapshot = world.checkpoint().unwrap();
    assert!(world.step(DT).is_err());
    assert_eq!(world.contact_powers(), last);
    assert_eq!(world.checkpoint().unwrap(), snapshot);
    world.set_contact_work_enabled(false);
    world.step(DT).unwrap();
    assert!(world.contact_powers().is_empty());
    assert_eq!(world.contact_reports().len(), 1);
}
