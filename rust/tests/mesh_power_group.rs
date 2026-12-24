//! Two moving tips sharing one plate. Rolling couples remain separate from
//! Chrono's reported contact moments through live filter changes.
use chrono_rs::{
    drive::Drive,
    geometry::CollisionMesh,
    joints::{Joint, Solver},
    math::Vec3,
    physics::{Body, ContactResistance, ContactWrench, MeshContactMode, Nsc, System},
    solver::ChronoPsor,
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;

fn scene(all_rolling: bool) -> System {
    let mut world = System::new(Vec3::ZERO);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 12,
        ..Default::default()
    }));
    assert!(world.set_nsc(Some(Nsc {
        friction: 0.125,
        restitution: 0.,
        recovery: 1.,
        max_recovery_speed: 0.01,
        ..Default::default()
    })));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    // mesh-power-group.sh uses no envelope unless the case sets one.
    ground.collision_envelope = 0.;
    ground.fixed = true;
    world.add_body(ground);
    for (id, mass) in [(1, 5.), (2, 3.), (3, 4.)] {
        let mut body = Body::new(mass, Vec3::ZERO).unwrap();
        // mesh-power-group.sh uses no envelope unless the case sets one.
        body.collision_envelope = 0.;
        let vertices = if id == 1 {
            vec![
                Vec3::new(-2., -2., 0.),
                Vec3::new(2., -2., 0.),
                Vec3::new(0., 2., 0.),
            ]
        } else {
            body.position = Vec3::new(-0.0625, if id == 2 { -0.5 } else { 0.5 }, 0.0625 - 4. * DT);
            if id == 2 {
                body.angular_velocity = Vec3::new(0.5, 1., 2.);
                body.velocity = Vec3::new(0.125, 0.125, -0.125);
            } else {
                body.angular_velocity = Vec3::new(-0.5, 0.75, -1.25);
                body.velocity = Vec3::new(-0.125, 0.25, -0.25);
            }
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
        if all_rolling || id != 2 {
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

fn restart(world: &mut System) {
    let prior = world.contact_wrench(1).unwrap();
    let work = world.contact_work(1).unwrap().work;
    let bytes = world.checkpoint().unwrap();
    world.contacts().unwrap();
    assert!(world.step(-DT).is_err());
    assert_eq!(world.contact_wrench(1), Some(prior));
    assert_eq!(world.checkpoint().unwrap(), bytes);
    *world = System::from_checkpoint(&bytes).unwrap();
    assert_eq!(world.contact_wrench(1), Some(ContactWrench::default()));
    assert_eq!(world.contact_work(1).unwrap().work, work);
    assert_eq!(world.checkpoint().unwrap(), bytes);
}

#[test]
fn simultaneous_rebinding_preserves_wrench_order_and_work() {
    let mut rows = include_str!("mesh-power-group.csv").lines();
    for all_rolling in [false, true] {
        let mut world = scene(all_rolling);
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
            world
                .body_mut(3)
                .unwrap()
                .apply_force(Vec3::Z * if step <= 32 { -256. } else { 1024. });
            match step {
                5 | 18 => assert!(world.set_collision_filter(2, 0, 0)),
                8 | 19 => assert!(world.set_collision_filter(2, 0, 0x7fff)),
                27 => assert!(world.set_collision_filter(3, 0, 0)),
                30 => assert!(world.set_collision_filter(3, 0, 0x7fff)),
                _ => (),
            }
            if matches!(step, 8 | 18 | 30) {
                restart(&mut world);
            }
            world.step(DT).unwrap();
            let m = world.motor_work(1).unwrap();
            let hits = world.contact_reports();
            let mut actual = vec![
                f64::from(all_rolling),
                f64::from(step),
                speed,
                load,
                hits.len() as f64,
                m.effort,
                m.speed,
                m.power,
                m.work,
            ];
            for id in 1..=3 {
                let b = world.body(id).unwrap();
                let w = world.contact_wrench(id).unwrap();
                let work = world.contact_work(id).unwrap();
                for v in [
                    b.position,
                    b.velocity,
                    b.angular_velocity,
                    w.force,
                    w.torque,
                    w.couple,
                ] {
                    actual.extend([v.x, v.y, v.z]);
                }
                let total = world.contact_load_at(id, b.position).unwrap();
                assert_eq!(w.force, total.force);
                assert!((w.torque + w.couple - total.torque).norm() < 1e-10);
                assert!(
                    (w.force.dot(b.velocity) + w.torque.dot(b.angular_velocity) - work.force_power)
                        .abs()
                        < 1e-10
                );
                assert!((w.couple.dot(b.angular_velocity) - work.couple_power).abs() < 1e-10);
            }
            for id in 1..=3 {
                let w = world.contact_work(id).unwrap();
                actual.extend([
                    w.power,
                    w.force_power,
                    w.couple_power,
                    w.work,
                    w.force_work,
                    w.couple_work,
                ]);
            }
            for (r, p) in hits.iter().zip(world.contact_powers()) {
                let forward = r.hit.a == 1;
                actual.push(if forward { r.hit.b } else { r.hit.a } as f64);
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
            }
            let expected: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(actual.len(), expected.len(), "{all_rolling} step {step}");
            for (i, (x, y)) in actual.iter().zip(expected).enumerate() {
                let tol = match i {
                    0..=4 | 81 | 94 => 0.,
                    6 | 8 | 9..=17 | 27..=35 | 45..=53 | 66..=68 | 72..=74 | 78..=80 => 1e-10,
                    _ => 1e-8,
                };
                assert!(
                    (x - y).abs() <= tol,
                    "{all_rolling} step {step} field {i}: {x} vs {y}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn accepted_moment_origin_survives_body_edits_without_work_enabled() {
    let mut world = scene(true);
    assert_eq!(world.contact_wrench(4), None);
    assert_eq!(world.contact_wrench(1), Some(ContactWrench::default()));
    world.step(DT).unwrap();
    let prior = world.contact_wrench(1).unwrap();
    assert!(prior.couple.norm() > 0.);
    let center = world.body(1).unwrap().position;
    world.body_mut(1).unwrap().position += Vec3::Y;
    assert_eq!(world.contact_wrench(1), Some(prior));
    assert!(
        (world.contact_load_at(1, center).unwrap().torque - prior.torque - prior.couple).norm()
            < 1e-10
    );
    let added = world.add_body(Body::new(2., Vec3::ZERO).unwrap());
    assert_eq!(world.contact_wrench(added), Some(ContactWrench::default()));
}
