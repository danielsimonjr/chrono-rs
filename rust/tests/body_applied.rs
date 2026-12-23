//! ChSystem applied residual versus measured contact reactions.
use chrono_rs::{
    geometry::CollisionMesh,
    joints::Solver,
    math::Vec3,
    physics::{Body, BodyAccumulator, MeshContactMode, Nsc, Smc, SmcModel, Spring, System},
    surface::TriangleMesh,
};

const DT: f64 = 1. / 1024.;

fn scene(smc: bool, gyro: bool) -> System {
    let mut world = System::new(-Vec3::Z * 2.);
    world.mesh_contact_mode = MeshContactMode::Scalar;
    world.joint_solver = Solver::ChronoPsor;
    if smc {
        assert!(world.set_smc(Some(Smc {
            model: SmcModel::Hooke,
            use_material_properties: false,
            ..Default::default()
        })));
    } else {
        assert!(world.set_nsc(Some(Nsc {
            friction: 0.125,
            restitution: 0.,
            recovery: 1.,
            max_recovery_speed: 0.01,
            ..Default::default()
        })));
    }
    assert!(world.set_max_penetration_recovery_speed(Some(0.01)));
    for plate in [true, false] {
        let mut body = Body::new(if plate { 5. } else { 3. }, Vec3::ZERO).unwrap();
        // body-applied.sh uses no envelope unless the case sets one.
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
        body.inertia = Vec3::new(1., 1.25, 1.5);
        body.use_gyro_torque = gyro;
        body.material.friction = Some(0.125);
        body.material.restitution = Some(0.);
        body.smc_material.kn = 8192.;
        body.smc_material.kt = 512.;
        body.smc_material.gn = 0.;
        body.smc_material.gt = 0.;
        world.add_body(body);
    }
    world
        .add_link(Spring {
            a: 0,
            b: 1,
            local_a: Vec3::new(0.25, 0.125, 0.),
            local_b: Vec3::new(0., -0.125, 0.25),
            rest_length: 0.375,
            stiffness: 64.,
            damping: 2.,
        })
        .unwrap();
    world
}

#[test]
fn applied_residual_and_both_contact_laws_match_chrono() {
    let mut rows = include_str!("body-applied.csv").lines();
    for smc in [false, true] {
        for gyro in [false, true] {
            let mut world = scene(smc, gyro);
            let slot = world.body_mut(1).unwrap().add_accumulator().unwrap();
            assert_eq!(world.applied_load(1), Some(BodyAccumulator::default()));
            assert_eq!(world.applied_load(2), None);
            for step in 1..=16 {
                let tip = world.body_mut(1).unwrap();
                assert!(tip.empty_accumulator(slot));
                assert!(tip.accumulate_force(
                    slot,
                    Vec3::new(1., -0.25, if step <= 8 { -8. } else { 256. }),
                    Vec3::new(0.125, 0., -0.25),
                    true
                ));
                assert!(tip.accumulate_torque(slot, Vec3::new(0.5, 0.25, -0.125), false));
                world.step(DT).unwrap();
                assert!(world
                    .body_mut(1)
                    .unwrap()
                    .accumulate_torque(slot, Vec3::X * 0.25, true));
                // Reading plate first must capture the other body's accumulator too.
                world.applied_load(0).unwrap();
                assert!(world
                    .body_mut(1)
                    .unwrap()
                    .accumulate_torque(slot, Vec3::X * 16., true));

                let mut values = vec![
                    smc as u8 as f64,
                    gyro as u8 as f64,
                    step as f64,
                    world.contact_reports().len() as f64,
                ];
                for id in [0, 1] {
                    let state = world.body(id).unwrap();
                    let applied = world.applied_load(id).unwrap();
                    let contact = world.contact_wrench(id).unwrap();
                    for v in [
                        state.position,
                        state.velocity,
                        state.angular_velocity,
                        applied.force,
                        applied.torque,
                        contact.force,
                        contact.torque,
                    ] {
                        values.extend([v.x, v.y, v.z]);
                    }
                }
                let expected = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|v| v.parse::<f64>().unwrap())
                    .collect::<Vec<_>>();
                assert_eq!(values.len(), expected.len());
                for (i, (value, reference)) in values.into_iter().zip(expected).enumerate() {
                    let tol = if i < 4 { 0. } else { 1e-11 };
                    assert!(
                        (value - reference).abs() <= tol,
                        "smc={smc}, gyro={gyro}, step {step}, field {i}: {value} vs {reference}"
                    );
                }
                if step == 8 {
                    let saved = world.checkpoint().unwrap();
                    let before = world.applied_load(1);
                    world.contacts().unwrap();
                    assert!(world.step(-DT).is_err());
                    assert_eq!(world.applied_load(1), before);
                    assert_eq!(world.checkpoint().unwrap(), saved);
                    world = System::from_checkpoint(&saved).unwrap();
                    assert_eq!(world.applied_load(1), Some(BodyAccumulator::default()));
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn one_step_forces_are_reported_once_and_fixed_bodies_are_inactive() {
    let mut world = System::new(-Vec3::Z);
    let mut body = Body::new(2., Vec3::ZERO).unwrap();
    // body-applied.sh uses no envelope unless the case sets one.
    body.collision_envelope = 0.;
    body.apply_force_at(Vec3::Y * 2., Vec3::X);
    world.add_body(body.clone());
    body.fixed = true;
    world.add_body(body);
    world.step(DT).unwrap();
    // Pending edits for the next solve do not contaminate the last load.
    world.body_mut(0).unwrap().apply_force(Vec3::X);
    let force = BodyAccumulator {
        force: (Vec3::Y - Vec3::Z) * 2.,
        torque: Vec3::Z * 2.,
    };
    assert_eq!(world.applied_load(0), Some(force));
    assert_eq!(world.applied_load(1), Some(BodyAccumulator::default()));
    // The integration trial fails after consuming its scratch loads.
    let saved = world.checkpoint().unwrap();
    assert!(world.step(f64::MAX).is_err());
    assert_eq!(world.applied_load(0), Some(force));
    assert_eq!(world.checkpoint().unwrap(), saved);
    let added = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    assert_eq!(world.applied_load(added), Some(BodyAccumulator::default()));
    world.step(DT).unwrap();
    assert_eq!(world.applied_load(0).unwrap().force, Vec3::X - Vec3::Z * 2.);
    assert_eq!(world.applied_load(0).unwrap().torque, Vec3::ZERO);
    assert_eq!(world.applied_load(added).unwrap().force, -Vec3::Z);
}
