//! Contact-only resultants on both moving and fixed rigid bodies.
use chrono_rs::{
    joints::Joint,
    math::{Quat, Vec3},
    physics::{Body, ContactLoad, Error, Nsc, System},
};

fn ball(mass: f64, radius: f64, center: Vec3) -> Body {
    let mut body = Body::new(mass, center).unwrap();
    body.radius = radius;
    body.inertia = Vec3::new(1., 1., 1.) * (0.4 * mass * radius * radius);
    body
}

fn floor() -> Body {
    let mut body = Body::cuboid(1., -0.05 * Vec3::Z, Vec3::new(20., 20., 0.1)).unwrap();
    body.fixed = true;
    body
}

fn near(actual: Vec3, expected: Vec3) {
    assert!(
        (actual - expected).norm() < 1e-8,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn eight_falling_spheres_load_the_fixed_floor() {
    // src/tests/unit_tests/physics/utest_CH_compute_contact.cpp. The distant
    // walls of the C++ container never touch the balls, so just use its base.
    let gravity = -9.81 * Vec3::Z;
    let weight = 8. * 5. * gravity;
    for nsc in [false, true] {
        let mut world = System::new(gravity);
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.contact_stiffness = 2e4;
        world.contact_damping = 500.;
        assert!(world.set_friction(0.4, 0.2));
        // The material of the C++ test: friction 0.4f, restitution 0, default recovery.
        assert!(world.set_nsc(nsc.then_some(Nsc {
            friction: f64::from(0.4f32),
            restitution: 0.,
            ..Nsc::default()
        })));
        for i in 0..8 {
            let x = 0.1 * i as f64;
            world.add_body(ball(5., 0.05, Vec3::new(x, x, 0.06)));
        }
        let ground = world.add_body(floor());
        for step in 1..=600 {
            world.step(0.005).unwrap();
            if step > 50 {
                let load = world.contact_load(ground).unwrap();
                assert!(
                    (load.force - weight).norm() < 1e-3 * weight.norm(),
                    "NSC={nsc}, step {step}, force {:?}",
                    load.force
                );
                // Mean lever arm of the eight equally loaded contacts.
                near(load.torque, Vec3::new(0.35, 0.35, 0.).cross(load.force));
            }
        }
    }
}

#[test]
fn oblique_sliding_impact_reports_world_force_and_torque_at_each_center() {
    let dt = 0.01;
    let slip = Vec3::new(0.6, 0.8, 0.);
    let velocity = 10. * slip - Vec3::Z;
    for nsc in [false, true] {
        let mut world = System::new(Vec3::ZERO);
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        world.contact_stiffness = 1000.;
        world.contact_damping = 0.;
        assert!(world.set_friction(0.2, 0.1));
        assert!(world.set_nsc(nsc.then_some(Nsc {
            friction: 0.2,
            recovery: 0.,
            restitution: 0.,
            ..Nsc::default()
        })));
        let ground = world.add_body(floor());
        let position = Vec3::new(1., -0.7, 0.4);
        let mut moving = ball(2., 0.5, position);
        moving.velocity = velocity;
        moving.orientation = Quat::from_axis_angle(Vec3::X, 0.7);
        let id = world.add_body(moving);
        world.step(dt).unwrap();

        // NSC stops a 2 kg ball closing at 1 m/s. The penalty spring
        // compresses by 0.1 m. Both models saturate at the sliding limit.
        let normal = if nsc { 2. / dt } else { 100. };
        let force = normal * (Vec3::Z - 0.2 * slip);
        let support = world.contact_load(ground).unwrap();
        let impact = world.contact_load(id).unwrap();
        near(support.force, -force);
        near(impact.force, force);

        // NSC uses the witness midpoint. Penalty loads act at each surface.
        let arm = if nsc { -0.45 } else { -0.5 };
        near(impact.torque, (arm * Vec3::Z).cross(force));
        let floor_arm = Vec3::new(1., -0.7, if nsc { 0. } else { 0.05 });
        near(support.torque, floor_arm.cross(-force));
        let after = world.body(id).unwrap();
        near(
            impact.force * dt,
            (after.velocity - velocity) * after.mass(),
        );
        near(impact.torque * dt, after.angular_velocity * after.inertia.x);
    }
}

#[test]
fn only_successful_steps_publish_reports_and_restart_clears_them() {
    for nsc in [false, true] {
        let mut world = System::new(-9.81 * Vec3::Z);
        world.joint_solver = chrono_rs::joints::Solver::Psor;
        let ground = world.add_body(floor());
        // The penalty law needs an overlap to carry the ball. NSC corrects any overlap in one
        // step, as ChContactNSC, so its ball starts at rest on the floor, inside the envelope.
        let z = if nsc { 0.5 } else { 0.49999 };
        let id = world.add_body(ball(2., 0.5, z * Vec3::Z));
        assert!(world.set_nsc(nsc.then_some(Nsc::default())));
        // The guide carries the horizontal load. Its two constraint rows
        // precede the NSC contact rows and must stay out of the report.
        world.joints.push(Joint::Guide {
            body: id,
            origin: Vec3::ZERO,
            axis: Vec3::Z,
        });
        world.body_mut(id).unwrap().apply_force(20. * Vec3::X);
        let load = |w: &System| w.contact_load(ground).unwrap();
        let zero = ContactLoad::default();
        assert!(world.contact_load(id + 1).is_none());
        assert_eq!(load(&world), zero);
        world.step(0.001).unwrap();
        assert!(load(&world).force.z < 0.);
        near(
            world.contact_load(id).unwrap().force,
            -load(&world).force.z * Vec3::Z,
        );

        let mut replay = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert_eq!(load(&replay), zero);
        replay.step(0.001).unwrap();
        world.step(0.001).unwrap();
        let last = load(&world);
        assert!(last.force.z < 0.);
        assert_eq!(load(&replay), last);
        let extra = world.add_body(Body::new(1., Vec3::Z).unwrap());
        assert_eq!(world.contact_load(extra), Some(zero));

        // Refresh the geometry, then fail after contact detection in the
        // joint solve. Neither operation may replace the last good load.
        world.body_mut(id).unwrap().mask = 0;
        assert!(world.contacts().unwrap().is_empty());
        assert_eq!(load(&world), last);
        world.joints.push(Joint::Guide {
            body: id,
            origin: Vec3::ZERO,
            axis: Vec3::ZERO,
        });
        assert_eq!(world.step(0.001), Err(Error::ConstraintFailure));
        assert_eq!(load(&world), last);
        world.joints.pop();
        world.step(0.001).unwrap();
        assert_eq!(load(&world), zero);
    }
}

#[test]
fn scalar_smc_ignores_envelopes_and_keeps_sharp_and_rounded_supports() {
    use chrono_rs::physics::{MeshContactMode, Smc};

    for margin in [0., 1. / 128.] {
        for cylinder in [false, true] {
            let mut world = System::new(Vec3::ZERO);
            world.joint_solver = chrono_rs::joints::Solver::Psor;
            world.mesh_contact_mode = MeshContactMode::Scalar;
            assert!(world.set_smc(Some(Smc::default())));
            let mut support = if cylinder {
                let mut c = Body::cylinder(1., -0.5 * Vec3::Z, 1., 1.).unwrap();
                c.mesh_cylinder_margin = margin;
                c
            } else {
                let mut b = floor();
                b.mesh_box_margin = margin;
                b
            };
            support.fixed = true;
            support.collision_envelope = 0.125;
            world.add_body(support);
            world.add_body(ball(1., 0.25, 0.26 * Vec3::Z));
            assert!(world.contacts().unwrap().is_empty());
            world.step(1. / 1024.).unwrap();
            assert_eq!(world.contact_load(1).unwrap().force, Vec3::ZERO);
            world.body_mut(1).unwrap().position.z = 0.24;
            let hits = world.contacts().unwrap();
            assert_eq!(hits.len(), 1);
            assert!((hits[0].contact.depth + 0.01).abs() < 1e-6);
            world.step(1. / 1024.).unwrap();
            let load = world.contact_load(1).unwrap();
            assert!(load.force.z > 0.);
            near(load.force, -world.contact_load(0).unwrap().force);
            world.body_mut(1).unwrap().mask = 0;
            assert!(world.contacts().unwrap().is_empty());
        }
    }
}
