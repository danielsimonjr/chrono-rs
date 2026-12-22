//! Two additions to physics::System for the track lane: custom contacts that a caller adds to
//! the next step (`ChSystem::RegisterCustomCollisionCallback`), and the ChSolverBB settings of a
//! Chrono vehicle (`Solver::ChronoBb`). Closed-form checks: a resting body takes its weight,
//! rejected contacts and a failed step keep the state.
use chrono_rs::{geometry::Contact, math::Vec3, physics::Hit};

// A free 2 kg body held by one custom contact on a fixed body, with the vehicle solver.
fn resting(solver: chrono_rs::joints::Solver) -> (chrono_rs::physics::System, Hit) {
    use chrono_rs::physics::{BbContactSettings, Body, Nsc, System};
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.set_nsc(Some(Nsc {
        recovery: 1.,
        ..Nsc::default()
    }));
    world.joint_solver = solver;
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 150,
        record_violation: false,
    }));
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    world.add_body(Body::new(2., Vec3::new(0., 0., 0.5)).unwrap());
    let hit = Hit {
        a: 0,
        b: 1,
        contact: Contact {
            normal: Vec3::Z,
            point_a: Vec3::new(0., 0., 0.),
            point_b: Vec3::new(0., 0., 0.),
            depth: 0.,
            effective_radius: 0.,
        },
    };
    (world, hit)
}

#[test]
fn custom_contacts_hold_a_body_for_one_step() {
    use chrono_rs::joints::Solver;
    for solver in [Solver::ChronoBb, Solver::BarzilaiBorweinContact] {
        let (mut world, hit) = resting(solver);
        // Rejected: an unknown body, a body with itself, a normal that is not unit.
        for bad in [
            Hit { b: 2, ..hit },
            Hit { b: 0, ..hit },
            Hit {
                contact: Contact {
                    normal: Vec3::new(0., 0., 2.),
                    ..hit.contact
                },
                ..hit
            },
        ] {
            assert!(!world.set_custom_contacts(&[hit, bad]));
            assert!(world.custom_contacts().is_empty());
        }
        assert!(world.set_custom_contacts(&[hit]));
        world.step(1e-3).unwrap();
        // The contact takes the weight: the body does not move.
        let b = world.body(1).unwrap();
        assert!(
            b.velocity.norm() < 1e-12,
            "{solver:?}: {}",
            b.velocity.norm()
        );
        assert_eq!(world.contact_reports().len(), 1);
        let force = world.contact_reports()[0].force;
        assert!((force.z - 2. * 9.81).abs() < 1e-9, "{solver:?}: {force:?}");
        // The accepted step used them up: the next step is free flight.
        assert!(world.custom_contacts().is_empty());
        world.step(1e-3).unwrap();
        let v = world.body(1).unwrap().velocity.z;
        // The residual velocity of the held step (below 1e-12) carries over.
        assert!((v + 9.81e-3).abs() < 1e-12, "{v}");
    }
}

#[test]
fn chrono_bb_refuses_rolling_resistance_and_keeps_the_state() {
    use chrono_rs::{joints::Solver, physics::ContactResistance};
    let (mut world, hit) = resting(Solver::ChronoBb);
    world.body_mut(1).unwrap().resistance = ContactResistance {
        rolling: 0.01,
        spinning: 0.,
    };
    world.body_mut(0).unwrap().resistance = world.body(1).unwrap().resistance;
    assert!(world.set_custom_contacts(&[hit]));
    let before = world.body(1).unwrap().clone();
    assert!(world.step(1e-3).is_err());
    let after = world.body(1).unwrap();
    assert_eq!(
        (after.position, after.velocity),
        (before.position, before.velocity)
    );
    assert_eq!(world.time(), 0.);
    // A failed step keeps the custom contacts for the next attempt.
    assert_eq!(world.custom_contacts(), &[hit]);
}

// ChSystem::ComputeCollisions runs the custom collision callbacks after the collision
// system has reported its contacts, so the broadphase and narrowphase callbacks of the
// collision system never see a custom contact: rejecting every pair keeps it.
#[test]
fn custom_contacts_skip_the_collision_callbacks() {
    use chrono_rs::joints::Solver;
    use std::sync::Arc;
    let (mut world, hit) = resting(Solver::ChronoBb);
    world.register_broadphase_callback(Some(Arc::new(|_, _| false)));
    world.register_narrowphase_callback(Some(Arc::new(|_, _, _| false)));
    assert!(world.set_custom_contacts(&[hit]));
    world.step(1e-3).unwrap();
    assert_eq!(world.contact_reports().len(), 1);
    assert!(world.body(1).unwrap().velocity.norm() < 1e-12);
}

// A Chrono vehicle solves every step with ChSolverBB, also a step without contacts: a
// pendulum on a revolute reports the BB solve, stopped at the iteration limit.
#[test]
fn chrono_bb_solves_contact_free_steps() {
    use chrono_rs::{
        joints::{Joint, Solver},
        physics::BbContactSettings,
    };
    let (mut world, _) = resting(Solver::ChronoBb);
    assert!(world.set_bb_contact_settings(BbContactSettings {
        max_iterations: 1,
        record_violation: false,
    }));
    let pendulum = world.body_mut(1).unwrap();
    pendulum.position = Vec3::new(0.5, 0., 0.);
    pendulum.velocity = Vec3::new(0., 0., 1.);
    let joint = Joint::revolute(0, 1, Vec3::ZERO, Vec3::Y, world.bodies()).unwrap();
    world.joints.push(joint);
    world.step(1e-3).unwrap();
    let stats = world.contact_solve_stats().unwrap();
    assert_eq!(stats.iterations, 1);
    assert!(!stats.converged);
}

// One step with 16,384 custom contacts stays near 31 MiB (about 1.6 KiB per contact); a
// longer list is refused before it is copied, so one call stays below 96 MiB.
#[test]
fn custom_contacts_are_limited_to_16384() {
    use chrono_rs::joints::Solver;
    let (mut world, hit) = resting(Solver::ChronoBb);
    assert!(world.set_custom_contacts(&vec![hit; 16_384]));
    assert_eq!(world.custom_contacts().len(), 16_384);
    assert!(!world.set_custom_contacts(&vec![hit; 16_385]));
    assert_eq!(world.custom_contacts().len(), 16_384);
}
