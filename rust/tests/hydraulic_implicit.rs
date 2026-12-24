//! Evolve the body and circuit states together, driven only by the commands.
#[path = "common/hydraulic.rs"]
mod hydraulic;
use chrono_rs::{
    hydraulic::{Actuator, State},
    math::Vec3,
    physics::{Body, System},
};
use hydraulic::{measure, setup, DT};

#[test]
fn free_spool_pressure_and_rigid_motion_match_implicit_euler() {
    let mut rows = include_str!("hydraulic-implicit.csv").lines();
    for throttle in [false, true] {
        let mut world = setup(throttle);
        for step in 1..=24 {
            let row = rows
                .next()
                .unwrap()
                .split(',')
                .map(|n| n.parse::<f64>().unwrap())
                .collect::<Vec<_>>();
            assert_eq!(row.len(), 49);
            assert_eq!(&row[..2], &[throttle as u8 as f64, step as f64]);
            assert!(world.set_hydraulic_command(0, row[2]));
            let count = world.step_implicit_hydraulics(DT, 50, 1e-8).unwrap();
            assert_eq!(count as f64, row[48]);
            let values = measure(&world);
            assert_eq!(values.len(), 45);
            for (i, (&value, &reference)) in values.iter().zip(&row[3..48]).enumerate() {
                let tolerance = if (1..=3).contains(&i) {
                    1e-7
                } else if i == 6 || i >= 7 && (i - 7) % 19 >= 13 {
                    1e-9
                } else {
                    1e-12
                };
                assert!(
                    (value - reference).abs() <= tolerance,
                    "throttle={throttle}, step {step}, field {}: {value} vs {reference}",
                    i + 3
                );
            }
            if step == 12 {
                let before = world.checkpoint().unwrap();
                assert!(world.step_implicit_hydraulics(DT, 1, 1e-8).is_err());
                assert_eq!(world.checkpoint().unwrap(), before);
                assert_eq!(measure(&world), values);
                world = System::from_checkpoint(&before).unwrap();
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn implicit_rejection_preserves_loads_clock_and_circuit() {
    let mut world = setup(false);
    world.body_mut(1).unwrap().apply_force(Vec3::Y);
    let saved = world.checkpoint().unwrap();
    for (dt, iterations, tolerance) in [
        (0., 50, 1e-8),
        (DT, 0, 1e-8),
        (DT, 100_001, 1e-8),
        (DT, 50, 0.),
        (DT, 50, f64::NAN),
        (DT, 1, 1e-8),
        (f64::MAX, 50, 1e-8),
    ] {
        assert!(world
            .step_implicit_hydraulics(dt, iterations, tolerance)
            .is_err());
        assert_eq!(world.checkpoint().unwrap(), saved);
    }
    let mut direct = System::from_checkpoint(&saved).unwrap();
    for system in [&mut world, &mut direct] {
        system.step_implicit_hydraulics(DT, 50, 1e-8).unwrap();
    }
    assert_eq!(world.checkpoint().unwrap(), direct.checkpoint().unwrap());
    world.body_mut(1).unwrap().radius = 0.2;
    let saved = world.checkpoint().unwrap();
    assert!(world.step_implicit_hydraulics(DT, 50, 1e-8).is_err());
    assert_eq!(world.checkpoint().unwrap(), saved);
}

#[test]
fn two_circuits_sharing_a_fixed_anchor_can_begin_at_equilibrium() {
    let mut world = System::default();
    let mut support = Body::new(1., Vec3::ZERO).unwrap();
    support.fixed = true;
    world.add_body(support);
    assert!(world.step_implicit_hydraulics(DT, 50, 1e-8).is_err());
    for position in [Vec3::X, -Vec3::X] {
        let id = world.add_body(Body::new(500., position).unwrap());
        world
            .add_hydraulic(
                0,
                id,
                Vec3::ZERO,
                Vec3::ZERO,
                Actuator::default(),
                State {
                    spool: 0.,
                    pressure: [0.; 3],
                },
            )
            .unwrap();
    }
    assert_eq!(world.step_implicit_hydraulics(DT, 1, 1e-8), Ok(0));
    for id in [0, 1] {
        assert!(world.set_hydraulic_command(id, 0.5));
    }
    world.step_implicit_hydraulics(DT, 50, 1e-8).unwrap();
    assert!(world.applied_load(1).unwrap().force.x > 0.);
    assert_eq!(
        world.applied_load(1).unwrap().force,
        -world.applied_load(2).unwrap().force
    );
    assert_eq!(world.body(0).unwrap().position, Vec3::ZERO);
}
