//! EULER_IMPLICIT_LINEARIZED with earlier sampled RHS. The CSV supplies
//! commands only. Pressures, body poses and rates are all predictions.
#[path = "common/hydraulic.rs"]
mod hydraulic;
use chrono_rs::{
    hydraulic::{Actuator, State, Throttle},
    math::Vec3,
    physics::{Body, System},
};
use hydraulic::{measure, setup, DT};

fn triple() -> System {
    let mut world = setup(false);
    let mut c = Body::new(250., Vec3::new(1., 0.25, 0.5)).unwrap();
    c.velocity = Vec3::new(0.0078125, 0., 0.0625);
    c.angular_velocity = Vec3::Y * 0.25;
    c.inertia = Vec3::new(12., 15., 20.);
    let id = world.add_body(c);
    let anchor = Vec3::new(0.125, 0., 0.25);
    let actuator = Actuator {
        throttle: Some(Throttle::default()),
        ..Actuator::default()
    };
    assert_eq!(
        world.add_hydraulic(1, id, anchor, -anchor, actuator, State::default()),
        Some(1)
    );
    world
}

fn sample(world: &System, two: bool) -> Vec<f64> {
    let single = measure(world);
    if !two {
        return single;
    }
    let mut values = Vec::new();
    for id in [0, 1] {
        let (state, stroke, _, response) = world.hydraulic_state(id).unwrap();
        values.push(state.spool);
        values.extend(state.pressure);
        values.extend([stroke, response.force]);
    }
    values.extend_from_slice(&single[7..]);
    let b = world.body(2).unwrap();
    let p = b.position;
    let q = b.orientation;
    values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
    let applied = world.applied_load(2).unwrap();
    for v in [
        b.velocity,
        b.angular_velocity,
        applied.force,
        applied.torque,
    ] {
        values.extend([v.x, v.y, v.z]);
    }
    values
}

fn replay(
    mut world: System,
    rows: impl Iterator<Item = &'static str>,
    two: bool,
    throttle: bool,
    ordered: bool,
) {
    let circuits = if two { 12 } else { 7 };
    let mut count = 0;
    for (k, line) in rows.enumerate() {
        count += 1;
        let row = line
            .split(',')
            .map(|s| s.parse::<f64>().unwrap())
            .collect::<Vec<_>>();
        let step = k + 1;
        assert_eq!(row.len(), if two { 72 } else { 48 });
        if two {
            assert_eq!(row[0], step as f64);
            assert!(world.set_hydraulic_command(0, row[1]));
            assert!(world.set_hydraulic_command(1, row[2]));
        } else {
            assert_eq!(&row[..2], &[throttle as u8 as f64, step as f64]);
            assert!(world.set_hydraulic_command(0, row[2]));
        }
        // Restore after changing the command, before advancing. The latched
        // input still drives this solve. The new command applies next step.
        if [9, 13, 21].contains(&step) {
            let bytes = world.checkpoint().unwrap();
            world = System::from_checkpoint(&bytes).unwrap();
            assert_eq!(world.checkpoint().unwrap(), bytes);
        }
        if ordered {
            world.step_sparse_qr_hydraulics(DT).unwrap();
        } else {
            world.step_linearized_hydraulics(DT).unwrap();
        }
        assert_eq!(world.time(), DT * step as f64);
        let values = sample(&world, two);
        assert_eq!(values.len(), row.len() - 3);
        for (i, (&value, &reference)) in values.iter().zip(&row[3..]).enumerate() {
            let tolerance = if i < circuits {
                match i % (if two { 6 } else { 7 }) {
                    0..=3 => 0.,        // spool and pressures
                    4 => 1e-14,         // stroke
                    5 if !two => 1e-14, // speed
                    _ => 1e-9,          // actuator force
                }
            } else if (i - circuits) % 19 >= 13 {
                1e-9
            } else {
                1e-14
            };
            assert!(
                (value - reference).abs() <= tolerance,
                "two={two} throttle={throttle}, step {step} field {}: {value} vs {reference}",
                i + 3
            );
        }
    }
    assert_eq!(count, 24);
}

#[test]
fn freely_evolving_hydraulics_follow_linearized_chrono() {
    for ordered in [false, true] {
        let mut rows = include_str!("hydraulic-applied.csv").lines();
        for throttle in [false, true] {
            replay(
                setup(throttle),
                rows.by_ref().take(24),
                false,
                throttle,
                ordered,
            );
        }
        assert!(rows.next().is_none());
        replay(
            triple(),
            include_str!("hydraulic-linearized.csv").lines(),
            true,
            false,
            ordered,
        );
    }
}

#[test]
fn full_descriptor_budget_is_independent_of_the_reduced_path() {
    let mut world = setup(false);
    for i in 2..=20 {
        world.add_body(Body::new(1., Vec3::X * i as f64).unwrap());
    }
    // 21 moving bodies and three ODE unknowns take 129 slots.
    let before = world.checkpoint().unwrap();
    assert!(world.step_sparse_qr_hydraulics(DT).is_err());
    assert_eq!(world.checkpoint().unwrap(), before);
    world.step_linearized_hydraulics(DT).unwrap();
    world.body_mut(20).unwrap().fixed = true;
    world.step_sparse_qr_hydraulics(DT).unwrap();
}

fn history(bytes: &[u8]) -> Option<usize> {
    bytes.windows(4).position(|w| w == b"HY02")
}

#[test]
fn linearized_history_is_validated_and_retryable() {
    let mut world = triple();
    world.set_hydraulic_command(0, 0.5);
    world.step_linearized_hydraulics(DT).unwrap();
    world.body_mut(1).unwrap().apply_force(Vec3::X * 100.);
    let saved = world.checkpoint().unwrap();
    let values = sample(&world, true);
    for dt in [0., -DT, f64::NAN, f64::INFINITY, f64::MAX, 1.] {
        assert!(world.step_linearized_hydraulics(dt).is_err());
        assert_eq!(world.checkpoint().unwrap(), saved);
        assert_eq!(sample(&world, true), values);
    }
    let pos = history(&saved).unwrap();
    for n in [0u32, 1, 3, u32::MAX] {
        let mut broken = saved.clone();
        broken[pos + 4..pos + 8].copy_from_slice(&n.to_le_bytes());
        assert!(System::from_checkpoint(&broken).is_none());
    }
    for (offset, x) in [(8, -0.2), (16, f64::INFINITY), (24, f64::NAN)] {
        let mut broken = saved.clone();
        broken[pos + offset..pos + offset + 8].copy_from_slice(&x.to_le_bytes());
        assert!(System::from_checkpoint(&broken).is_none());
    }
    let mut clean = System::from_checkpoint(&saved).unwrap();
    world.step_linearized_hydraulics(DT).unwrap();
    clean.step_linearized_hydraulics(DT).unwrap();
    assert_eq!(world.checkpoint().unwrap(), clean.checkpoint().unwrap());
    let joint = chrono_rs::joints::Joint::lock_revolute(
        0,
        1,
        chrono_rs::math::Frame::IDENTITY,
        world.bodies(),
    )
    .unwrap();
    world.joints.push(joint);
    let joined = world.checkpoint().unwrap();
    assert!(world.step_linearized_hydraulics(DT).is_err());
    assert_eq!(world.checkpoint().unwrap(), joined);
}

#[test]
fn fixed_support_and_integrator_switch() {
    let mut world = System::default();
    let mut support = Body::new(1., Vec3::ZERO).unwrap();
    support.fixed = true;
    world.add_body(support);
    world.add_body(Body::new(500., Vec3::X).unwrap());
    assert!(world.step_linearized_hydraulics(DT).is_err());
    world
        .add_hydraulic(
            0,
            1,
            Vec3::ZERO,
            Vec3::ZERO,
            Actuator::default(),
            State::default(),
        )
        .unwrap();
    world.set_hydraulic_command(0, 0.5);
    let first = world.hydraulic_state(0).unwrap().3.force;
    world.step_linearized_hydraulics(DT).unwrap();
    assert_eq!(world.body(0).unwrap().position, Vec3::ZERO);
    assert_eq!(
        world.body(1).unwrap().velocity,
        Vec3::X * (first * DT / 500.)
    );
    let saved = world.checkpoint().unwrap();
    assert!(history(&saved).is_some());
    for i in 0..3 {
        let mut test = System::from_checkpoint(&saved).unwrap();
        match i {
            0 => test.step(DT).unwrap(),
            1 => {
                test.step_implicit_hydraulics(DT, 50, 1e-8).unwrap();
            }
            _ => assert!(test.set_hydraulic_state(0, State::default())),
        }
        assert!(history(&test.checkpoint().unwrap()).is_none());
    }
}
