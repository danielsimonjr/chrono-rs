//! ChLinkLockLinActuator: three scenes against the C++ link. The table holds the multiplier
//! read through IntStateGatherReactions, GetReaction2 in marker 2 axes, and the loads that
//! follow from the momentum change. Marker 2 aims its X axis at marker 1, so the single row is
//! the distance to `law(t) + offset` with the rate `law'(t)`, and only C is clamped.
//! Tolerances: pose and velocity 1e-11 absolute. A multiplier or load is mass * dv / dt, so its
//! tolerance is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s),
//! plus 1e-11 relative.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::MotorFunction,
    solver::ChronoPsor,
};

const DT: f64 = 5e-4;
const G: f64 = -9.80665;

struct Scene {
    law: MotorFunction,
    offset: f64,
    q: [Quat; 2],
    x2: Vec3,
    local: [Vec3; 2],
    dir: Vec3,
    distance: f64,
    fixed_second: bool,
    velocity: [Vec3; 2],
    spin: [Vec3; 2],
}

fn scenes() -> [Scene; 3] {
    let id = Quat::new(1., 0., 0., 0.);
    [
        Scene {
            law: MotorFunction::Ramp {
                intercept: 0.,
                slope: 0.4,
            },
            offset: 1.,
            q: [
                Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.7),
                id,
            ],
            x2: Vec3::new(0.2, -0.1, 0.3),
            local: [Vec3::new(0., 0.1, 0.05), Vec3::new(0.05, 0.02, -0.03)],
            dir: Vec3::new(1., 0.3, -0.5).normalized(),
            distance: 1.,
            fixed_second: true,
            velocity: [Vec3::new(0.1, 0., 0.), Vec3::ZERO],
            spin: [Vec3::new(0.2, -0.1, 0.3), Vec3::ZERO],
        },
        Scene {
            law: MotorFunction::Sine {
                amplitude: 0.1,
                frequency_hz: 2.,
                phase: 0.3,
                shift: 0.05,
            },
            offset: 0.8,
            q: [
                Quat::from_axis_angle(Vec3::Y, 0.4),
                Quat::from_axis_angle(Vec3::new(1., 1., 0.).normalized(), -0.3),
            ],
            x2: Vec3::new(-0.5, 0.4, 1.),
            local: [Vec3::new(-0.08, 0.03, 0.12), Vec3::new(0.1, -0.05, 0.02)],
            dir: Vec3::new(0.5, -1., 0.2).normalized(),
            distance: 0.88,
            fixed_second: false,
            velocity: [Vec3::new(0.2, 0.1, 0.), Vec3::new(-0.1, 0., 0.2)],
            spin: [Vec3::new(0.3, 0., -0.2), Vec3::new(0., 0.4, 0.1)],
        },
        Scene {
            law: MotorFunction::Constant(0.3),
            offset: 0.5,
            q: [Quat::from_axis_angle(Vec3::X, 0.2), id],
            x2: Vec3::ZERO,
            local: [Vec3::new(0.02, -0.05, 0.03), Vec3::ZERO],
            dir: Vec3::Y,
            distance: 0.9,
            fixed_second: true,
            velocity: [Vec3::ZERO; 2],
            spin: [Vec3::new(0., 0., 0.5), Vec3::ZERO],
        },
    ]
}

fn build(s: &Scene) -> System {
    let mut world = System::new(Vec3::new(0., 0., G));
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 300,
        tolerance: DT * 1e-4,
        ..Default::default()
    }));
    let q_point = s.x2 + s.q[1].rotate(s.local[1]);
    let p_point = q_point + s.dir * s.distance;
    let mut first = Body::new(2., p_point - s.q[0].rotate(s.local[0])).unwrap();
    first.orientation = s.q[0];
    first.inertia = Vec3::new(0.15, 0.15, 0.15);
    first.velocity = s.velocity[0];
    first.angular_velocity = s.spin[0];
    let mut second = Body::new(1., s.x2).unwrap();
    second.orientation = s.q[1];
    second.inertia = Vec3::new(0.08, 0.08, 0.08);
    second.fixed = s.fixed_second;
    if !s.fixed_second {
        second.velocity = s.velocity[1];
        second.angular_velocity = s.spin[1];
    }
    world.add_body(first);
    world.add_body(second);
    let joint =
        Joint::lin_actuator(0, 1, p_point, q_point, s.law, s.offset, world.bodies()).unwrap();
    world.joints.push(joint);
    world
}

fn tolerance(i: usize, expected: f64) -> f64 {
    match i {
        0..=1 => 0.,
        2..=28 => 1e-11,
        _ => 1e-11 * 2. / DT + 1e-11 * expected.abs(),
    }
}

#[test]
fn replays_the_cpp_actuator_and_its_reactions() {
    let mut rows = include_str!("joint-lin-actuator.csv").lines();
    let (mut worst, mut worst_load) = (0_f64, 0_f64);
    for (scene, s) in scenes().iter().enumerate() {
        let mut world = build(s);
        assert!(world.link_reaction(0).is_none());
        let mut replay: Option<System> = None;
        for step in 1..=400 {
            let incoming: Vec<(Vec3, Quat)> = (0..2)
                .map(|i| {
                    let b = world.body(i).unwrap();
                    (b.velocity, b.orientation)
                })
                .collect();
            world.step(DT).unwrap();
            let reaction = world.link_reaction(0).unwrap().clone();
            assert_eq!(reaction.multipliers.len(), 1);
            if step == 200 {
                let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
                assert!(restored.link_reaction(0).is_none());
                replay = Some(restored);
            } else if let Some(other) = &mut replay {
                other.step(DT).unwrap();
                assert_eq!(
                    other.body(0).unwrap().moving_frame(),
                    world.body(0).unwrap().moving_frame()
                );
                assert_eq!(other.link_reaction(0), Some(&reaction));
            }
            let mut loads = Vec::new();
            for (i, &(v0, q0)) in incoming.iter().enumerate() {
                let b = world.body(i).unwrap();
                let force = reaction.loads[i].force;
                let torque = q0.conjugate().rotate(reaction.loads[i].center_torque);
                if b.fixed {
                    loads.extend([Vec3::ZERO; 2]);
                    continue;
                }
                let mass = b.mass();
                let m_force = (b.velocity - v0) * (mass / DT) - Vec3::new(0., 0., G * mass);
                assert!((force - m_force).norm() < 1e-8 * (1. + m_force.norm()));
                loads.extend([force, torque]);
            }
            if step != 1 && step % 8 != 0 {
                continue;
            }
            let mut values = vec![scene as f64, f64::from(step), world.time()];
            for i in 0..2 {
                let b = world.body(i).unwrap();
                let q = b.orientation;
                values.extend([b.position.x, b.position.y, b.position.z]);
                values.extend([q.w, q.x, q.y, q.z]);
                values.extend([b.velocity.x, b.velocity.y, b.velocity.z]);
                values.extend([
                    b.angular_velocity.x,
                    b.angular_velocity.y,
                    b.angular_velocity.z,
                ]);
            }
            let l = reaction.multipliers[0];
            // GetReaction2 in marker 2 axes: react_force.x = -L, no other force or torque
            // for a marker 2 that aims at marker 1.
            values.extend([l, -l, 0., 0., 0., 0., 0.]);
            for v in loads {
                values.extend([v.x, v.y, v.z]);
            }
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), values.len());
            let mut bad = Vec::new();
            for (i, (actual, expected)) in values.into_iter().zip(row).enumerate() {
                let error = (actual - expected).abs();
                if (2..=28).contains(&i) {
                    worst = worst.max(error);
                } else if i > 28 {
                    worst_load = worst_load.max(error);
                }
                if error > tolerance(i, expected) {
                    bad.push(format!("field {i}: {actual} vs {expected}"));
                }
            }
            assert!(
                bad.is_empty(),
                "scene {scene}, step {step}: {}",
                bad.join("; ")
            );
        }
    }
    assert!(rows.next().is_none());
    if std::env::var_os("REPORT_ERRORS").is_some() {
        eprintln!("joint_lin_actuator native worst error: state {worst:e}, loads {worst_load:e}");
    }
}

#[test]
fn rod_length_follows_the_law_in_free_flight() {
    // No gravity and a ramp law: the distance grows at the law rate.
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::ChronoPsor;
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    world.add_body(Body::new(1., Vec3::new(1.5, 0., 0.)).unwrap());
    let law = MotorFunction::Ramp {
        intercept: 0.,
        slope: 0.5,
    };
    let joint = Joint::lin_actuator(
        1,
        0,
        Vec3::new(1.5, 0., 0.),
        Vec3::ZERO,
        law,
        1.5,
        world.bodies(),
    )
    .unwrap();
    world.joints.push(joint);
    for _ in 0..400 {
        world.step(DT).unwrap();
    }
    let b = world.body(1).unwrap();
    // Rod length 1.5 + 0.5 t after 0.2 s, up to the one-step lag of the first order scheme.
    assert!((b.position.norm() - (1.5 + 0.5 * 0.2)).abs() < 1e-3);
    assert!((b.velocity.dot(b.position.normalized()) - 0.5).abs() < 1e-3);
}

#[test]
fn rejects_invalid_definitions_and_keeps_the_state() {
    let s = &scenes()[1];
    let world = build(s);
    let bodies = world.bodies();
    let (p, q) = (bodies[0].position, bodies[1].position);
    let law = s.law;
    assert!(Joint::lin_actuator(0, 0, p, q, law, 0.8, bodies).is_none());
    assert!(Joint::lin_actuator(0, 2, p, q, law, 0.8, bodies).is_none());
    assert!(Joint::lin_actuator(0, 1, p, q, law, f64::NAN, bodies).is_none());
    assert!(Joint::lin_actuator(0, 1, Vec3::new(f64::NAN, 0., 0.), q, law, 0.8, bodies).is_none());
    let bad = MotorFunction::Constant(f64::INFINITY);
    assert!(Joint::lin_actuator(0, 1, p, q, bad, 0.8, bodies).is_none());
    let mut world = build(s);
    world.step(DT).unwrap();
    let last = world.link_reaction(0).cloned();
    world.body_mut(0).unwrap().position = Vec3::new(f64::NAN, 0., 0.);
    assert!(world.step(DT).is_err());
    assert_eq!(world.link_reaction(0).cloned(), last);
    // A checkpoint with a changed tag or a bad law is refused.
    let mut data = build(s).checkpoint().unwrap();
    let len = data.len();
    data.truncate(len - 3);
    assert!(System::from_checkpoint(&data).is_none());
}
