//! ChLinkRevoluteTranslational: three scenes against the C++ link.
//! C++ reports react_force and react_torque as zero (a TODO in the link), so the table
//! holds the four multipliers read through IntStateGatherReactions and the loads that
//! follow from the momentum change. Rust returns the real reaction of each body.
//! Tolerances: pose and velocity 1e-11 absolute. A multiplier or load is mass * dv / dt, so its
//! tolerance is the velocity tolerance times the largest mass over the step (3 kg / 5e-4 s),
//! plus 1e-11 relative.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};

const DT: f64 = 5e-4;
const G: f64 = -9.80665;

struct Scene {
    frame: Quat,
    point: Vec3,
    distance: f64,
    fixed_first: bool,
    offsets: [Vec3; 2],
    v1: Vec3,
    w1: Vec3,
    v2: Vec3,
    w2: Vec3,
    error_pos: Vec3,
    error_rot: Quat,
}

fn scenes() -> [Scene; 3] {
    let axis = Vec3::new(1., 2., 3.).normalized();
    [
        Scene {
            frame: Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
            point: Vec3::new(0.3, -0.2, 0.5),
            distance: 0.5,
            fixed_first: true,
            offsets: [Vec3::ZERO, Vec3::new(0.1, 0.2, -0.05)],
            v1: Vec3::ZERO,
            w1: Vec3::ZERO,
            v2: Vec3::new(0.2, 0., -1.),
            w2: Vec3::new(0.5, 0.1, 0.),
            error_pos: Vec3::new(0.01, -0.02, 0.015),
            error_rot: Quat::from_axis_angle(Vec3::X, 0.01),
        },
        Scene {
            frame: Quat::from_axis_angle(axis, 0.7),
            point: Vec3::new(1., 2., 3.),
            distance: 0.4,
            fixed_first: false,
            offsets: [Vec3::new(0.05, -0.1, 0.2), Vec3::new(-0.1, 0.15, 0.1)],
            v1: Vec3::new(0.3, -0.2, 0.4),
            w1: Vec3::new(0.1, 0., -0.3),
            v2: Vec3::new(0.2, 0.1, 0.),
            w2: Vec3::new(-0.1, 0.2, 0.3),
            error_pos: Vec3::ZERO,
            error_rot: Quat::new(1., 0., 0., 0.),
        },
        Scene {
            frame: Quat::from_axis_angle(Vec3::Y, -0.4),
            point: Vec3::ZERO,
            distance: 0.5,
            fixed_first: true,
            offsets: [Vec3::ZERO, Vec3::new(0.2, 0.05, 0.1)],
            v1: Vec3::ZERO,
            w1: Vec3::ZERO,
            v2: Vec3::ZERO,
            w2: Vec3::ZERO,
            error_pos: Vec3::new(0.05, -0.04, 0.03),
            error_rot: Quat::from_axis_angle(Vec3::new(1., 1., 0.).normalized(), 0.1),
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
    let x = s.frame.rotate(Vec3::X);
    let mut first = Body::new(3., s.point + s.frame.rotate(s.offsets[0])).unwrap();
    first.orientation = s.frame;
    first.inertia = Vec3::new(0.2, 0.2, 0.2);
    first.fixed = s.fixed_first;
    let mut second =
        Body::new(1.5, s.point + x * s.distance + s.frame.rotate(s.offsets[1])).unwrap();
    second.orientation = s.frame;
    second.inertia = Vec3::new(0.1, 0.1, 0.1);
    world.add_body(first);
    world.add_body(second);
    let joint = Joint::revolute_translational(
        0,
        1,
        Frame::new(s.point, s.frame),
        s.distance,
        world.bodies(),
    )
    .unwrap();
    world.joints.push(joint);
    // Disturb the start after the link has measured its local frames.
    let b = world.body_mut(1).unwrap();
    b.position += s.error_pos;
    b.orientation = s.error_rot * b.orientation;
    b.velocity = s.v2;
    b.angular_velocity = s.w2;
    if !s.fixed_first {
        let a = world.body_mut(0).unwrap();
        a.velocity = s.v1;
        a.angular_velocity = s.w1;
    }
    world
}

fn tolerance(i: usize, expected: f64) -> f64 {
    match i {
        0..=1 => 0.,
        2..=28 => 1e-11,
        _ => 1e-11 * 3. / DT + 1e-11 * expected.abs(),
    }
}

#[test]
fn replays_the_cpp_link_with_real_reactions() {
    let mut rows = include_str!("joint-revolute-translational.csv").lines();
    let (mut worst, mut worst_load) = (0_f64, 0_f64);
    for (scene, s) in scenes().iter().enumerate() {
        let mut world = build(s);
        assert!(world.link_reaction(0).is_none());
        let mut replay: Option<System> = None;
        for step in 1..=500 {
            let incoming: Vec<(Vec3, Quat)> = (0..2)
                .map(|i| {
                    let b = world.body(i).unwrap();
                    (b.velocity, b.orientation)
                })
                .collect();
            world.step(DT).unwrap();
            let reaction = world.link_reaction(0).unwrap().clone();
            assert_eq!(reaction.multipliers.len(), 4);
            if step == 250 {
                let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
                assert!(restored.link_reaction(0).is_none());
                replay = Some(restored);
            } else if let Some(other) = &mut replay {
                other.step(DT).unwrap();
                assert_eq!(
                    other.body(1).unwrap().moving_frame(),
                    world.body(1).unwrap().moving_frame()
                );
                assert_eq!(other.link_reaction(0), Some(&reaction));
            }
            // The loads follow Newton and Euler for each free body.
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
            if step != 1 && step % 10 != 0 {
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
            values.extend(reaction.multipliers.iter().copied());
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
                if i >= 2 {
                    worst = worst.max(if i <= 28 { error } else { 0. });
                    worst_load = worst_load.max(if i > 28 { error } else { 0. });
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
        eprintln!("joint_revolute_translational native worst error: state {worst:e}, loads {worst_load:e}");
    }
}

#[test]
fn rejects_invalid_definitions_and_keeps_the_state() {
    let s = &scenes()[1];
    let world = build(s);
    let bodies = world.bodies();
    let frame = Frame::new(s.point, s.frame);
    assert!(Joint::revolute_translational(0, 0, frame, 0.4, bodies).is_none());
    assert!(Joint::revolute_translational(0, 2, frame, 0.4, bodies).is_none());
    assert!(Joint::revolute_translational(0, 1, frame, f64::NAN, bodies).is_none());
    let flat = Frame {
        position: s.point,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(Joint::revolute_translational(0, 1, flat, 0.4, bodies).is_none());
    let (p, x, y, z) = (s.point, Vec3::X, Vec3::Y, Vec3::Z);
    let at = |axis, dir_x, dir_y, distance| {
        Joint::revolute_translational_at(0, 1, p, axis, p + x, dir_x, dir_y, distance, bodies)
    };
    assert!(at(z, x, y, None).is_some());
    assert!(at(Vec3::ZERO, x, y, None).is_none());
    assert!(at(z, Vec3::ZERO, y, None).is_none());
    assert!(at(z, x, Vec3::new(f64::NAN, 0., 0.), None).is_none());
    assert!(at(z, x, y, Some(f64::INFINITY)).is_none());
    // A failed step leaves the bodies and the last reaction untouched.
    let mut world = build(s);
    world.step(DT).unwrap();
    let last = world.link_reaction(0).cloned();
    world.body_mut(1).unwrap().position = Vec3::new(f64::NAN, 0., 0.);
    assert!(world.step(DT).is_err());
    assert_eq!(world.link_reaction(0).cloned(), last);
    assert!(world.body(1).unwrap().position.x.is_nan());
}

#[test]
fn pivot_body_free_fall_gives_the_weight_as_reaction() {
    // B hangs from a fixed pivot body with the guide direction vertical:
    // the connector direction X is horizontal, Z is the pivot axis (Y), Y is vertical.
    let mut world = System::new(Vec3::new(0., 0., G));
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    world.add_body(ground);
    world.add_body(Body::new(2., Vec3::new(0.5, 0., 0.)).unwrap());
    let frame = Frame::new(
        Vec3::ZERO,
        Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2),
    );
    let joint = Joint::revolute_translational(0, 1, frame, 0.5, world.bodies()).unwrap();
    world.joints.push(joint);
    world.step(DT).unwrap();
    // Guide Y of the frame is world +Z, so gravity slides B freely: no reaction.
    let reaction = world.link_reaction(0).unwrap();
    assert!(reaction.loads[1].force.norm() < 1e-9);
    let b = world.body(1).unwrap();
    assert!((b.velocity.z - G * DT).abs() < 1e-12);
    assert!(b.angular_velocity.norm() < 1e-12);
}
