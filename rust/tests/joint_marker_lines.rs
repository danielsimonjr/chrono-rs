//! ChLinkLockTrajectory (scenes 0-2) and ChLinkLockPointSpline (scenes 3-5) on ChLineSegment
//! lines against the C++ links. The table holds the multipliers read through
//! IntStateGatherReactions and the loads that follow from the momentum change.
//! Tolerances: pose and velocity 1e-11 absolute. A multiplier or load is mass * dv / dt, so its
//! tolerance is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s),
//! plus 1e-11 relative.
use chrono_rs::{
    joints::{Joint, LineSegment, Solver},
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::MotorFunction,
    solver::ChronoPsor,
};

const DT: f64 = 5e-4;
const G: f64 = -9.80665;

struct Scene {
    spline: bool,
    law: MotorFunction,
    modulo: bool,
    line: LineSegment,
    s0: f64,
    q: [Quat; 2],
    x2: Vec3,
    local1: Vec3,
    point: Vec3,
    error: Vec3,
    fixed_second: bool,
    velocity: [Vec3; 2],
    spin: [Vec3; 2],
    tolerance: f64,
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn about(x: f64, y: f64, z: f64, angle: f64) -> Quat {
    Quat::from_axis_angle(v(x, y, z).normalized(), angle)
}

fn scenes() -> [Scene; 6] {
    let id = Quat::new(1., 0., 0., 0.);
    let line = |a: Vec3, b: Vec3| LineSegment { a, b };
    let none = MotorFunction::Constant(0.);
    [
        Scene {
            spline: false,
            law: MotorFunction::Ramp {
                intercept: 0.1,
                slope: 0.8,
            },
            modulo: false,
            line: line(v(0.1, 0.2, 0.3), v(1.1, 0.4, -0.2)),
            s0: 0.1,
            q: [about(0., 1., 0., 0.5), about(1., 2., 3., 0.7)],
            x2: v(0.3, -0.2, 0.5),
            local1: v(0.05, -0.02, 0.1),
            point: Vec3::ZERO,
            error: v(0.002, -0.001, 0.0015),
            fixed_second: true,
            velocity: [v(0.1, 0., 0.05), Vec3::ZERO],
            spin: [v(0.2, 0., 0.1), Vec3::ZERO],
            tolerance: 0.,
        },
        Scene {
            spline: false,
            law: MotorFunction::Sine {
                amplitude: 0.4,
                frequency_hz: 1.5,
                phase: 0.2,
                shift: 0.5,
            },
            modulo: false,
            line: line(Vec3::ZERO, v(0.6, 0.6, 0.3)),
            s0: 0.4 * 0.2_f64.sin() + 0.5,
            q: [id, about(1., 0., 0., -0.4)],
            x2: v(-0.2, 0.1, 0.8),
            local1: v(0., 0.1, 0.),
            point: Vec3::ZERO,
            error: Vec3::ZERO,
            fixed_second: false,
            velocity: [Vec3::ZERO; 2],
            spin: [Vec3::ZERO, v(0.1, 0.2, 0.)],
            tolerance: 0.,
        },
        Scene {
            spline: false,
            law: MotorFunction::Ramp {
                intercept: 0.9,
                slope: 2.,
            },
            modulo: true,
            line: line(Vec3::ZERO, v(0.5, 0., 0.5)),
            s0: 0.9,
            q: [id, about(0., 0., 1., 0.3)],
            x2: Vec3::ZERO,
            local1: v(0., 0., 0.05),
            point: Vec3::ZERO,
            error: Vec3::ZERO,
            fixed_second: true,
            velocity: [Vec3::ZERO; 2],
            spin: [Vec3::ZERO; 2],
            tolerance: 0.,
        },
        Scene {
            spline: true,
            law: none,
            modulo: false,
            line: line(v(-0.5, 0., 0.), v(0.5, 0., 0.)),
            s0: 0.,
            q: [about(0., 0., 1., 0.4), about(0., 1., 0., -0.35)],
            x2: Vec3::ZERO,
            local1: v(0.03, 0.02, -0.01),
            point: v(0.1, 0.01, -0.02),
            error: Vec3::ZERO,
            fixed_second: true,
            velocity: [v(0.2, 0., 0.1), Vec3::ZERO],
            spin: [Vec3::ZERO; 2],
            tolerance: 1e-6,
        },
        Scene {
            spline: true,
            law: none,
            modulo: false,
            line: line(v(-1., 0.5, 0.), v(1., 0.5, 0.4)),
            s0: 0.,
            q: [about(1., 0., 0., -0.3), about(1., 1., 0., 0.3)],
            x2: v(0.2, -0.1, 0.3),
            local1: v(-0.02, 0.04, 0.03),
            point: v(0.2, 0.55, 0.1),
            error: Vec3::ZERO,
            fixed_second: false,
            velocity: [v(0., 0.1, 0.), v(0.05, 0., 0.)],
            spin: [v(0.1, 0.2, 0.3), v(0., 0.1, 0.)],
            tolerance: 1e-6,
        },
        Scene {
            spline: true,
            law: none,
            modulo: false,
            line: line(v(-0.5, 0., 0.), v(0.5, 0., 0.)),
            s0: 0.,
            q: [id, id],
            x2: Vec3::ZERO,
            local1: Vec3::ZERO,
            point: v(0.7, 0.02, 0.),
            error: Vec3::ZERO,
            fixed_second: true,
            velocity: [Vec3::ZERO; 2],
            spin: [Vec3::ZERO; 2],
            tolerance: 1e-3,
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
    let p_world = if s.spline {
        s.x2 + s.q[1].rotate(s.point)
    } else {
        s.x2 + s.q[1].rotate(s.line.evaluate(s.s0))
    };
    let mut first = Body::new(2., p_world - s.q[0].rotate(s.local1)).unwrap();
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
    let joint = if s.spline {
        Joint::point_spline(0, 1, p_world, s.line, s.tolerance, world.bodies())
    } else {
        Joint::trajectory(0, 1, s.local1, s.line, s.law, s.modulo, world.bodies())
    }
    .unwrap();
    world.joints.push(joint);
    world.body_mut(0).unwrap().position += s.error;
    world
}

fn tolerance(i: usize, expected: f64) -> f64 {
    if i <= 1 {
        0.
    } else if i <= 28 {
        1e-11
    } else {
        1e-11 * 2. / DT + 1e-11 * expected.abs()
    }
}

#[test]
fn replays_the_cpp_lines_and_their_reactions() {
    let mut rows = include_str!("joint-marker-lines.csv").lines();
    let (mut worst, mut worst_load) = (0_f64, 0_f64);
    for (scene, s) in scenes().iter().enumerate() {
        let count = if s.spline { 2 } else { 3 };
        let mut world = build(s);
        assert!(world.link_reaction(0).is_none());
        let mut replay: Option<System> = None;
        for step in 1..=300 {
            let incoming: Vec<(Vec3, Quat)> = (0..2)
                .map(|i| {
                    let b = world.body(i).unwrap();
                    (b.velocity, b.orientation)
                })
                .collect();
            world.step(DT).unwrap();
            let reaction = world.link_reaction(0).unwrap().clone();
            assert_eq!(reaction.multipliers.len(), count);
            if step == 150 {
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
            if step != 1 && step % 6 != 0 {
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
            for l in loads {
                values.extend([l.x, l.y, l.z]);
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
        eprintln!("joint_marker_lines native worst error: state {worst:e}, loads {worst_load:e}");
    }
}

#[test]
fn nearest_point_and_tangent_of_a_segment() {
    let line = LineSegment {
        a: v(0., 0., 0.),
        b: v(2., 0., 0.),
    };
    // Interior, before the start and beyond the end.
    assert!((line.nearest(v(1., 0.3, 0.), 1e-6) - 0.5).abs() < 1e-6);
    assert_eq!(line.nearest(v(-1., 0.3, 0.), 1e-6), 0.);
    assert_eq!(line.nearest(v(5., 0.3, 0.), 1e-6), 1.);
    assert!((line.tangent(0.25) - v(2., 0., 0.)).norm() < 1e-6);
    assert!((line.tangent(0.75) - v(2., 0., 0.)).norm() < 1e-6);
    // Unclamped evaluation extends the segment, as ChLineSegment does.
    assert!((line.evaluate(1.5) - v(3., 0., 0.)).norm() < 1e-15);
}

#[test]
fn rejects_invalid_definitions_and_keeps_the_state() {
    let all = scenes();
    let (s, p) = (&all[0], &all[3]);
    let world = build(s);
    let bodies = world.bodies();
    let (line, law) = (s.line, s.law);
    assert!(Joint::trajectory(0, 0, s.local1, line, law, false, bodies).is_none());
    assert!(Joint::trajectory(0, 2, s.local1, line, law, false, bodies).is_none());
    assert!(Joint::trajectory(0, 1, v(f64::NAN, 0., 0.), line, law, false, bodies).is_none());
    let bad_line = LineSegment {
        a: v(f64::INFINITY, 0., 0.),
        b: line.b,
    };
    assert!(Joint::trajectory(0, 1, s.local1, bad_line, law, false, bodies).is_none());
    let bad_law = MotorFunction::Constant(f64::NAN);
    assert!(Joint::trajectory(0, 1, s.local1, line, bad_law, false, bodies).is_none());
    assert!(Joint::point_spline(0, 1, Vec3::ZERO, p.line, -1., bodies).is_none());
    assert!(Joint::point_spline(0, 1, Vec3::ZERO, p.line, f64::NAN, bodies).is_none());
    assert!(Joint::point_spline(1, 1, Vec3::ZERO, p.line, 1e-6, bodies).is_none());
    // A failed step leaves the last reaction untouched.
    let mut world = build(p);
    world.step(DT).unwrap();
    let last = world.link_reaction(0).cloned();
    world.body_mut(0).unwrap().position = v(f64::NAN, 0., 0.);
    assert!(world.step(DT).is_err());
    assert_eq!(world.link_reaction(0).cloned(), last);
}
