//! ChLinkLockTrajectory (scenes 0-2) and ChLinkLockPointSpline (scenes 3-5) on ChLineSegment
//! lines against the C++ links. The table holds the multipliers read through
//! IntStateGatherReactions and the loads that follow from the momentum change.
//! Tolerances: pose and velocity 1e-11 absolute. A multiplier or load is mass * dv / dt, so its
//! tolerance is the velocity tolerance times the largest mass over the step (2 kg / 5e-4 s),
//! plus 1e-11 relative.
use chrono_rs::{
    joints::{Joint, LineSegment, Solver},
    line_spline::Line,
    math::{Quat, Vec3},
    physics::{Body, Nsc, System},
    shaft::MotorFunction,
    solver::ChronoPsor,
};

#[path = "common/link_replay.rs"]
mod link_replay;
use link_replay::{DT, G};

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

#[test]
fn replays_the_cpp_lines_and_their_reactions() {
    // Trajectory rows are three, point-on-spline rows two.
    link_replay::replay(
        &link_replay::Spec {
            name: "joint_marker_lines",
            csv: include_str!("joint-marker-lines.csv"),
            steps: 300,
            restart: 150,
            stride: 6,
            multipliers: &[3, 3, 3, 2, 2, 2],
            state_tolerance: 1e-11,
        },
        scenes().iter().map(build),
    );
}

#[test]
fn nearest_point_and_tangent_of_a_segment() {
    let line = LineSegment {
        a: v(0., 0., 0.),
        b: v(2., 0., 0.),
    };
    // Interior, before the start and beyond the end.
    let at = |p: Vec3| line.nearest(p, 1e-6).unwrap().parameter;
    assert!((at(v(1., 0.3, 0.)) - 0.5).abs() < 1e-6);
    assert_eq!(at(v(-1., 0.3, 0.)), 0.);
    assert_eq!(at(v(5., 0.3, 0.)), 1.);
    assert!((line.finite_tangent(0.25).unwrap() - v(2., 0., 0.)).norm() < 1e-6);
    assert!((line.finite_tangent(0.75).unwrap() - v(2., 0., 0.)).norm() < 1e-6);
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
