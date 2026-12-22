//! ChLinkLockClearance against the C++ link: a pin that falls from the center of a fixed hole, two free bodies that strike the
//! wall, and a pin that starts outside the wall with a tilted axis. The table holds the multipliers of the rows E1 and E2,
//! the normal force of the limit on X, and the loads that follow from the momentum change.
//! Tolerances: pose and velocity 1e-11 absolute. A multiplier or load is mass * dv / dt, so its tolerance is the velocity
//! tolerance times the largest mass over the step (2 kg / 5e-4 s), plus 1e-11 relative.
//!
//! Impact rows have a velocity tolerance of 1e-10, and the same formula then gives their load tolerance. An impact row is a row
//! with an active wall after a row with an inactive wall. The test finds these rows in the table and expects one per scene.
//! The reason: ChLinkLockClearance::UpdateTime stores the world position of the hole back into body 2 at every update, so
//! rounding builds up in the link (5.0e-14 m after 143 steps of scene 1). Rust stores the hole once. The impact step divides
//! the gap by dt, so the measured gap difference of 3.0e-14 m gives 3.0e-14 / 5e-4 = 6e-11 m/s. All other limits stay at 1e-11.
//! `impact_steps_follow_chrono_from_its_own_state` starts the impact steps from the C++ bodies and markers, with 1e-11.
use chrono_rs::{
    joints::{Joint, Solver},
    math::{Frame, Quat, Vec3},
    physics::{Body, Nsc, System},
    solver::ChronoPsor,
};
use std::f64::consts::FRAC_PI_2;

#[path = "common/link_replay.rs"]
mod link_replay;
use link_replay::{DT, G};

struct Scene {
    q: [Quat; 2],
    x2: Vec3,
    local: [Vec3; 2],
    pin: Quat,
    hole: Quat,
    offset: Vec3,
    clearance: f64,
    fixed_second: bool,
    velocity: [Vec3; 2],
    spin: [Vec3; 2],
}

fn scenes() -> [Scene; 3] {
    let about = |x: f64, y: f64, z: f64, angle| {
        Quat::from_axis_angle(Vec3::new(x, y, z).normalized(), angle)
    };
    let along_y = about(1., 0., 0., -FRAC_PI_2);
    let tilted = about(1., 2., 0., 0.6);
    [
        Scene {
            q: [about(0., 1., 0., 0.3), Quat::IDENTITY],
            x2: Vec3::new(0.2, -0.1, 0.3),
            local: [Vec3::new(0.05, 0.1, 0.12), Vec3::ZERO],
            pin: along_y,
            hole: along_y,
            offset: Vec3::ZERO,
            clearance: 0.05,
            fixed_second: true,
            velocity: [Vec3::new(0.15, 0.02, 0.), Vec3::ZERO],
            spin: [Vec3::Y * 1.5, Vec3::ZERO],
        },
        Scene {
            q: [about(0., 1., 0., 0.4), about(1., 1., 0., -0.3)],
            x2: Vec3::new(-0.5, 0.4, 1.),
            local: [Vec3::new(-0.08, 0.03, 0.12), Vec3::new(0.1, -0.05, 0.02)],
            pin: tilted,
            hole: tilted,
            offset: tilted.rotate(Vec3::new(0.03, -0.02, 0.01)),
            clearance: 0.1,
            fixed_second: false,
            velocity: [Vec3::new(0.6, 0.1, 0.), Vec3::new(-0.4, 0., 0.2)],
            spin: [Vec3::new(0.3, 0., -0.2), Vec3::new(0., 0.4, 0.1)],
        },
        Scene {
            q: [about(1., 0., 0., 0.2), Quat::IDENTITY],
            x2: Vec3::ZERO,
            local: [Vec3::new(0.02, -0.05, 0.03), Vec3::ZERO],
            pin: tilted * about(1., 0., 0., 3_f64.to_radians()),
            hole: tilted,
            offset: tilted.rotate(Vec3::new(0.09, 0.08, 0.)),
            clearance: 0.1,
            fixed_second: true,
            velocity: [Vec3::ZERO; 2],
            spin: [Vec3::Z * 0.5, Vec3::ZERO],
        },
    ]
}

fn frames(s: &Scene) -> [Frame; 2] {
    let hole = s.x2 + s.q[1].rotate(s.local[1]);
    [Frame::new(hole + s.offset, s.pin), Frame::new(hole, s.hole)]
}

fn build(s: &Scene) -> System {
    let mut world = System::new(Vec3::Z * G);
    assert!(world.set_nsc(Some(Nsc::default())));
    world.joint_solver = Solver::ChronoPsor;
    assert!(world.set_chrono_psor_settings(ChronoPsor {
        max_iterations: 300,
        tolerance: DT * 1e-4,
        ..Default::default()
    }));
    let [pin, hole] = frames(s);
    let mut first = Body::new(2., pin.position - s.q[0].rotate(s.local[0])).unwrap();
    first.inertia = Vec3::new(0.15, 0.15, 0.15);
    let mut second = Body::new(1., s.x2).unwrap();
    second.inertia = Vec3::new(0.08, 0.08, 0.08);
    second.fixed = s.fixed_second;
    for (i, body) in [&mut first, &mut second].into_iter().enumerate() {
        body.orientation = s.q[i];
        body.velocity = s.velocity[i];
        body.angular_velocity = s.spin[i];
    }
    world.add_body(first);
    world.add_body(second);
    let joint = Joint::clearance(0, 1, pin, hole, s.clearance, world.bodies()).unwrap();
    world.joints.push(joint);
    world
}

#[test]
fn replays_the_cpp_clearance_and_its_reactions() {
    let (table, _) = tables();
    let impacts = link_replay::replay_impacts(
        &link_replay::Spec {
            name: "joint_clearance",
            csv: table,
            steps: 800,
            restart: 400,
            stride: 8,
            multipliers: &[3],
            state_tolerance: 1e-11,
        },
        Some((31, 1e-10)),
        scenes().iter().map(build),
    );
    println!("impact rows per scene: {impacts:?}");
    assert_eq!(impacts, [1, 1, 1]);
}

/// The replay rows and the impact steps of the table.
fn tables() -> (&'static str, &'static str) {
    let csv = include_str!("joint-clearance.csv");
    csv.split_at(csv.find("\n3,").unwrap() + 1)
}

/// One step from the state that C++ has before the impact: both bodies, and the marker frames that the C++ link stores.
#[test]
fn impact_steps_follow_chrono_from_its_own_state() {
    let (mut worst, mut worst_wall) = (0_f64, 0_f64);
    let mut seen = [false; 3];
    for line in tables().1.lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 56);
        let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
        let q = |i: usize| Quat::new(row[i], row[i + 1], row[i + 2], row[i + 3]);
        let scene = &scenes()[row[2] as usize];
        seen[row[2] as usize] = true;
        let mut world = build(scene);
        for i in 0..2 {
            let body = world.body_mut(i).unwrap();
            let at = 3 + 13 * i;
            body.position = v(at);
            body.orientation = q(at + 3);
            body.velocity = v(at + 7);
            body.angular_velocity = v(at + 10);
        }
        let [pin, hole] = [29, 36].map(|i| Frame::new(v(i), q(i + 3)));
        world.joints[0] =
            Joint::clearance(0, 1, pin, hole, scene.clearance, world.bodies()).unwrap();
        world.step(DT).unwrap();
        for i in 0..2 {
            let body = world.body(i).unwrap();
            let at = 43 + 6 * i;
            for d in [body.velocity - v(at), body.angular_velocity - v(at + 3)] {
                worst = worst.max(d.x.abs()).max(d.y.abs()).max(d.z.abs());
            }
        }
        let wall = world.link_reaction(0).unwrap().multipliers[2];
        let error = (wall - row[55]).abs();
        worst_wall = worst_wall.max(error);
        assert!(
            error <= 1e-11 * 2. / DT + 1e-11 * row[55].abs(),
            "wall {wall} vs {}",
            row[55]
        );
    }
    println!("impact steps from the C++ state: velocity {worst:e}, wall force {worst_wall:e}");
    assert!(worst <= 1e-11, "{worst:e}");
    assert_eq!(seen, [true; 3]);
}

/// C++ takes world X as the Y axis of marker 2 when the pin starts at the hole center. With the hole along world X the marker
/// has no valid rotation after that. Here the wall holds the pin in every direction of the hole axis.
#[test]
fn a_centered_start_works_in_every_direction() {
    for axis in [Vec3::X, Vec3::Y, Vec3::new(1., -1., 0.5)] {
        let axis = axis.normalized();
        let rotation = Quat::from_axis_angle(Vec3::Z.cross(axis), Vec3::Z.dot(axis).acos());
        let mut world = System::new(axis.cross(Vec3::new(0.3, 0.5, 0.7)).normalized() * 9.81);
        world.add_body(Body::new(2., Vec3::ZERO).unwrap());
        let mut base = Body::new(1., Vec3::ZERO).unwrap();
        base.fixed = true;
        world.add_body(base);
        let frame = Frame::new(Vec3::ZERO, rotation);
        let joint = Joint::clearance(0, 1, frame, frame, 0.05, world.bodies()).unwrap();
        world.joints.push(joint);
        for _ in 0..1000 {
            world.step(DT).unwrap();
            let p = world.body(0).unwrap().position;
            assert!((p - axis * p.dot(axis)).norm() < 0.05 + 1e-3, "{axis:?}");
        }
        // The pin rests on the wall under its weight.
        let body = world.body(0).unwrap();
        assert!((body.position.norm() - 0.05).abs() < 1e-3, "{axis:?}");
        let force = world.link_reaction(0).unwrap().multipliers[2];
        assert!((force - 2. * 9.81).abs() < 0.5, "{axis:?} {force}");
    }
}

#[test]
fn rejects_invalid_definitions() {
    let s = &scenes()[1];
    let world = build(s);
    let bodies = world.bodies();
    let [pin, hole] = frames(s);
    let nan = Frame {
        position: Vec3::X * f64::NAN,
        ..pin
    };
    let flat = Frame {
        rotation: Quat::new(0., 0., 0., 0.),
        ..pin
    };
    assert!(Joint::clearance(0, 0, pin, hole, 0.1, bodies).is_none());
    assert!(Joint::clearance(0, 2, pin, hole, 0.1, bodies).is_none());
    for clearance in [0., -0.1, f64::NAN, f64::INFINITY] {
        assert!(Joint::clearance(0, 1, pin, hole, clearance, bodies).is_none());
    }
    for bad in [nan, flat] {
        assert!(Joint::clearance(0, 1, bad, hole, 0.1, bodies).is_none());
        assert!(Joint::clearance(0, 1, pin, bad, 0.1, bodies).is_none());
    }
}
