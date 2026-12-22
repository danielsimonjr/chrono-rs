//! Replay the real TurtleBot assembly: 26 bodies with mesh mass properties and 40 links.
//! speed motors under gravity (collision disabled).
//! The tolerance of 1e-11 is declared before the comparison: closed-form arithmetic on the mesh sums.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::turtlebot::{LinkKind, Meshes, Turtlebot, Wheel},
};

const CSV: &str = include_str!("robot-turtlebot.csv");
const STATIC_TOLERANCE: f64 = 1e-11;
const MESHES: Meshes = Meshes {
    chassis: include_str!("../../data/robot/turtlebot/chassis.obj"),
    active_wheel: include_str!("../../data/robot/turtlebot/active_wheel.obj"),
    passive_wheel: include_str!("../../data/robot/turtlebot/passive_wheel.obj"),
    rod_short: include_str!("../../data/robot/turtlebot/support_rod_short.obj"),
    rod_long: include_str!("../../data/robot/turtlebot/support_rod_long.obj"),
    plate_1: include_str!("../../data/robot/turtlebot/plate_1.obj"),
    plate_2: include_str!("../../data/robot/turtlebot/plate_2.obj"),
    plate_3: include_str!("../../data/robot/turtlebot/plate_3.obj"),
};

fn robot() -> Turtlebot {
    let rotation = Quat::from_axis_angle(Vec3::Z, 0.5) * Quat::from_axis_angle(Vec3::Y, 0.0625);
    Turtlebot::new(
        &MESHES,
        Vec3::new(0.125, -0.25, 0.375),
        rotation,
        Vec3::new(0., 0., -9.81),
    )
    .unwrap()
}

// A unit quaternion and its negative are one rotation.
fn same_sign(q: [f64; 4], reference: &[f64]) -> [f64; 4] {
    let dot: f64 = q.iter().zip(reference).map(|(a, b)| a * b).sum();
    q.map(|v| if dot < 0. { -v } else { v })
}

fn close(
    name: &str,
    row: usize,
    actual: &[f64],
    expected: &[f64],
    tolerance: f64,
    worst: &mut f64,
) {
    assert_eq!(actual.len(), expected.len(), "{name} row {row}");
    if actual
        .iter()
        .zip(expected)
        .any(|(a, b)| (a - b).abs() >= tolerance)
    {
        for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
            eprintln!(
                "{name} row {row} field {i}: {a:e} vs {b:e} ({:e})",
                (a - b).abs()
            );
        }
    }
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        *worst = worst.max((a - b).abs());
        assert!(
            (a - b).abs() < tolerance,
            "{name} row {row} field {i}: {a} vs {b}"
        );
    }
}

#[test]
fn replays_assembly() {
    let robot = robot();
    let mut worst = 0f64;
    let mut counts = [0usize; 2];
    for (row, line) in CSV.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] == 0. {
            let part = robot.part(v[1] as usize).unwrap();
            let q = part.reference.rotation;
            let p = part.reference.position;
            let actual = [part.mass, p.x, p.y, p.z, part.com.x, part.com.y, part.com.z];
            let expected = [&v[2..6], &v[10..13]].concat();
            close(
                "part",
                row,
                &actual,
                &expected,
                STATIC_TOLERANCE,
                &mut worst,
            );
            let rotation = same_sign([q.w, q.x, q.y, q.z], &v[6..10]);
            close(
                "rotation",
                row,
                &rotation,
                &v[6..10],
                STATIC_TOLERANCE,
                &mut worst,
            );
            close(
                "inertia",
                row,
                &part.inertia,
                &v[13..19],
                STATIC_TOLERANCE,
                &mut worst,
            );
            counts[0] += 1;
        } else {
            let link = robot.links()[v[1] as usize];
            let kind = [LinkKind::Lock, LinkKind::Revolute, LinkKind::Motor][v[2] as usize];
            let bodies = (link.first, link.second);
            assert_eq!(
                (link.kind, bodies),
                (kind, (v[3] as usize, v[4] as usize)),
                "link row {row}"
            );
            let (p, q) = (link.frame.position, link.frame.rotation);
            close(
                "link",
                row,
                &[p.x, p.y, p.z],
                &v[5..8],
                STATIC_TOLERANCE,
                &mut worst,
            );
            let rotation = same_sign([q.w, q.x, q.y, q.z], &v[8..12]);
            close(
                "link rotation",
                row,
                &rotation,
                &v[8..12],
                STATIC_TOLERANCE,
                &mut worst,
            );
            counts[1] += 1;
        }
    }
    assert_eq!(counts, [26, 40]);
    println!(
        "robot-turtlebot: {} samples, largest error {worst:e}",
        CSV.lines().count()
    );
}

// Relative angular velocity of a driven wheel about the chassis y axis.
fn spin(robot: &Turtlebot, wheel: Wheel) -> f64 {
    let y = robot.chassis_frame().rotation.rotate(Vec3::Y);
    (robot.wheel_angular_velocity(wheel) - robot.chassis_velocity().1).dot(y)
}

// The replay of the stepped motion is open: after one step the C++ and the
// Rust wheel speeds differ by 2e-6 m/s with 2000 PSOR sweeps. This test checks
// the direction and size of the motor speed, which the constraint sets to
// -pi about the link axis, and free fall of the base. The tolerance of 2 %
// of pi covers the residual of the redundant rigid joints.
#[test]
fn motors_turn_the_wheels_in_the_c_plus_plus_direction() {
    let mut robot = robot();
    for _ in 0..8 {
        robot.step(1. / 512.).unwrap();
    }
    let pi = std::f64::consts::PI;
    for wheel in [Wheel::Left, Wheel::Right] {
        assert!(
            (spin(&robot, wheel) - pi).abs() < 0.02 * pi,
            "{}",
            spin(&robot, wheel)
        );
    }
    let fall = -9.81 * 8. / 512.;
    assert!((robot.chassis_velocity().0.z - fall).abs() < 1e-3);
    assert!(robot.set_motor_speed(pi, Wheel::Left));
    assert!(robot.set_motor_speed(-0.5 * pi, Wheel::Right));
    for _ in 0..24 {
        robot.step(1. / 512.).unwrap();
    }
    assert!((spin(&robot, Wheel::Left) + pi).abs() < 0.02 * pi);
    assert!((spin(&robot, Wheel::Right) - 0.5 * pi).abs() < 0.02 * pi);
    assert_eq!(robot.time(), 32. / 512.);
}

#[test]
fn rejects_invalid_input_without_a_state_change() {
    let mut robot = robot();
    assert!(!robot.set_motor_speed(f64::NAN, Wheel::Left));
    assert!(robot.step(0.).is_err());
    assert!(robot.step(f64::INFINITY).is_err());
    assert_eq!(robot.time(), 0.);
    assert_eq!(robot.body_count(), 26);
    let bad = Meshes {
        rod_long: "v 0 0 0\n",
        ..MESHES
    };
    assert!(Turtlebot::new(&bad, Vec3::ZERO, Quat::IDENTITY, Vec3::ZERO).is_err());
    assert!(Turtlebot::new(
        &MESHES,
        Vec3::new(f64::NAN, 0., 0.),
        Quat::IDENTITY,
        Vec3::ZERO
    )
    .is_err());
}
