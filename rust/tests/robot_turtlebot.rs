//! Replay the real TurtleBot assembly: 26 bodies with mesh mass properties and 40 links.
//! speed motors under gravity (collision disabled), and the contacts of the collision meshes with a floor.
//! The tolerance of 1e-11 is declared before the comparison: closed-form arithmetic on the mesh sums.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        contact::default_material,
        turtlebot::{CollisionFamily, LinkKind, Meshes, Turtlebot, Wheel},
    },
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
        } else if v[0] == 1. {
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
    println!("robot-turtlebot assembly: 66 samples, largest error {worst:e}");
}

// The C++ run uses ChSolverPSOR with 40000 sweeps. The rigid joints are
// redundant, so a PSOR iterate that has not converged depends on the row
// formulation: at 2000 sweeps the C++ itself moves by 5e-4 when the sweeps
// rise, and the Rust and C++ iterates differ by 3.4e-4 over 64 steps. The C++ at 20000
// sweeps is still 1.6e-8 from its limit; at 40000 it is within 4e-12 of the
// run at 80000. The Rust replay uses 20000 sweeps, which leave 2.3e-9 to its
// own limit at 80000 sweeps in the first step; that limit is within 2.2e-11
// of the C++. The tolerance covers the Rust residual at 20000 sweeps.
const STEP_TOLERANCE: f64 = 5e-9;

/// The values of a step row after its step number.
fn state(robot: &Turtlebot, reference: &[f64]) -> Vec<f64> {
    let mut actual = vec![robot.time()];
    for wheel in [Wheel::Left, Wheel::Right] {
        let (s, w) = (
            robot.wheel_speed(wheel),
            robot.wheel_angular_velocity(wheel),
        );
        actual.extend([s.x, s.y, s.z, w.x, w.y, w.z]);
    }
    let frame = robot.chassis_frame();
    let (p, q) = (frame.position, frame.rotation);
    actual.extend([p.x, p.y, p.z]);
    actual.extend(same_sign([q.w, q.x, q.y, q.z], reference));
    let (s, w) = robot.chassis_velocity();
    actual.extend([s.x, s.y, s.z, w.x, w.y, w.z]);
    actual
}

#[test]
fn replays_stepped_motion() {
    let mut robot = robot();
    assert!(robot.set_solver_sweeps(20000));
    // As the C++ run.
    for part in 0..26 {
        assert!(robot.enable_collision(part, false));
    }
    let mut worst = 0f64;
    let mut steps = 0;
    for (row, line) in CSV.lines().enumerate() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        if v[0] != 2. {
            continue;
        }
        if v[1] == 24. {
            let pi = std::f64::consts::PI;
            assert!(robot.set_motor_speed(-2.5 * pi, Wheel::Left));
            assert!(robot.set_motor_speed(0.75 * pi, Wheel::Right));
        }
        robot.step(1. / 512.).unwrap();
        let actual = state(&robot, &v[18..22]);
        close("step", row, &actual, &v[2..], STEP_TOLERANCE, &mut worst);
        steps += 1;
    }
    assert_eq!(steps, 64);
    println!("robot-turtlebot steps: {steps} samples, largest error {worst:e}");
}

#[test]
fn rejects_invalid_input_without_a_state_change() {
    let mut robot = robot();
    assert!(!robot.set_motor_speed(f64::NAN, Wheel::Left));
    assert!(!robot.set_solver_sweeps(0));
    assert!(!robot.set_solver_sweeps(100_001));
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

fn rows(kind: f64) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .filter(|v: &Vec<f64>| v[0] == kind)
        .collect()
}

// Translate and EnableCollision of every part.
#[test]
fn moves_and_disables_parts() {
    let mut robot = robot();
    let mut worst = 0.;
    let table = rows(3.);
    assert_eq!(table.len(), 26);
    for (row, v) in table.iter().enumerate() {
        let index = v[1] as usize;
        let n = index as f64;
        assert!(robot.translate(index, Vec3::new(0.5 + n / 8., -n / 16., 0.25)));
        let com = robot.part(index).unwrap().com;
        close(
            "translate",
            row,
            &[com.x, com.y, com.z],
            &v[2..5],
            STATIC_TOLERANCE,
            &mut worst,
        );
        for (state, flag) in [(false, v[5]), (true, v[6])] {
            assert!(robot.enable_collision(index, state));
            assert_eq!(f64::from(robot.collision_filter(index).unwrap().2), flag);
        }
    }
    println!("robot-turtlebot translate: 26 samples, largest error {worst:e}");
    let before: Vec<_> = (0..26).map(|i| robot.part(i)).collect();
    assert!(!robot.translate(26, Vec3::ZERO) && !robot.enable_collision(26, true));
    assert!(!robot.translate(3, Vec3::new(f64::NAN, 0., 0.)));
    assert!(robot.collision_filter(26).is_none() && CollisionFamily::of(26).is_none());
    assert_eq!(before, (0..26).map(|i| robot.part(i)).collect::<Vec<_>>());
}

fn landed() -> Turtlebot {
    let at = Vec3::new(0., 0., -0.0025);
    let mut robot = Turtlebot::new(&MESHES, at, Quat::IDENTITY, Vec3::new(0., 0., -9.81)).unwrap();
    assert!(!robot.add_floor(f64::NAN, default_material()));
    assert!(robot.contacts().unwrap().is_empty());
    assert!(robot.add_floor(0., default_material()));
    let bodies = robot.body_count();
    assert!(!robot.add_floor(0., default_material()), "one floor only");
    assert_eq!(robot.body_count(), bodies);
    robot
}

// The number of contacts of each body pair on the floor is equal. The distances come from the
// single-precision collision detection of Bullet, 1e-7 of the 20 m floor: 2e-6 m.
#[test]
fn contacts_of_the_meshes_with_a_floor() {
    let mut robot = landed();
    let pairs = robot.contacts().unwrap();
    let table = rows(4.);
    assert_eq!(pairs.len(), table.len());
    let mut worst = 0f64;
    for (pair, v) in pairs.iter().zip(&table) {
        assert_eq!(
            [pair.first, pair.second, pair.count].map(|i| i as f64),
            v[1..4]
        );
        worst = worst.max((pair.distance - v[4]).abs());
        assert!(worst < 2e-6, "{pair:?} vs {v:?}");
    }
    println!(
        "robot-turtlebot contacts: {} pairs, largest error {worst:e}",
        table.len()
    );
    // A disabled part makes no contact.
    assert!(robot.enable_collision(0, false));
    let rest = robot.contacts().unwrap();
    assert_eq!(rest, pairs[1..]);
}

/// Distances of two step rows: chassis position, chassis velocity and chassis angular velocity.
fn distances(a: &[f64], b: &[f64]) -> [f64; 3] {
    [13, 20, 23].map(|at| {
        let part = |v: &[f64]| Vec3::new(v[at], v[at + 1], v[at + 2]);
        (part(a) - part(b)).norm()
    })
}

// One step on the floor with contacts of the two driven wheels. The friction contacts converge slowly in the PSOR
// solver: the C++ results of 2000 and of 80000 sweeps differ. The Rust result of 20000 sweeps must be closer to the
// C++ result of 80000 sweeps than the C++ result of 2000 sweeps is.
#[test]
fn step_with_wheel_contacts() {
    let mut robot = landed();
    for part in (0..26).filter(|i| ![4, 6].contains(i)) {
        assert!(robot.enable_collision(part, false));
    }
    assert!(robot.set_solver_sweeps(20000));
    robot.step(1. / 512.).unwrap();
    let table = rows(5.);
    let [coarse, fine] = [&table[0][2..], &table[1][2..]];
    let actual = state(&robot, &fine[16..20]);
    assert_eq!(actual[0], fine[0]);
    let errors = distances(&actual, fine);
    let bounds = distances(coarse, fine);
    println!("robot-turtlebot wheel contacts: 1 step, distances {errors:?} within {bounds:?}");
    assert!(errors.iter().zip(bounds).all(|(e, b)| *e < b));
    // The floor pushes the robot up, and the wheels turn it forward.
    assert!(robot.chassis_velocity().0.z > 0. && robot.chassis_velocity().0.x > 0.);
}
