//! Replays `robot-robosimian-rig.csv` of the compiled `RoboSimian`: motor torques and wheel motion in flight, contacts of
//! every part with a floor, steps on a floor with smooth contacts, wheel angles over several turns, the direct-drive wheel
//! and the output lines.

use chrono_rs::{
    math::{Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::Material,
    robot::{
        robosimian::{
            ActuationMode, CollisionFlags, DriverCallback, Limb, LocomotionMode, RoboSimian,
            MAX_NAME,
        },
        Phase, RobotActuation,
    },
};
use std::f64::consts::PI;

const CSV: &str = include_str!("robot-robosimian-rig.csv");
const SLED: &str = include_str!("../../data/robot/robosimian/obj/robosim_sled_coll.obj");
const STEP: f64 = 1e-3;

macro_rules! table {
    ($name:literal) => {
        include_str!(concat!("../../data/robot/robosimian/actuation/", $name))
    };
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] == kind)
        .collect()
}

fn about(axis: Vec3, angle: f64) -> Quat {
    Quat::from_axis_angle(axis, angle)
}

fn flying(mode: ActuationMode) -> RoboSimian {
    let rotation = about(Vec3::Z, 0.5) * about(Vec3::Y, 0.1);
    let mut robot = RoboSimian::new(Vec3::new(0.5, -0.25, 1.5), rotation, true, mode).unwrap();
    robot.enable_collision(CollisionFlags::NONE);
    robot
}

fn driven() -> RoboSimian {
    let mut robot = flying(ActuationMode::Speed);
    let tables = LocomotionMode::Drive.tables();
    assert_eq!(tables[1], Some("driving_cycle.txt"));
    let mut driver = RobotActuation::new(
        32,
        Some(table!("driving_start.txt")),
        table!("driving_cycle.txt"),
        Some(table!("driving_stop.txt")),
        true,
    )
    .unwrap();
    assert!(driver.set_time_offsets(0.25, 0.05));
    robot.set_driver(driver).unwrap();
    robot
}

fn put(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

/// Appends `q` with the sign of the reference at the place of the output.
fn put_rotation(out: &mut Vec<f64>, q: Quat, reference: &[f64]) {
    let q = [q.w, q.x, q.y, q.z];
    let dot: f64 = q
        .iter()
        .zip(&reference[out.len()..])
        .map(|(a, b)| a * b)
        .sum();
    out.extend(q.map(|x| if dot < 0. { -x } else { x }));
}

/// Largest difference of the values `range` of a row, asserted below `bound`.
fn check(name: &str, row: &[f64], reference: &[f64], groups: &[(usize, f64)], worst: &mut [f64]) {
    assert_eq!(row.len(), reference.len());
    let mut group = 0;
    for (i, (a, b)) in row.iter().zip(reference).enumerate() {
        while group + 1 < groups.len() && i >= groups[group + 1].0 {
            group += 1;
        }
        let e = (a - b).abs();
        worst[group] = worst[group].max(e);
        assert!(e <= groups[group].1, "{name} value {i}: {a} vs {b}");
    }
}

#[test]
fn motor_torques_and_wheel_motion_match_the_compiled_flight() {
    let mut robot = driven();
    assert!(robot.set_output_directory("out", "flight"));
    assert_eq!(robot.output_paths()[3], "out/flight_limb3.dat");
    assert_eq!(robot.motor_torques(Limb::FrontRight), [0.; 8]);
    // The torques of the C++ with ChSolverSparseLU and with ChSolverBB differ by 4.0e-8 N m. The motions hold to
    // 1e-11 (robot_robosimian.rs); the wheel speeds are those over a step of 1 ms.
    let groups = [(0, 1e-7), (32, 1e-11), (44, 1e-9)];
    let (mut worst, mut lines, mut largest) = ([0.; 3], 0, 0f64);
    let texts: Vec<Vec<&str>> = CSV
        .lines()
        .filter(|l| l.starts_with("5,"))
        .map(|l| l.split(',').skip(1).collect())
        .collect();
    let expected = rows(0.);
    for v in &expected {
        robot.step(STEP).unwrap();
        let mut row: Vec<f64> = Limb::ALL
            .iter()
            .flat_map(|&l| robot.motor_torques(l))
            .collect();
        Limb::ALL
            .iter()
            .for_each(|&l| put(&mut row, robot.wheel_position(l)));
        Limb::ALL
            .iter()
            .for_each(|&l| put(&mut row, robot.wheel_angular_velocity(l)));
        // GetMotorTorque holds the moment of the pin force about the drift of the joint too
        // (ChLinkMateGeneric::IntStateScatterReactions), the last 32 values. The drive has none.
        for (torque, drift) in row.iter_mut().zip(&v[58..]) {
            largest = largest.max(drift.abs());
            *torque -= drift;
        }
        check("flight", &row, &v[2..58], &groups, &mut worst);
        let output = robot.output().unwrap();
        for text in texts.iter().filter(|t| t[0] == v[1].to_string()) {
            let line = &output[text[1].parse::<usize>().unwrap()];
            let words: Vec<_> = line.trim_end().split("  ").collect();
            assert_eq!(words.len(), 41);
            assert!(line.ends_with('\n'));
            for (k, (a, b)) in words.iter().zip(&text[2..]).enumerate() {
                let (x, y): (f64, f64) = (a.parse().unwrap(), b.parse().unwrap());
                // The eighth digit, and the drift of the joint in a torque.
                let limb = text[1].parse::<usize>().unwrap();
                let drift = match k {
                    17..25 => v[58 + 8 * limb + k - 17].abs(),
                    _ => 0.,
                };
                assert!(
                    (x - y).abs() <= 1.1e-7 * y.abs() + drift + 1e-10,
                    "word {k}: {a} vs {b}"
                );
                // Eight digits and an exponent of two, like the C++.
                assert_eq!(
                    a.len() - usize::from(x < 0. || a.starts_with('-')),
                    13,
                    "{a}"
                );
            }
            // The time and the motor functions print the same text.
            assert_eq!((words[0], &words[25..]), (text[2], &text[27..]));
            lines += 1;
        }
    }
    assert_eq!((expected.len(), lines), (60, 8));
    assert_eq!(
        robot.motor_torque(Limb::RearLeft, "joint3"),
        Some(robot.motor_torques(Limb::RearLeft)[2])
    );
    assert_eq!(robot.motor_torque(Limb::RearLeft, "joint9"), None);
    // The size of the drift that `motor_torques` documents.
    assert!(largest > 1e-6 && largest < 1e-5, "{largest}");
    println!(
        "robot-robosimian-rig flight: 60 samples, largest errors {worst:?}, drift {largest:e}"
    );
}

#[test]
fn contacts_of_every_part_match_the_compiled_shapes() {
    let (over, tilt) = (
        about(Vec3::X, PI),
        about(Vec3::X, 0.02) * about(Vec3::Y, 0.01),
    );
    let groups = [
        (CollisionFlags::WHEELS, -1.213),
        (CollisionFlags::LIMBS, -1.148),
        (CollisionFlags::SLED, -0.297),
        (CollisionFlags::CHASSIS, -0.118),
    ];
    let mut cases = Vec::new();
    for (flags, top) in groups {
        cases.extend([(over, flags, top), (over * tilt, flags, top)]);
    }
    cases.push((tilt, CollisionFlags::CHASSIS, -0.233));
    // Bullet works in single precision and iterates the distance of a cylinder to 1e-6 m. The C++ moves the vertices of
    // the sled hull inward along the normals of its faces and drops nearly parallel ones in face order: the lowest point
    // of the tilted sled lies between -0.0899171 and -0.0898828 m when only the order of the mesh vertices changes.
    let expected = rows(1.);
    let mut worst = [0f64; 2];
    for (variant, (rotation, flags, top)) in cases.into_iter().enumerate() {
        let mut robot = RoboSimian::new(Vec3::ZERO, rotation, true, ActuationMode::Speed).unwrap();
        assert!(robot.set_sled_mesh(SLED));
        robot.enable_collision(flags);
        assert_eq!(robot.contacts(), Some(vec![]));
        assert!(robot.add_floor(
            top,
            Material {
                friction: Some(0.8),
                ..Material::default()
            }
        ));
        let pairs = robot.contacts().unwrap();
        let rows: Vec<_> = expected.iter().filter(|v| v[1] == variant as f64).collect();
        let names = robot.report_contacts().unwrap();
        for v in &rows {
            let pair = pairs
                .iter()
                .find(|p| (p.first as f64, p.second as f64) == (v[2], v[3]))
                .unwrap_or_else(|| panic!("variant {variant}: no contact {v:?}"));
            let e = (pair.distance - v[5]).abs();
            let sled = flags == CollisionFlags::SLED;
            worst[usize::from(sled)] = worst[usize::from(sled)].max(e);
            assert!(
                e <= if sled { 3.5e-5 } else { 2e-6 },
                "{variant} {v:?} {pair:?}"
            );
            let named = names
                .iter()
                .any(|n| n.contains(&robot.part_names()[pair.first]));
            assert_eq!(named, v[5] < 0., "{variant} {v:?}");
        }
        assert_eq!(pairs.len(), rows.len(), "{variant}");
        assert!(names.iter().all(|n| n.contains(&"other".to_string())));
    }
    println!(
        "robot-robosimian-rig contacts: {} pairs, largest errors {worst:?}",
        expected.len()
    );
}

/// Steps the robot of `kind` on its wheels on a floor. `bounds` holds for positions and
/// rotations, velocities, and forces.
fn drop_on_wheels(mut robot: RoboSimian, kind: f64, bounds: [f64; 3]) -> [f64; 3] {
    let mut worst = [0f64; 3];
    let expected = rows(kind);
    for v in &expected {
        robot.step(STEP).unwrap();
        let chassis = &robot.system().bodies()[0];
        let mut row = Vec::new();
        put(&mut row, chassis.collision_frame().position);
        put_rotation(&mut row, chassis.collision_frame().rotation, &v[2..]);
        put(&mut row, chassis.velocity);
        put(&mut row, chassis.angular_velocity);
        for limb in Limb::ALL {
            put(&mut row, robot.wheel_position(limb));
            let load = robot.system().contact_load(robot.wheel_body(limb));
            put(&mut row, load.map_or(Vec3::ZERO, |l| l.force));
        }
        assert_eq!(row.len(), v.len() - 2);
        for (i, (a, b)) in row.iter().zip(&v[2..]).enumerate() {
            let group = match i {
                0..7 => 0,
                7..13 => 1,
                _ if (i - 13) % 6 < 3 => 0,
                _ => 2,
            };
            let e = (a - b).abs();
            worst[group] = worst[group].max(e);
            assert!(e <= bounds[group], "step {} value {i}: {a} vs {b}", v[1]);
        }
    }
    assert_eq!(expected.len(), 10);
    worst
}

fn on_wheels() -> RoboSimian {
    let rotation = about(Vec3::X, PI) * (about(Vec3::X, 0.02) * about(Vec3::Y, 0.01));
    let mut robot = RoboSimian::new(Vec3::ZERO, rotation, true, ActuationMode::Speed).unwrap();
    assert!(robot.set_sled_mesh(SLED));
    robot
}

fn ground(friction: f32) -> Material {
    Material {
        friction: Some(friction.into()),
        restitution: Some(0.),
        ..Material::default()
    }
}

#[test]
fn smooth_contacts_match_the_compiled_steps() {
    let mut robot = on_wheels();
    assert!(robot.use_smooth_contacts() && robot.add_floor(-1.218, ground(0.6)));
    // The contact method and the sled hull are set before the only floor.
    assert!(!robot.use_smooth_contacts() && !robot.set_sled_mesh(SLED));
    assert!(!robot.add_floor(-1.3, ground(0.6)));
    // A contact point of 6e-8 m times the contact stiffness of 3e5 N/m is 0.02 N, 1.3e-5 m/s of a wheel in a step.
    let worst = drop_on_wheels(robot, 2., [1e-7, 1e-4, 0.1]);
    println!("robot-robosimian-rig smooth: 10 samples, largest errors {worst:?}");
}

#[test]
fn non_smooth_contacts_match_the_compiled_steps() {
    let mut robot = on_wheels();
    assert!(robot.set_friction_coefficients(0.5, 0.25) && robot.add_floor(-1.218, ground(0.1)));
    let friction = |i: usize| robot.system().bodies()[i].material.friction.unwrap();
    // Sled and wheels keep their own coefficients, the chassis takes the smaller one of the pair.
    assert_eq!([1, 11].map(friction), [0.5, 0.25]);
    assert_eq!(friction(0), f64::from(0.1f32));
    // The coefficients set after the floor keep its friction for the chassis and the links.
    let mut late = on_wheels();
    assert!(late.add_floor(-1.218, ground(0.1)) && late.set_friction_coefficients(0.5, 0.25));
    for (i, body) in robot.system().bodies().iter().enumerate() {
        assert_eq!(
            late.system().bodies()[i].material.friction,
            body.material.friction
        );
    }
    assert!(robot.set_solver_iterations(4096));
    let mut first = robot.clone();
    first.step(STEP).unwrap();
    let force = first.system().contact_load(21).unwrap().force;
    let ratio = force.x.hypot(force.y) / force.z;
    assert!((0.249..0.2501).contains(&ratio), "{ratio}");
    // BB converges slowly with friction. The C++ with 4096 iterations, the largest number here, leaves the reference
    // with 20000 iterations by 7.49e-5 m, 1.26e-2 m/s and 1410 N; the same 20000 iterations with the floor
    // 1.3e-7 m higher by 5.5e-6 m, 5.4e-4 m/s and 78 N.
    let worst = drop_on_wheels(robot, 6., [7.49e-5, 1.26e-2, 1410.]);
    println!("robot-robosimian-rig rigid: 10 samples, largest errors {worst:?}");
}

// The motor of wheel FR follows `setpoint(step, time)`; the rows of `kind` hold the compiled wheel.
fn turn_the_wheel(kind: f64, setpoint: impl Fn(usize, f64) -> f64) -> (Vec<f64>, [f64; 3]) {
    let mut robot = flying(ActuationMode::Angle);
    let groups = [(0, 1e-11), (3, 1e-10), (7, 1e-10)];
    let mut worst = [0.; 3];
    let mut angles = Vec::new();
    for (step, v) in rows(kind).iter().enumerate() {
        let time = robot.time();
        robot
            .activate(Limb::FrontRight, 7, time, setpoint(step, time))
            .unwrap();
        robot.step(STEP).unwrap();
        let wheel = robot.wheel_body(Limb::FrontRight);
        let mut row = Vec::new();
        put(
            &mut row,
            robot.system().bodies()[0].collision_frame().position,
        );
        put_rotation(
            &mut row,
            robot.system().bodies()[wheel].collision_frame().rotation,
            &v[2..],
        );
        row.push(robot.motor_angles(Limb::FrontRight)[7]);
        check("turns", &row, &v[2..], &groups, &mut worst);
        angles.push(v[9]);
    }
    (angles, worst)
}

#[test]
fn wheel_angle_over_several_turns_matches_the_compiled_motor() {
    for (kind, rate) in [(3., 100.), (7., -100.)] {
        let (angles, worst) = turn_the_wheel(kind, |_, time| rate * time);
        assert_eq!(angles.len(), 90);
        assert!(-angles[89] * rate.signum() > 8.8);
        println!("robot-robosimian-rig {rate} rad/s: 90 samples, largest errors {worst:?}");
    }
}

// A setpoint that jumps by more than pi in one step turns the wheel the short way, as compiled: the
// angle then differs from the setpoint by whole turns.
#[test]
fn a_jump_of_the_wheel_angle_matches_the_compiled_motor() {
    const VALUES: [f64; 8] = [0., 2.8, 0., -2.8, 1.2, -2.8, 1.5, 5.];
    let (angles, worst) = turn_the_wheel(8., |step, _| VALUES[step / 5]);
    assert_eq!(angles.len(), 40);
    let turns = [0, 0, 0, 0, 1, 0, 1, 2];
    for (i, (value, turns)) in VALUES.iter().zip(turns).enumerate() {
        let angle = f64::from(turns) * std::f64::consts::TAU - value;
        assert!((angles[5 * i + 4] - angle).abs() < 1e-12);
    }
    println!("robot-robosimian-rig jumps: 40 samples, largest errors {worst:?}");
}

// The C++ gives pi/2 to four digits.
#[allow(clippy::approx_constant)]
#[test]
fn direct_drive_wheel_matches_the_compiled_part() {
    let mut robot = flying(ActuationMode::Speed);
    let (at, rpy) = (
        Vec3::new(-0.42943, -0.19252, 0.0638),
        Vec3::new(0., 1.5708, -1.5708),
    );
    assert!(robot
        .add_direct_drive_wheel("dd", Vec3::new(f64::NAN, 0., 0.), rpy)
        .is_err());
    assert_eq!(robot.system().bodies().len(), 42);
    let wheel = robot.add_direct_drive_wheel("dd", at, rpy).unwrap();
    assert_eq!(
        (robot.name(wheel), robot.part_names()[wheel].as_str()),
        (Some("dd"), "dd_body")
    );
    robot.enable_collision(CollisionFlags::NONE);
    robot.set_chassis_angular_velocity(Vec3::X);
    let groups = [(0, 0.), (1, 1e-11), (8, 1e-9)];
    let mut worst = [0.; 3];
    let expected = rows(4.);
    for v in &expected {
        robot.step(STEP).unwrap();
        let body = &robot.system().bodies()[wheel];
        let mut row = vec![body.mass()];
        put(&mut row, body.collision_frame().position);
        put_rotation(&mut row, body.collision_frame().rotation, &v[2..]);
        put(&mut row, body.velocity);
        put(&mut row, body.angular_velocity);
        check("direct drive", &row, &v[2..], &groups, &mut worst);
    }
    assert_eq!(expected.len(), 20);
    println!("robot-robosimian-rig direct drive: 20 samples, largest errors {worst:?}");
}

#[test]
fn names_modes_phases_and_rejections() {
    let names = LocomotionMode::ALL.map(LocomotionMode::as_str);
    assert_eq!(names, ["Walk", "Scull", "Inchworm", "Drive"]);
    assert_eq!(LocomotionMode::default(), LocomotionMode::Drive);
    assert_eq!(
        LocomotionMode::Walk.tables(),
        [None, Some("walking_cycle.txt"), None]
    );
    assert_eq!(
        LocomotionMode::Scull.tables()[1],
        Some("sculling_cycle2.txt")
    );
    assert_eq!(
        LocomotionMode::Inchworm.tables()[2],
        Some("inchworming_stop.txt")
    );

    let mut robot = driven();
    assert_eq!(
        (robot.name(0), robot.name(1), robot.name(2)),
        (Some("chassis"), Some("sled"), Some("limb1_link1"))
    );
    assert!(
        robot.set_name(2, "first")
            && !robot.set_name(42, "x")
            && !robot.set_name(2, &"x".repeat(MAX_NAME + 1))
    );
    assert_eq!(
        (robot.name(2), robot.part_names()[2].as_str()),
        (Some("first"), "limb1_link1_body")
    );
    assert!(!robot.set_visualization_type(42, VisualizationType::None));
    assert_eq!(Limb::ALL.map(|l| robot.limb_first_body(l)), [2, 12, 22, 32]);
    let before = format!("{robot:?}");
    assert!(!robot.set_sled_mesh("v 0 0 0") && !robot.add_floor(f64::NAN, Material::default()));
    assert!(!robot.add_floor(
        0.,
        Material {
            friction: Some(-1.),
            ..Material::default()
        }
    ));
    assert!(!robot.set_output_directory(&"x".repeat(MAX_NAME + 1), "results"));
    assert!(!robot.set_solver_iterations(0));
    assert_eq!(format!("{robot:?}"), before);

    // The callback records the start of the cycle phase from the changes that a step reports.
    let mut callback = DriverCallback::default();
    let mut changes = Vec::new();
    for _ in 0..330 {
        let (x, time) = (
            robot.system().bodies()[0].collision_frame().position.x,
            robot.time(),
        );
        // Pose and Hold do not need a small step here: nothing is compared with the C++.
        robot.step(5e-3).unwrap();
        if let Some((old, new)) = robot.phase_change() {
            callback.on_phase_change(old, new, x, time);
            changes.push(new);
        }
        if new_cycle(&changes) {
            break;
        }
    }
    assert!(new_cycle(&changes), "{changes:?}");
    assert_eq!(robot.progress(), callback);
    assert!(callback.start_time > 0.3 && callback.duration(robot.time()) > 0.);
}

fn new_cycle(changes: &[Phase]) -> bool {
    changes.last() == Some(&Phase::Cycle)
}
