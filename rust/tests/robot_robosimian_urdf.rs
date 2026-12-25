//! Replays robot-robosimian-urdf.csv, written by src/tests/rust/robot-robosimian-urdf.sh from the real RoboSimianURDF and
//! ChParserURDF: bodies, links and geometry after Construct, the motor functions, the motion to the start pose with its
//! checkpoint, the steps after LoadCheckpoint on a floor and the states of the wheel motors.

use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::Material,
    robot::{
        robosimian::{
            urdf::{RoboSimianFiles, RoboSimianUrdf, MAX_CHECKPOINT, MAX_MODEL},
            JointKind, Limb, LocomotionMode, RoboSimianError,
        },
        shapes::ShapeForm,
        Phase, RobotActuation,
    },
};

const DATA: &str = include_str!("robot-robosimian-urdf.csv");
const URDF: &str = include_str!("../../data/robot/robosimian/rs.urdf");
const SLED: &[u8] = include_bytes!("../../data/robot/robosimian/stl/robosim_sled_coll.stl");
const STEP: f64 = 1e-3;

macro_rules! actuation {
    ($name:literal) => {
        include_str!(concat!("../../data/robot/robosimian/actuation/", $name))
    };
}

fn rows(kind: f64) -> Vec<Vec<f64>> {
    DATA.lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] == kind)
        .collect()
}

fn driver() -> RobotActuation {
    let [start, cycle, stop] = [
        actuation!("driving_start.txt"),
        actuation!("driving_cycle.txt"),
        actuation!("driving_stop.txt"),
    ];
    RobotActuation::new(32, Some(start), cycle, Some(stop), true).unwrap()
}

fn files() -> RoboSimianFiles<'static> {
    RoboSimianFiles {
        urdf: URDF,
        sled: SLED,
        motor_names: actuation!("motor_names.txt"),
    }
}

/// The robot of the fixture: SetInitialPose((1, 2, 3)) has no effect in C++.
fn robot(quirks: bool) -> RoboSimianUrdf {
    let pose = Frame::new(Vec3::new(1., 2., 3.), Quat::IDENTITY);
    let mut robot = RoboSimianUrdf::new(files(), driver(), pose, quirks).unwrap();
    assert!(robot.set_durations(0.2, 0.05));
    robot
}

fn put(row: &mut Vec<f64>, v: Vec3) {
    row.extend([v.x, v.y, v.z]);
}

/// The rotation with the sign of the reference at the same place.
fn put_rotation(row: &mut Vec<f64>, q: Quat, reference: &[f64]) {
    let r = &reference[row.len()..];
    let dot = q.w * r[0] + q.x * r[1] + q.y * r[2] + q.z * r[3];
    let s = if dot < 0. { -1. } else { 1. };
    row.extend([s * q.w, s * q.x, s * q.y, s * q.z]);
}

fn compare(name: &str, row: &[f64], reference: &[f64], bound: f64, worst: &mut f64) {
    assert_eq!(row.len(), reference.len(), "{name}");
    for (i, (a, b)) in row.iter().zip(reference).enumerate() {
        let e = (a - b).abs();
        *worst = worst.max(e);
        assert!(e <= bound, "{name} value {i}: {a} vs {b}");
    }
}

#[test]
fn construct_matches_the_compiled_model() {
    let robot = robot(true);
    let inner = robot.robot();
    let expected = rows(0.);
    assert_eq!((expected.len(), inner.parts().len()), (43, 43));
    let mut worst = 0.;
    for (i, v) in expected.iter().enumerate() {
        let (part, body) = (&inner.parts()[i], &inner.system().bodies()[i]);
        let reference = &v[4..];
        let mut row = vec![part.mass];
        put(&mut row, part.com);
        put(&mut row, part.reference.position);
        put_rotation(&mut row, part.reference.rotation, reference);
        row.extend(part.inertia);
        compare("body", &row, reference, 1e-12, &mut worst);
        assert_eq!([body.fixed, body.collide].map(f64::from), v[2..4], "{i}");
    }
    let links = rows(1.);
    assert_eq!((links.len(), inner.joints().len()), (42, 42));
    for (joint, v) in inner.joints().iter().zip(&links) {
        let kind = match joint.kind {
            JointKind::Lock => 0,
            JointKind::SpeedMotor => 2,
            JointKind::AngleMotor => 3,
            JointKind::Revolute => 1,
        };
        assert_eq!([kind, joint.first, joint.second].map(|x| x as f64), v[2..5]);
        let mut row = Vec::new();
        put(&mut row, joint.frame.position);
        put_rotation(&mut row, joint.frame.rotation, &v[5..]);
        compare("link", &row, &v[5..], 1e-12, &mut worst);
    }
    println!("robot-robosimian-urdf model: 85 samples, largest error {worst:e}");
}

#[test]
fn geometry_matches_the_compiled_model() {
    let robot = robot(true);
    let inner = robot.robot();
    let v = &rows(2.)[0];
    let index = |name: &str| (0..43).find(|&i| inner.name(i) == Some(name)).unwrap() as f64;
    let mut row = vec![
        robot.wheel_radius(),
        index("base_link"),
        index("torso"),
        index("sled"),
    ];
    row.extend(Limb::ALL.map(|l| inner.wheel_body(l) as f64));
    let mesh = robot.sled_geometry();
    let extreme = |f: fn(f64, f64) -> f64| {
        mesh.iter()
            .copied()
            .reduce(|a, b| Vec3::new(f(a.x, b.x), f(a.y, b.y), f(a.z, b.z)))
    };
    put(&mut row, extreme(f64::min).unwrap());
    put(&mut row, extreme(f64::max).unwrap());
    row.push(mesh.len() as f64);
    let [(ShapeForm::Cylinder { radius, height }, frame)] = robot.wheel_geometry() else {
        panic!("one cylinder");
    };
    row.extend([*radius, *height]);
    put(&mut row, frame.position);
    put_rotation(&mut row, frame.rotation, &v[1..]);
    let mut worst = 0.;
    compare("geometry", &row, &v[1..], 1e-15, &mut worst);
    println!("robot-robosimian-urdf geometry: 1 sample, largest error {worst:e}");
}

#[test]
fn actuation_matches_the_compiled_motor_functions() {
    let mut robot = robot(true);
    let expected = rows(3.);
    assert_eq!(expected.len(), 10);
    let mut worst = 0.;
    for v in &expected {
        if v[1] == 9. {
            robot.set_locomotion_phase(Phase::Stop);
        }
        robot.update_actuation(v[1]).unwrap();
        let row = robot.robot().motor_functions().map(|f| f[0]);
        compare("function", &row, &v[2..], 1e-14, &mut worst);
    }
    // The last rows drive the wheels.
    assert!(expected[9][9].abs() > 0.3);
    println!("robot-robosimian-urdf actuation: 10 samples, largest error {worst:e}");
}

/// The checkpoint text of the compiled robot.
fn compiled_checkpoint() -> String {
    let head = &rows(5.)[0];
    let mut text = format!("SYSTEM\n{:e}\n{} {}\n", head[1], head[2], head[3]);
    // The C++ writes right-aligned columns.
    for v in rows(6.) {
        text += &format!("{:>23e}\n", v[3]);
    }
    text
}

fn states(text: &str) -> Vec<f64> {
    text.lines().skip(3).map(|l| l.parse().unwrap()).collect()
}

#[test]
fn the_start_pose_and_its_checkpoint_match_the_compiled_robot() {
    let mut robot = robot(true);
    let end = robot.simulate_to_start_pose(STEP).unwrap();
    let mut worst = [0.; 2];
    let expected = rows(4.);
    assert_eq!(expected.len(), 43);
    for (body, v) in robot.robot().system().bodies().iter().zip(&expected) {
        let mut row = Vec::new();
        put(&mut row, body.position);
        put_rotation(&mut row, body.collision_frame().rotation, &v[2..9]);
        compare("pose", &row, &v[2..9], 1e-13, &mut worst[0]);
        let mut row = Vec::new();
        put(&mut row, body.velocity);
        put(&mut row, body.angular_velocity);
        compare("rate", &row, &v[9..], 1e-11, &mut worst[1]);
    }
    println!("robot-robosimian-urdf start pose: 43 samples, largest errors {worst:?}");
    let head = &rows(5.)[0];
    let lines: Vec<&str> = end.checkpoint.lines().collect();
    assert_eq!(lines[0], "SYSTEM");
    assert_eq!(lines[1].parse::<f64>().unwrap(), head[1]);
    assert_eq!(lines[2], format!("{} {}", head[2], head[3]));
    // The reference holds the lowest wheel, wheel_bottom the first one; they differ by 4e-6 m.
    let bottom = |limb| robot.wheel_position(limb).z - robot.wheel_radius();
    assert_eq!(end.wheel_bottom, bottom(Limb::FrontRight));
    let lowest = Limb::ALL.map(bottom).into_iter().fold(1e9, f64::min);
    assert!((lowest - head[4]).abs() < 1e-12, "{lowest}");
    let expected = rows(6.);
    let states = states(&end.checkpoint);
    assert_eq!((expected.len(), states.len()), (554, 554));
    let mut worst = [0f64; 2];
    for (i, (value, v)) in states.iter().zip(&expected).enumerate() {
        // A quaternion and its negative are the same rotation.
        let group = v[1] as usize;
        let sign = if i < 294 && i % 7 > 2 {
            let q = i - i % 7 + 3;
            (0..4)
                .map(|k| states[q + k] * expected[q + k][3])
                .sum::<f64>()
                .signum()
        } else {
            1.
        };
        let e = (sign * value - v[3]).abs();
        worst[group] = worst[group].max(e);
        assert!(e <= [1e-13, 1e-11][group], "state {i}: {value} vs {}", v[3]);
    }
    println!("robot-robosimian-urdf checkpoint: 554 samples, largest errors {worst:?}");
    // The written text restores the same state.
    let mut again = self::robot(true);
    again.load_checkpoint(&end.checkpoint).unwrap();
    assert_eq!(self::states(&again.checkpoint().unwrap()).len(), 554);
    for (a, b) in again
        .robot()
        .system()
        .bodies()
        .iter()
        .zip(robot.robot().system().bodies())
    {
        assert!((a.position - b.position).norm() < 1e-15);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-15);
    }
    assert_eq!(again.robot().time(), robot.robot().time());
}

fn ground() -> Material {
    Material {
        friction: Some(0.8_f32.into()),
        restitution: Some(0.),
        ..Material::default()
    }
}

#[test]
fn steps_after_the_checkpoint_match_the_compiled_robot() {
    let mut robot = robot(true);
    robot.load_checkpoint(&compiled_checkpoint()).unwrap();
    robot.fix_torso(false);
    assert!(robot.add_floor(rows(5.)[0][4] + 1e-4, ground()));
    let expected = rows(7.);
    assert_eq!(expected.len(), 30);
    let (mut worst, mut late) = ([0.; 3], [0.; 3]);
    for v in &expected {
        robot.update_actuation(robot.robot().time()).unwrap();
        robot.step(STEP).unwrap();
        let inner = robot.robot();
        let torso = &inner.system().bodies()[1];
        let (mut pose, mut rate, mut force) = (Vec::new(), Vec::new(), Vec::new());
        put(&mut pose, torso.position);
        put_rotation(&mut pose, torso.collision_frame().rotation, &v[2..9]);
        put(&mut rate, torso.velocity);
        put(&mut rate, torso.angular_velocity);
        let (mut places, mut forces) = (v[2..9].to_vec(), Vec::new());
        for (i, limb) in Limb::ALL.into_iter().enumerate() {
            put(&mut pose, robot.wheel_position(limb));
            let load = inner.system().contact_load(inner.wheel_body(limb));
            put(&mut force, load.map_or(Vec3::ZERO, |l| l.force));
            places.extend(&v[15 + 6 * i..18 + 6 * i]);
            forces.extend(&v[18 + 6 * i..21 + 6 * i]);
        }
        if v[1] < 18. {
            compare("pose", &pose, &places, 1e-8, &mut worst[0]);
            compare("rate", &rate, &v[9..15], 1e-6, &mut worst[1]);
            compare("force", &force, &forces, 0.01, &mut worst[2]);
        } else {
            // The contact line of a wheel is 1.4e-6 m to 4e-6 m out of level, a few units of the
            // single-precision coordinates of Bullet. The step in which a wheel takes one more contact
            // point is then not the same: wheel 1 takes it in step 18, in C++ in step 21. Until then the
            // force of that wheel differs by the share of one point, at most half of it.
            // The C++ itself moves by more than these bounds when its floor slides sideways, which changes the
            // rounding only: 2.4e-4 m, 2.8e-2 m/s and 112 N in these steps (SHIFT of robot-robosimian-urdf.sh).
            compare("late pose", &pose, &places, 1e-4, &mut late[0]);
            compare("late rate", &rate, &v[9..15], 1e-2, &mut late[1]);
            compare("late force", &force, &forces, 100., &mut late[2]);
        }
    }
    println!("robot-robosimian-urdf floor: 18 samples, largest errors {worst:?}, 12 late samples {late:?}");
}

#[test]
fn wheel_motors_match_the_compiled_angles_and_states() {
    let mut robot = robot(true);
    robot.activate(Limb::FrontRight, 7, 0., -2.).unwrap();
    robot.activate(Limb::RearLeft, 7, 0., 1.).unwrap();
    for _ in 0..10 {
        robot.step(STEP).unwrap();
    }
    let v = &rows(8.)[0];
    let angles = Limb::ALL.map(|l| robot.robot().motor_angles(l)[7]);
    let mut worst = 0.;
    compare("angle", &angles, &v[1..5], 1e-12, &mut worst);
    let states = states(&robot.checkpoint().unwrap());
    compare("state", &states[550..], &v[5..], 1e-12, &mut worst);
    // A loaded state of 19 rad on a wheel at rest is three whole turns.
    let text = robot.checkpoint().unwrap();
    let (head, _) = text.trim_end().rsplit_once('\n').unwrap();
    robot.load_checkpoint(&format!("{head}\n19\n")).unwrap();
    let turned = robot.robot().motor_angles(Limb::FrontLeft)[7];
    assert!((turned - 6. * std::f64::consts::PI).abs() < 1e-12);
    println!("robot-robosimian-urdf wheels: 1 sample, largest error {worst:e}");
}

/// Without the compiled quirks the root takes the initial pose and the motors hold the loaded pose.
#[test]
fn the_default_robot_takes_its_pose_and_starts_without_a_jump() {
    let model = robot(false);
    let compiled = robot(true);
    let shift = Vec3::new(1., 2., 1.5);
    for (a, b) in model.robot().parts().iter().zip(compiled.robot().parts()) {
        assert!((a.com - b.com - shift).norm() < 1e-14);
    }
    let start = |quirks: bool| {
        let mut robot = robot(quirks);
        robot.load_checkpoint(&compiled_checkpoint()).unwrap();
        robot.fix_torso(false);
        robot.update_actuation(robot.robot().time()).unwrap();
        robot.step(STEP).unwrap();
        robot.robot().system().bodies()[1].velocity
    };
    // Free fall of 1 ms with motors at rest: -9.81e-3 m/s. The joints are at most 7.5e-6 rad short of the
    // actuation, 7.5e-3 rad/s in one step, and a limb has seven of them with arms below 1 m.
    let fall = start(false);
    assert!(
        (fall - Vec3::new(0., 0., -9.81e-3)).norm() < 7. * 7.5e-3,
        "{fall:?}"
    );
    assert!(start(true).z < -1.1);
    // The motors of the next update take the backward difference again.
    let mut robot = robot(false);
    robot.load_checkpoint(&compiled_checkpoint()).unwrap();
    let time = robot.robot().time();
    robot.update_actuation(time).unwrap();
    let before = robot.robot().motor_functions()[1];
    assert_eq!(before[1], 0.);
    robot.update_actuation(time + STEP).unwrap();
    let after = robot.robot().motor_functions()[1];
    assert!((after[1] - (after[0] - before[0]) / STEP).abs() < 1e-9 && after[1] != 0.);
}

fn picture(robot: &RoboSimianUrdf) -> String {
    let bodies = robot.robot().system().bodies();
    let functions = robot.robot().motor_functions();
    let states: Vec<_> = bodies
        .iter()
        .map(|b| (b.position, b.velocity, b.fixed))
        .collect();
    format!(
        "{states:?} {functions:?} {} {:?}",
        robot.robot().time(),
        robot.driver().phase()
    )
}

#[test]
fn rejections_leave_the_robot_unchanged() {
    let build = |files, pose| RoboSimianUrdf::new(files, driver(), pose, false).map(|_| ());
    let model = Err(RoboSimianError::Model);
    let at = Frame::IDENTITY;
    let nan = Frame {
        position: Vec3::new(f64::NAN, 0., 0.),
        ..at
    };
    assert_eq!(build(files(), nan), Err(RoboSimianError::Pose));
    let renamed = URDF.replace("limb2_joint3", "limb2_joint9");
    let heavy = URDF.replace(
        r#"name="sled_joint" type="fixed""#,
        r#"name="sled_joint" type="prismatic""#,
    );
    let long = format!("{URDF}{}", " ".repeat(MAX_MODEL + 1 - URDF.len()));
    assert!(renamed != URDF && heavy != URDF);
    for urdf in [
        "",
        "<robot name='r'><link name='a'/></robot>",
        &renamed,
        &heavy,
        &long,
    ] {
        assert_eq!(build(RoboSimianFiles { urdf, ..files() }, at), model);
    }
    // The largest text passes.
    let urdf = &long[..MAX_MODEL];
    assert_eq!(build(RoboSimianFiles { urdf, ..files() }, at), Ok(()));
    let flat = &SLED[..84];
    let large = vec![0; MAX_MODEL + 1];
    for sled in [&[][..], flat, &large] {
        assert_eq!(build(RoboSimianFiles { sled, ..files() }, at), model);
    }
    let names = actuation!("motor_names.txt");
    let twice = names.replace("limb4_joint8", "limb4_joint7");
    let weld = names.replace("limb4_joint8", "limb4_ft_joint");
    for motor_names in ["", "limb1_joint1", &twice, &weld, "é", "limbé"] {
        assert_eq!(
            build(
                RoboSimianFiles {
                    motor_names,
                    ..files()
                },
                at
            ),
            model
        );
    }
    let small = RobotActuation::new(2, None, "0 1 2\n1 1 2\n", None, true).unwrap();
    let wrong = RoboSimianUrdf::new(files(), small, at, false).map(|_| ());
    assert_eq!(wrong, Err(RoboSimianError::Actuation));

    let mut robot = robot(false);
    robot.update_actuation(0.01).unwrap();
    let before = picture(&robot);
    assert!(!robot.set_durations(-1., 0.) && !robot.set_durations(0., f64::NAN));
    assert!(robot.update_actuation(f64::NAN).is_err());
    assert!(robot.activate(Limb::FrontLeft, 8, 0., 1.).is_err());
    // 0.2 s in 65536 steps and more.
    for step in [0., -1., f64::NAN, f64::INFINITY, 3e-6] {
        assert_eq!(
            robot.simulate_to_start_pose(step),
            Err(RoboSimianError::Step)
        );
    }
    let good = compiled_checkpoint();
    let nan = good.replacen("298 256", "298 257", 1);
    let short = good[..good.len() - 3].rsplit_once('\n').unwrap().0;
    let word = good.replacen("256\n", "256\nx\n", 1);
    let kind = good.replacen("SYSTEM", "COMPONENT", 1);
    let long = format!("{good}{}", " ".repeat(MAX_CHECKPOINT + 1 - good.len()));
    // A quaternion of length two.
    let turned = good.replacen("e-1\n", "e0\n", 40);
    for text in ["", "SYSTEM", &nan, short, &word, &kind, &long, &turned] {
        assert_eq!(
            robot.load_checkpoint(text),
            Err(RoboSimianError::Checkpoint)
        );
    }
    assert_eq!(picture(&robot), before);
    // Text after the states is the block of a C++ file.
    robot
        .load_checkpoint(&format!("{good} \n1044 256 1 -6.4e-15 0 0\n"))
        .unwrap();
    // A free root has states, a floor is another body.
    robot.fix_torso(false);
    assert!(robot.checkpoint().is_err() && robot.load_checkpoint(&good).is_err());
    robot.fix_torso(true);
    assert!(robot.add_floor(0., ground()) && !robot.add_floor(0., ground()));
    assert!(robot.checkpoint().is_err() && robot.load_checkpoint(&good).is_err());
    let before = picture(&robot);
    let pose = robot.simulate_to_start_pose(STEP);
    assert_eq!(pose, Err(RoboSimianError::Checkpoint));
    assert_eq!(picture(&robot), before);
}

// The lines of a verbose ChRobotActuation, whose texts robot-setup.csv holds.
#[test]
fn a_verbose_robot_gives_the_line_of_a_phase_change() {
    let mut robot = robot(false);
    let mut twin = RobotActuation::clone(robot.driver());
    twin.set_verbose(true);
    let mut lines = 0;
    for verbose in [false, true] {
        robot.set_verbose(verbose);
        for i in 0..40 {
            let time = 0.05 * f64::from(i) + 1e-3;
            let change = robot.update_actuation(time).unwrap();
            twin.update(time).unwrap();
            let line = robot.message();
            assert_eq!(line, twin.message().filter(|_| verbose));
            assert_eq!(line.is_some(), verbose && change.is_some());
            lines += usize::from(line.is_some());
        }
        robot.set_locomotion_phase(Phase::Pose);
        twin.set_phase(Phase::Pose);
    }
    assert!(lines > 1, "{lines}");
}

#[test]
fn the_model_and_the_checkpoint_file_have_the_names_of_the_compiled_class() {
    let mut robot = robot(false);
    let links = &robot.model().links;
    for index in 0..43 {
        let name = robot.robot().name(index).unwrap();
        assert!(links.iter().any(|link| link.name == name), "{name}");
    }
    assert_eq!(robot.locomotion_mode(), LocomotionMode::Drive);
    assert_eq!(robot.checkpoint_path(), "./checkpoint.Drive.txt");
    robot.set_locomotion_mode(LocomotionMode::Walk);
    assert!(robot.set_output_directory("out"));
    assert!(!robot.set_output_directory(&"x".repeat(4097)));
    assert_eq!(robot.locomotion_mode(), LocomotionMode::Walk);
    assert_eq!(robot.checkpoint_path(), "out/checkpoint.Walk.txt");
}
