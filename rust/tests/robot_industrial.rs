//! Replays robot-industrial.csv: the industrial robots with their motors on a rigid-body system.
use chrono_rs::{
    color::Color,
    constrained_hht::AssemblyExit,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    robot::industrial::{
        Architecture, CadMarker, IndustrialRobot, IndustrialRobotError, MotorsState,
    },
    scara_model::ScaraModel,
};
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

const DATA: &str = include_str!("robot-industrial.csv");
const LENGTHS: [f64; 4] = [0.18, 0.25, 0.317, 0.258];
const SCARA: [f64; 5] = [0.5, 0.375, 0.25, 0.125, 0.0625];
const GRAVITY: Vec3 = Vec3::new(0., -9.81, 0.);

fn rows(kind: f64, run: f64) -> Vec<Vec<f64>> {
    DATA.lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind && r[1] == run)
        .collect()
}

fn axis(axis: Vec3, angle: f64) -> Quat {
    Quat::from_axis_angle(axis, angle)
}

fn base() -> Frame {
    let turn = axis(Vec3::X, 0.5) * axis(Vec3::Y, -0.375);
    Frame::new(Vec3::new(0.125, -0.5, 1.25), turn)
}

fn second() -> Frame {
    Frame::new(Vec3::new(-0.25, 0.375, 0.5), axis(Vec3::Z, 0.25))
}

fn system() -> System {
    System::new(GRAVITY)
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(
        Vec3::new(v[0], v[1], v[2]),
        Quat::new(v[3], v[4], v[5], v[6]),
    )
}

fn tcp(robot: &IndustrialRobot) -> Frame {
    robot.marker_tcp().unwrap()
}

fn pose(body: &Body) -> Frame {
    Frame::new(body.position, body.orientation)
}

/// Largest component of the difference of two poses, with the sign of the quaternion free.
fn distance(a: Frame, b: Frame) -> f64 {
    let (p, q, r) = (a.position - b.position, a.rotation, b.rotation);
    let turn = |s: f64| {
        let d = [q.w - s * r.w, q.x - s * r.x, q.y - s * r.y, q.z - s * r.z];
        d.into_iter().fold(0_f64, |m, v| m.max(v.abs()))
    };
    p.x.abs()
        .max(p.y.abs())
        .max(p.z.abs())
        .max(turn(1.).min(turn(-1.)))
}

fn command(t: f64, n: usize) -> Vec<f64> {
    let amplitude = [0.5, 0.25, -0.375, 0.625, 0.375, -0.5];
    let value = |i: usize| {
        if n == 4 && i > 1 {
            return 0.;
        }
        let turns = if i % 2 == 1 { 2. } else { 3. };
        amplitude[i] * (turns * TAU * t).sin() + 0.25 * t
    };
    (0..n).map(value).collect()
}

/// Largest angle error in rad after a step in which a joint turns by `turn` rad.
///
/// Every row, pose and rate agrees to 1e-13 when the motor row holds the tilt of the hinge. `Drive` takes the axis of one
/// body and the scalar part of the turn alone, which is right to first order in that tilt. A linearized step leaves a tilt of
/// at most turn^2 / 2, half of it enters the scalar part 1 - tilt^2 / 8 and the axis, so the error of the turn is below
/// turn * (turn^2 / 2)^2 / 2.
fn drift(turn: f64) -> f64 {
    turn.powi(5) / 8.
}

/// Bounds of angle, rate, acceleration, effort and pose for joints up to 15 rad/s at 1/256 s, declared from [`drift`]: the
/// rate has the error over the step, the acceleration that of two rates over the step, the effort that times 10 kg m^2, the
/// inertia of the arm about its base.
fn bounds() -> [f64; 5] {
    let angle = drift(15. / 256.);
    [
        angle,
        256. * angle,
        2. * 256. * 256. * angle,
        20. * 256. * 256. * angle,
        angle,
    ]
}

#[derive(Default)]
struct Worst([f64; 5]);

impl Worst {
    fn compare(&mut self, robot: &IndustrialRobot, other: usize, row: &[f64]) {
        let n = robot.motors().len();
        let state = robot.motors_state().unwrap();
        let MotorsState {
            position,
            velocity,
            acceleration,
            force,
        } = state;
        let encoder = robot.encoder_reading().to_vec();
        let place = |group: usize| if group == 4 { 0 } else { group };
        for (group, values) in [position, velocity, acceleration, force, encoder]
            .iter()
            .enumerate()
        {
            for (i, value) in values.iter().enumerate() {
                let expected = row[4 + group * n + i];
                self.error(place(group), (value - expected).abs(), row);
            }
        }
        let poses = &row[4 + 5 * n..];
        self.error(4, distance(tcp(robot), frame(poses)), row);
        let pose = pose(&robot.system().bodies()[other]);
        self.error(4, distance(pose, frame(&poses[7..])), row);
    }

    fn error(&mut self, group: usize, error: f64, row: &[f64]) {
        self.0[group] = self.0[group].max(error);
        assert!(
            error <= bounds()[group],
            "run {} step {} group {group}: {error:e}",
            row[1],
            row[2]
        );
    }
}

fn load() -> Body {
    let mut body = Body::new(2.75, Vec3::new(0.5, -0.25, 0.125)).unwrap();
    body.inertia = Vec3::new(0.04, 0.065, 0.085);
    body.orientation = axis(Vec3::X, 0.25);
    body.fixed = true;
    body
}

/// The drive of the generator, with a body in the gripper for `held`.
fn drive(robot: &mut IndustrialRobot, run: f64, held: Option<usize>, worst: &mut Worst) {
    let n = robot.motors().len();
    let other = held.unwrap_or(robot.base().unwrap());
    for row in rows(0., run).iter().filter(|r| r[2] < 100.) {
        let step = row[2];
        let t = robot.system().time();
        if let Some(body) = held {
            if step == 20. {
                let tool = tcp(robot);
                robot
                    .attach_body(body, robot.end_effector().unwrap(), tool)
                    .unwrap();
                assert!(robot.is_body_attached());
            } else if step == 40. {
                robot.detach_body(body, false).unwrap();
                assert!(!robot.is_body_attached());
            } else if step == 60. {
                robot.set_motors_disabled(true);
                assert!(robot.motors_disabled());
            } else if step == 70. {
                robot.set_motors_disabled(false);
                let position = robot.motors_pos(false);
                robot.set_setpoints(&position, t).unwrap();
            }
        }
        if held.is_none() || step < 60. {
            robot.set_setpoints(&command(t, n), t).unwrap();
        }
        robot.step(1. / 256.).unwrap();
        robot.update_encoder();
        assert!((robot.system().time() - row[3]).abs() < 1e-12);
        worst.compare(robot, other, row);
    }
}

/// Bodies, markers, mass and lengths. The poses are closed forms before the first step.
fn layout(robot: &IndustrialRobot, run: f64) {
    let bound = if robot.system().time() == 0. {
        1e-11
    } else {
        bounds()[4]
    };
    let expected = rows(2., run);
    assert_eq!(expected.len(), robot.bodies().len());
    for (row, index) in expected.iter().zip(robot.bodies()) {
        let body = &robot.system().bodies()[index];
        assert!((body.mass() - row[3]).abs() < 1e-15);
        assert!(
            distance(pose(body), frame(&row[4..])) < bound,
            "run {run} body {}",
            row[2]
        );
    }
    let expected = rows(3., run);
    assert_eq!(expected.len(), robot.markers().len());
    for (i, row) in expected.iter().enumerate() {
        let error = distance(robot.marker_frame(i).unwrap(), frame(&row[3..]));
        assert!(error < bound, "run {run} marker {i}: {error:e}");
    }
    for row in rows(4., run) {
        assert!((robot.mass() - row[2]).abs() < 1e-14);
        assert_eq!(robot.lengths().len(), row.len() - 3);
        for (a, b) in robot.lengths().iter().zip(&row[3..]) {
            assert!((a - b).abs() < 1e-14);
        }
    }
}

#[test]
fn six_axis_arm_follows_the_compiled_motors() {
    let mut worst = Worst::default();
    for run in [0., 1.] {
        let mut system = system();
        let held = (run == 1.).then(|| system.add_body(load()));
        let mut robot = IndustrialRobot::six_axis(system, LENGTHS, base()).unwrap();
        for (i, index) in robot.bodies().into_iter().enumerate().skip(1) {
            let mass = 0.25 + 0.25 * i as f64;
            assert!(robot.set_mass_properties(index, mass, Vec3::new(1., 1., 1.)));
        }
        assert!(robot.set_compiled_quirks(true));
        layout(&robot, run);
        drive(&mut robot, run, held, &mut worst);
    }
    println!(
        "robot-industrial six-axis: 170 samples, largest errors {:?}",
        worst.0
    );
}

#[test]
fn compiled_scara_keeps_its_screw() {
    let mut robot = IndustrialRobot::scara(system(), SCARA, Frame::IDENTITY).unwrap();
    assert!(robot.set_compiled_quirks(true));
    layout(&robot, 2.);
    let mut worst = Worst::default();
    drive(&mut robot, 2., None, &mut worst);
    println!(
        "robot-industrial SCARA: 60 samples, largest errors {:?}",
        worst.0
    );
}

/// The bodies and markers that the generator copies from the procedural robot `source`.
fn imported(
    source: &IndustrialRobot,
    names: &[&str],
    first: usize,
    base: bool,
) -> (System, Vec<CadMarker>) {
    let mut system = system();
    let mut ground = Body::new(1., Vec3::ZERO).unwrap();
    ground.fixed = true;
    ground.set_name("SLDW_GROUND");
    system.add_body(ground);
    for (i, index) in source.bodies().into_iter().enumerate() {
        let k = i as f64;
        let mut body = Body::new(0.5 + 0.25 * k, source.system().bodies()[index].position).unwrap();
        body.inertia = Vec3::new(0.0625 + 0.03125 * k, 0.125, 0.09375);
        body.orientation = axis(Vec3::Y, 0.125 * k);
        body.fixed = i == 0;
        body.set_name(&format!("{}-1", names[i]));
        if i > 0 || base {
            system.add_body(body);
        }
    }
    let count = source.markers().len();
    let marker = |i: usize| CadMarker {
        name: if i + 1 == count {
            "MARKER_TCP".into()
        } else {
            format!("MARKER_{}", i + first)
        },
        frame: source.marker_frame(i).unwrap(),
    };
    (system, (0..count).map(marker).collect())
}

#[test]
fn cad_robots_match_the_compiled_ones() {
    let mut worst = Worst::default();
    let source = IndustrialRobot::six_axis(system(), LENGTHS, Frame::IDENTITY).unwrap();
    for run in [3., 5.] {
        let mut names = Architecture::SixAxis.cad_body_names().to_vec();
        if run == 3. {
            names[1] = "turret";
        }
        let (system, markers) = imported(&source, &names, 1, run == 3.);
        if run == 5. {
            names.remove(0);
        }
        let mut robot =
            IndustrialRobot::from_cad(Architecture::SixAxis, system, &markers, base(), 7, &names)
                .unwrap();
        layout(&robot, run);
        let name = |r: &IndustrialRobot, i: usize| r.system().bodies()[i].name().to_string();
        assert_eq!(
            name(&robot, robot.body("shoulder").unwrap()),
            "robot7_shoulder"
        );
        assert_eq!(name(&robot, robot.ground().unwrap()), "robot7_ground");
        assert_eq!(robot.markers()[0].name, "robot7_MARKER_1");
        assert_eq!(robot.ground() == robot.base(), run == 5.);
        // The CAD bodies have their meshes.
        robot.add_1d_shapes(Color::BLACK);
        assert!(robot.add_3d_shapes(0.05, Color::BLACK));
        assert!(robot.visual_shapes().is_empty());
        drive(&mut robot, run, None, &mut worst);
    }
    let up = Quat::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0., 0.);
    let source = IndustrialRobot::scara(system(), SCARA, Frame::new(Vec3::ZERO, up)).unwrap();
    let names = Architecture::Scara.cad_body_names();
    let (system, markers) = imported(&source, names, 0, true);
    let place = Frame::new(Vec3::new(0.25, 0.5, -0.125), up.conjugate());
    let mut robot =
        IndustrialRobot::from_cad(Architecture::Scara, system, &markers, place, 2, names).unwrap();
    assert!(robot.set_compiled_quirks(true));
    layout(&robot, 4.);
    assert_eq!(robot.markers()[4].name, "robot2_MARKER_TCP");
    drive(&mut robot, 4., None, &mut worst);
    println!(
        "robot-industrial CAD: 90 samples, largest errors {:?}",
        worst.0
    );
}

#[test]
fn base_frame_moves_the_robot() {
    let mut worst = Worst::default();
    let mut robot = IndustrialRobot::six_axis(system(), LENGTHS, Frame::IDENTITY).unwrap();
    drive(&mut robot, 6., None, &mut worst);
    let mut placed = robot.clone();
    robot.set_base_frame(base()).unwrap();
    layout(&robot, 6.);
    // By default the second frame replaces the first one.
    let mut replaced = robot.clone();
    replaced.set_base_frame(second()).unwrap();
    placed.set_base_frame(second()).unwrap();
    assert!(distance(tcp(&replaced), tcp(&placed)) < 1e-14);
    assert_eq!(replaced.base_frame(), second());
    // The compiled function adds the second frame to the first one.
    assert!(robot.set_compiled_quirks(true));
    robot.set_base_frame(second()).unwrap();
    layout(&robot, 7.);
    drive(&mut robot, 7., None, &mut worst);
    println!(
        "robot-industrial base frame: 20 samples, largest errors {:?}",
        worst.0
    );
}

#[test]
fn pose_of_the_tool_matches_the_compiled_assembly() {
    let mut worst = Worst::default();
    let mut largest = 0_f64;
    for run in 10..=15 {
        let run = f64::from(run);
        let mut system = system();
        let held = (run == 13.).then(|| system.add_body(load()));
        let mut robot = IndustrialRobot::six_axis(system, LENGTHS, base()).unwrap();
        if let Some(body) = held {
            robot
                .attach_body(body, robot.end_effector().unwrap(), tcp(&robot))
                .unwrap();
        }
        if run == 15. {
            drive(&mut robot, run, None, &mut worst);
        }
        let row = &rows(1., run)[0];
        let mut exact = robot.clone();
        assert!(robot.set_compiled_quirks(true));
        let target = frame(&row[4..]);
        let exit = robot.set_pose_tcp(target, row[3] as usize).unwrap();
        let code = [
            AssemblyExit::NotConverged,
            AssemblyExit::Success,
            AssemblyExit::AbsTolResidual,
        ];
        let expected = code
            .get(row[2] as usize)
            .copied()
            .unwrap_or(AssemblyExit::AbsTolUpdate);
        assert_eq!(exit, expected, "run {run}");
        largest = largest.max(distance(tcp(&robot), frame(&row[11..])));
        let functions = robot.motion_functions();
        for (i, angle) in robot.motors_pos(false).iter().enumerate() {
            largest = largest.max((angle - row[18 + i]).abs());
            assert_eq!(functions[i].sample(0.).unwrap()[0], *angle);
            assert!((angle - row[24 + i]).abs() < 1e-10);
        }
        // The iterates agree, so the bound is the one of a closed form.
        assert!(largest < 1e-10, "run {run}: {largest:e}");
        for row in rows(0., run).iter().filter(|r| r[2] > 100.) {
            robot.step(1. / 256.).unwrap();
            robot.update_encoder();
            worst.compare(&robot, held.unwrap_or(robot.base().unwrap()), row);
        }
        // By default the arm stays at the pose that it was given, also from a motion, where the compiled one runs away.
        exact.set_pose_tcp(target, 20).unwrap();
        for _ in 0..20 {
            exact.step(1. / 256.).unwrap();
        }
        let left = distance(tcp(&exact), target);
        assert!(left < 1e-6, "run {run}: {left:e}");
        if run == 15. {
            assert!(distance(tcp(&robot), target) > 0.01);
        }
    }
    println!(
        "robot-industrial tool pose: 6 samples, largest error {largest:e}, then {:?}",
        worst.0
    );
}

#[test]
fn wrapped_angles_match_the_compiled_remainder() {
    let mut robot = IndustrialRobot::six_axis(system(), LENGTHS, Frame::IDENTITY).unwrap();
    let samples: Vec<Vec<f64>> = DATA
        .lines()
        .filter(|l| l.starts_with("5,"))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let mut largest = 0_f64;
    for i in 1..=80 {
        let k = f64::from(i);
        let q = [0.1 * k, -0.05 * k, 0., 0.1 * k, 0., -0.1 * k];
        robot.set_setpoints(&q, robot.system().time()).unwrap();
        robot.step(1. / 64.).unwrap();
        let Some(row) = samples.iter().find(|r| r[1] == k) else {
            continue;
        };
        let angles = robot.motors_pos(false);
        let wrapped = robot.motors_pos(true);
        assert!(robot.set_compiled_quirks(true));
        let compiled = robot.motors_pos(true);
        assert!(robot.set_compiled_quirks(false));
        for j in 0..6 {
            largest = largest.max((angles[j] - row[2 + j]).abs());
            largest = largest.max((compiled[j] - row[8 + j]).abs());
            assert!(wrapped[j].abs() <= PI && (wrapped[j].sin() - angles[j].sin()).abs() < 1e-14);
        }
        assert!(largest < drift(0.1), "step {i}: {largest:e}");
    }
    assert_eq!(samples.len(), 10);
    println!("robot-industrial wrapped angles: 10 samples, largest error {largest:e}");
}

/// Values that every rejection must leave as they are.
fn fingerprint(robot: &IndustrialRobot) -> String {
    format!("{robot:?}")
}

#[test]
fn scara_reaches_the_closed_form_pose_and_loads() {
    let base = Frame::new(Vec3::new(0.25, -0.5, 0.125), axis(Vec3::Z, 0.75));
    let model = ScaraModel::new(SCARA, base).unwrap();
    let mut robot = IndustrialRobot::scara(system(), SCARA, base).unwrap();
    let goal = [0.5, -0.75, 0.375, 0.0625];
    for i in 0..400 {
        let share = (f64::from(i) / 64.).min(1.);
        let t = robot.system().time();
        robot.set_setpoints(&goal.map(|g| g * share), t).unwrap();
        robot.step(1. / 256.).unwrap();
    }
    let exact = model.sample(goal, GRAVITY).unwrap();
    let error = distance(tcp(&robot), exact.markers[4]);
    // At rest, so the bound is the velocity tolerance of 1e-10 m/s of the joint solver over the links.
    assert!(error < 1e-8, "{error:e}");
    let state = robot.motors_state().unwrap();
    for i in 0..4 {
        assert!((state.position[i] - goal[i]).abs() < 1e-8);
        let load = (state.force[i] - exact.compensation[i]).abs();
        assert!(
            load < 1e-5,
            "motor {i}: {} for {}",
            state.force[i],
            exact.compensation[i]
        );
    }
    // The travel motor carries the screw and the end effector against gravity.
    assert!(state.force[3].abs() > 10.);
    // The screw is welded only as compiled, and not any more after a step.
    let before = fingerprint(&robot);
    assert!(!robot.set_compiled_quirks(true));
    assert_eq!(fingerprint(&robot), before);

    // The assembly finds the joint values of a tool frame.
    let taught = [0.75, -0.5, 0.5, -0.03125];
    let target = model.sample(taught, GRAVITY).unwrap().markers[4];
    let exit = robot.set_pose_tcp(target, 40).unwrap();
    assert!(exit != AssemblyExit::NotConverged);
    for (a, b) in robot.motors_pos(false).iter().zip(taught) {
        assert!((a - b).abs() < 1e-9, "{a} for {b}");
    }
    assert!(distance(tcp(&robot), target) < 1e-9);
    // Its axis cannot tilt.
    let tilted = target * Frame::new(Vec3::ZERO, axis(Vec3::X, 0.125));
    let before = fingerprint(&robot);
    assert_eq!(
        robot.set_pose_tcp(tilted, 40),
        Err(IndustrialRobotError::Unreachable)
    );
    assert_eq!(fingerprint(&robot), before);
}

#[test]
fn parts_have_the_roles_of_the_getters() {
    for architecture in [Architecture::SixAxis, Architecture::Scara] {
        let robot = match architecture {
            Architecture::SixAxis => IndustrialRobot::six_axis(system(), LENGTHS, base()),
            Architecture::Scara => IndustrialRobot::scara(system(), SCARA, base()),
        }
        .unwrap();
        assert_eq!(robot.architecture(), architecture);
        for (i, role) in architecture.body_roles().iter().enumerate() {
            assert_eq!(robot.body(role), Some(robot.bodies()[i]));
        }
        assert_eq!(
            (robot.body("ground"), robot.ground(), robot.body("door")),
            (None, None, None)
        );
        assert_eq!(robot.base().unwrap(), robot.body("base").unwrap());
        assert_eq!(
            robot.end_effector().unwrap(),
            robot.body("end_effector").unwrap()
        );
        for (i, role) in architecture.marker_roles().iter().enumerate() {
            assert_eq!(robot.marker(role), robot.marker_frame(i));
        }
        assert_eq!(robot.marker("TCP"), Some(tcp(&robot)));
        for (i, role) in architecture.motor_roles().iter().enumerate() {
            assert_eq!(robot.motor(role), Some(i));
            // Motor frames lie at the marker of the same joint.
            let (outer, inner, travel) = robot.motors()[i];
            assert_ne!(outer, inner);
            assert_eq!(travel, *role == "forearm_screw_transl");
        }
        assert_eq!(robot.motor("elbow"), None);
        assert!(robot.system().bodies()[robot.base().unwrap()].fixed);
    }
}

#[test]
fn setpoints_and_motors() {
    let mut robot = IndustrialRobot::six_axis(system(), LENGTHS, base()).unwrap();
    robot.set_all_setpoints(0.125, 0.5).unwrap();
    for f in robot.motion_functions() {
        assert_eq!(f.sample(0.).unwrap()[..2], [0.125, 0.25]);
    }
    let before = fingerprint(&robot);
    let bad = [f64::NAN; 6];
    let mut last = [0.5; 6];
    last[5] = f64::INFINITY;
    for values in [&[0.; 5][..], &[0.; 7], &[], &bad, &last] {
        assert_eq!(
            robot.set_setpoints(values, 1.),
            Err(IndustrialRobotError::Input)
        );
    }
    assert!(robot.set_all_setpoints(0., f64::NAN).is_err());
    for step in [0., -0.01, f64::NAN, f64::INFINITY] {
        assert_eq!(robot.step(step), Err(IndustrialRobotError::Step));
    }
    assert!(!robot.set_gravity(Vec3::new(0., f64::NAN, 0.)));
    let one = Vec3::new(1., 1., 1.);
    assert!(!robot.set_mass_properties(99, 1., one));
    assert!(!robot.set_mass_properties(1, 0., one));
    assert!(!robot.set_mass_properties(1, 1., Vec3::new(1., -1., 1.)));
    assert_eq!(fingerprint(&robot), before);
    // Without motors the arm falls and carries no torque.
    robot.set_motors_disabled(true);
    let start = tcp(&robot);
    for _ in 0..20 {
        robot.step(1. / 256.).unwrap();
    }
    assert!((tcp(&robot).position - start.position).norm() > 1e-3);
    assert_eq!(robot.motors_state().unwrap().force, [0.; 6]);
    // The drives act again at the pose reached.
    robot.set_motors_disabled(false);
    let q = robot.motors_pos(false);
    let t = robot.system().time();
    robot.set_pose_tcp(tcp(&robot), 10).unwrap();
    robot.set_setpoints(&q, t).unwrap();
    for _ in 0..10 {
        robot.step(1. / 256.).unwrap();
    }
    assert!(robot
        .motors_pos(false)
        .iter()
        .zip(&q)
        .all(|(a, b)| (a - b).abs() < 1e-3));
}

#[test]
fn attachment_and_pose_rejections() {
    let mut system = system();
    let body = system.add_body(load());
    let other = system.add_body(load());
    let mut robot = IndustrialRobot::six_axis(system, LENGTHS, base()).unwrap();
    let (tool, hand) = (tcp(&robot), robot.end_effector().unwrap());
    let bent = Frame::new(Vec3::ZERO, Quat::new(f64::NAN, 1., 0., 0.));
    let before = fingerprint(&robot);
    use IndustrialRobotError::{Attachment, Body as BadBody, Input};
    assert_eq!(robot.attach_body(99, hand, tool), Err(BadBody));
    assert_eq!(
        robot.attach_body(hand, robot.base().unwrap(), tool),
        Err(BadBody)
    );
    assert_eq!(robot.attach_body(body, other, tool), Err(BadBody));
    assert_eq!(robot.attach_body(body, hand, bent), Err(Input));
    assert_eq!(robot.detach_body(body, true), Err(Attachment));
    assert_eq!(robot.set_base_frame(bent), Err(Input));
    assert_eq!(robot.set_pose_tcp(bent, 10), Err(Input));
    for iterations in [0, 257] {
        assert_eq!(robot.set_pose_tcp(tool, iterations), Err(Input));
    }
    assert_eq!(fingerprint(&robot), before);
    robot.attach_body(body, hand, tool).unwrap();
    let before = fingerprint(&robot);
    assert_eq!(robot.attach_body(other, hand, tool), Err(Attachment));
    assert_eq!(robot.detach_body(other, true), Err(Attachment));
    assert_eq!(fingerprint(&robot), before);
    // By default an attached body moves with the base.
    let local =
        pose(&robot.system().bodies()[hand]).inverse() * pose(&robot.system().bodies()[body]);
    robot.set_base_frame(second()).unwrap();
    let moved =
        pose(&robot.system().bodies()[hand]).inverse() * pose(&robot.system().bodies()[body]);
    assert!(distance(local, moved) < 1e-14);
    robot.detach_body(body, true).unwrap();
    assert!(robot.system().bodies()[body].fixed && !robot.is_body_attached());
}

#[test]
fn constructor_rejections() {
    use IndustrialRobotError::{Body as BadBody, Input, NotFound};
    let bent = Frame::new(Vec3::ZERO, Quat::new(1., f64::INFINITY, 0., 0.));
    for lengths in [[0., 0.25, 0.3, 0.2], [0.18, f64::NAN, 0.3, 0.2]] {
        assert_eq!(
            IndustrialRobot::six_axis(system(), lengths, base()).err(),
            Some(Input)
        );
    }
    assert_eq!(
        IndustrialRobot::six_axis(system(), LENGTHS, bent).err(),
        Some(Input)
    );
    assert_eq!(
        IndustrialRobot::scara(system(), SCARA, bent).err(),
        Some(Input)
    );
    let source = IndustrialRobot::six_axis(system(), LENGTHS, Frame::IDENTITY).unwrap();
    let names = Architecture::SixAxis.cad_body_names();
    let (system, markers) = imported(&source, names, 1, true);
    let cad = |markers: &[CadMarker], names: &[&str], base: Frame| {
        IndustrialRobot::from_cad(
            Architecture::SixAxis,
            system.clone(),
            markers,
            base,
            0,
            names,
        )
        .err()
    };
    let place = Frame::IDENTITY;
    assert_eq!(cad(&markers, names, place), None);
    assert_eq!(cad(&markers, names, bent), Some(Input));
    assert_eq!(cad(&markers, &names[..5], place), Some(Input));
    assert_eq!(
        cad(&markers[1..], names, place),
        Some(NotFound("MARKER_1".into()))
    );
    assert_eq!(
        cad(&markers[..6], names, place),
        Some(NotFound("MARKER_TCP".into()))
    );
    let mut wrong = names.to_vec();
    wrong[3] = "knee";
    assert_eq!(
        cad(&markers, &wrong, place),
        Some(NotFound("knee-1".into()))
    );
    wrong[3] = "biceps";
    assert_eq!(cad(&markers, &wrong, place), Some(BadBody));
}

#[test]
fn default_constructor_makes_an_empty_robot() {
    for (architecture, lengths) in [(Architecture::SixAxis, 4), (Architecture::Scara, 5)] {
        let mut robot = IndustrialRobot::empty(architecture);
        assert_eq!(
            (robot.base(), robot.end_effector(), robot.marker_tcp()),
            (None, None, None)
        );
        assert!(robot.bodies().is_empty() && robot.markers().is_empty());
        assert!(robot.motors().is_empty() && robot.motion_functions().is_empty());
        assert_eq!(
            (robot.lengths(), robot.mass()),
            (&vec![0.; lengths][..], 0.)
        );
        assert_eq!(
            (robot.body("forearm"), robot.marker("TCP"), robot.ground()),
            (None, None, None)
        );
        assert_eq!(robot.motors_state(), Some(MotorsState::default()));
        let place = Frame::IDENTITY;
        assert_eq!(
            robot.set_pose_tcp(place, 10),
            Err(IndustrialRobotError::Body)
        );
        assert_eq!(
            robot.attach_body(0, 0, place),
            Err(IndustrialRobotError::Body)
        );
        robot.add_1d_shapes(Color::BLACK);
        assert!(robot.add_3d_shapes(0.05, Color::BLACK) && robot.visual_shapes().is_empty());
        assert!(robot.set_compiled_quirks(true) && robot.set_setpoints(&[1.], 0.).is_err());
        robot.set_base_frame(base()).unwrap();
        robot.step(0.01).unwrap();
    }
}

/// A rigid motion of the whole robot leaves the angles, rates and accelerations of its motors.
#[test]
fn moved_robot_keeps_the_motion_of_its_motors() {
    let system = System::new(Vec3::ZERO);
    let lengths = [0.18, 0.25, 0.317, 0.258];
    let mut robot = IndustrialRobot::six_axis(system, lengths, Frame::IDENTITY).unwrap();
    for i in 1..=8 {
        let t = f64::from(i) / 256.;
        let setpoints: Vec<f64> = (1..=6)
            .map(|k| 0.2 * f64::from(k) * (9. * t).sin())
            .collect();
        robot.set_setpoints(&setpoints, t).unwrap();
        robot.step(1. / 256.).unwrap();
    }
    let state = |robot: &IndustrialRobot| {
        let state = robot.motors_state().unwrap();
        [state.position, state.velocity, state.acceleration]
    };
    let before = state(&robot);
    robot.set_base_frame(base()).unwrap();
    for (group, (before, after)) in before.iter().zip(&state(&robot)).enumerate() {
        assert!(before.iter().any(|v| v.abs() > 0.1), "{group}: {before:?}");
        for (a, b) in before.iter().zip(after) {
            assert!((a - b).abs() < 1e-11, "{group}: {a} {b}");
        }
    }
}
