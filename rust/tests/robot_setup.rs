//! Default constructors and setters of the industrial kinematics, of
//! `TrajectoryInterpolator` and of `ChRobotActuation` against compiled C++.
use chrono_rs::{
    industrial_kinematics::{IkWarning, IndustrialKinematics},
    joint_trajectory::{JointTrajectory, TimeLaw, TrajectoryInterpolator},
    math::{Frame, Quat, Vec3},
    numerical_arm::{IkOptions, NumericalArm},
    pose_trajectory::{PoseTrajectory, Position, Rotation, Timing},
    robot::{Phase, RobotActuation},
    scara::Scara,
    spherical_arm::SphericalArm,
};
use std::f64::consts::FRAC_PI_2;

const LENGTHS: [f64; 4] = [0.18, 0.25, 0.317, 0.258];
const SCARA: [f64; 5] = [0.5, 1., 0.75, 0.25, 0.125];
const Q: [f64; 6] = [0.25, -0.5, 0.375, 0.75, -0.625, 0.125];
const P: [f64; 4] = [0.25, 0.5, 0.125, 0.0625];

fn base() -> Frame {
    Frame::new(
        Vec3::new(-0.75, 0.125, 1.),
        Quat::from_axis_angle(Vec3::Z, 0.625) * Quat::from_axis_angle(Vec3::X, -0.375),
    )
}

fn arm_frames() -> [Frame; 7] {
    let [h, a, b, c] = LENGTHS;
    let x = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
    let y = Quat::from_axis_angle(Vec3::Y, FRAC_PI_2);
    let z = Quat::from_axis_angle(Vec3::Z, FRAC_PI_2);
    let tcp = x * Quat::new(0., 0., 0., 1.);
    [
        Frame::new(Vec3::ZERO, x.conjugate()),
        Frame::new(Vec3::Y * h, Quat::IDENTITY),
        Frame::new(Vec3::Y * (h + a), Quat::IDENTITY),
        Frame::new(Vec3::Y * (h + a), y * z),
        Frame::new(Vec3::new(b, h + a, 0.), z),
        Frame::new(Vec3::new(b, h + a, 0.), tcp),
        Frame::new(Vec3::new(b, h + a - c, 0.), tcp),
    ]
}

fn scara_frames() -> [Frame; 5] {
    [
        Vec3::ZERO,
        Vec3::X,
        Vec3::X * 1.75,
        Vec3::new(1.75, 0., -0.25),
        Vec3::new(1.875, 0., -0.25),
    ]
    .map(|p| Frame::new(p, Quat::IDENTITY))
}

fn chain_frames() -> [Frame; 4] {
    [
        Vec3::ZERO,
        Vec3::X,
        Vec3::new(1.5, 0.5, 0.),
        Vec3::new(1.75, 0.5, 0.),
    ]
    .map(|p| Frame::new(p, Quat::IDENTITY))
}

fn seven(frame: Frame) -> [f64; 7] {
    let (p, q) = (frame.position, frame.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn compare(case: usize, actual: &[f64], tolerance: f64) {
    let expected: Vec<f64> = include_str!("robot-setup.csv")
        .lines()
        .filter_map(|line| {
            let mut cells = line.split(',').map(|v| v.parse::<f64>().unwrap());
            (cells.next() == Some(case as f64)).then(|| cells.nth(1).unwrap())
        })
        .collect();
    assert!(!expected.is_empty(), "case {case}");
    assert_eq!(actual.len(), expected.len(), "case {case}");
    let mut largest = 0_f64;
    for (i, (a, b)) in actual.iter().zip(&expected).enumerate() {
        let error = (a - b).abs();
        assert!(error <= tolerance, "case {case} value {i}: {a} vs {b}");
        largest = largest.max(error);
    }
    println!(
        "case {case}: {} values, largest {largest:e}",
        expected.len()
    );
}

fn text(message: &str) -> Vec<f64> {
    message.bytes().map(f64::from).collect()
}

fn sized(message: &str) -> Vec<f64> {
    [vec![message.len() as f64], text(message)].concat()
}

fn flags(arm: &impl IndustrialKinematics) -> Vec<f64> {
    vec![arm.num_joints() as f64, f64::from(arm.verbose())]
}

#[test]
fn spherical_default_and_setters() {
    let mut arm = SphericalArm::default();
    let state = [flags(&arm), seven(arm.forward([0.; 6]).unwrap()).to_vec()].concat();
    compare(0, &state, 1e-12);
    assert_eq!((arm.lengths(), arm.vertical_angles()), ([0.; 4], [0.; 2]));
    assert!(arm.inverse(Frame::IDENTITY).is_none());

    let mut fixed = arm.clone();
    arm.set_compiled_quirks(true);
    for arm in [&mut arm, &mut fixed] {
        assert!(arm.setup_coords(arm_frames()));
        assert!(arm.setup_geometry([0., FRAC_PI_2], LENGTHS));
        arm.set_verbose(true);
    }
    let state = [
        flags(&arm),
        seven(arm.forward([0.; 6]).unwrap()).to_vec(),
        seven(arm.link(Q, 6).unwrap()).to_vec(),
    ]
    .concat();
    compare(1, &state, 1e-12);
    // Six joints: the tool pose is the last link, and the inverse gives the angles back.
    assert_eq!(fixed.num_joints(), 6);
    let tool = fixed.forward(Q).unwrap();
    assert_eq!(Some(tool), fixed.link(Q, 6));
    let again = fixed.forward(fixed.inverse(tool).unwrap()).unwrap();
    assert!((again.position - tool.position).norm() < 1e-12);

    let mut made = SphericalArm::new(arm_frames(), [0.5; 2], [1.; 4]).unwrap();
    assert!(made.setup_coords(arm_frames().map(|f| base() * f)));
    assert!(made.setup_geometry([0., FRAC_PI_2], LENGTHS));
    let tool = made.forward(Q).unwrap();
    let ik = made.inverse(tool).unwrap();
    compare(
        2,
        &[vec![6.], seven(tool).to_vec(), ik.to_vec()].concat(),
        1e-12,
    );

    // A rejected setter changes nothing.
    let before = format!("{made:?}");
    let mut bad = arm_frames();
    bad[3].position.x = f64::NAN;
    assert!(!made.setup_coords(bad));
    assert!(!made.setup_geometry([f64::NAN, 0.], LENGTHS));
    assert!(!made.setup_geometry([0.; 2], [0.18, 0., 0.317, 0.258]));
    assert!(!made.setup_geometry([0.; 2], [0.18, 0.25, 0.317, -1.]));
    assert_eq!(format!("{made:?}"), before);
}

#[test]
fn scara_default_and_setters() {
    let mut robot = Scara::default();
    let state = [
        flags(&robot),
        seven(robot.forward([0.; 4]).unwrap()).to_vec(),
    ]
    .concat();
    compare(10, &state, 1e-12);
    assert_eq!((robot.lengths(), robot.right_elbow()), ([0.; 5], true));
    assert!(robot.inverse(Frame::IDENTITY, true).is_none());
    robot.set_compiled_quirks(true);
    assert!(robot.setup_coords(scara_frames()) && robot.setup_geometry(SCARA, true));
    let state = [
        vec![robot.num_joints() as f64],
        seven(robot.forward(P).unwrap()).to_vec(),
    ]
    .concat();
    compare(11, &state, 1e-12);

    let moved = scara_frames().map(|f| base() * f);
    let run = |robot: &Scara| {
        let tool = robot.forward(P).unwrap();
        [
            vec![robot.num_joints() as f64],
            seven(tool).to_vec(),
            robot.inverse_selected(tool).unwrap().to_vec(),
        ]
        .concat()
    };
    let fresh = Scara::new(moved, SCARA).unwrap();
    for quirks in [true, false] {
        let mut made = Scara::new(scara_frames(), [1.; 5]).unwrap();
        made.set_compiled_quirks(quirks);
        assert!(made.setup_coords(moved) && made.setup_geometry(SCARA, false));
        assert_eq!((made.lengths(), made.right_elbow()), (SCARA, false));
        // As compiled the inverse keeps the old tool frame; otherwise it is that of a new robot.
        if quirks {
            compare(12, &run(&made), 1e-12);
            let mut fresh = fresh.clone();
            fresh.set_compiled_quirks(true);
            fresh.setup_geometry(SCARA, false);
            compare(13, &run(&fresh), 1e-12);
        } else {
            let q = made.inverse_selected(made.forward(P).unwrap()).unwrap();
            let tool = seven(made.forward(q).unwrap());
            let target = seven(fresh.forward(P).unwrap());
            for (a, b) in tool.iter().zip(target) {
                assert!((a - b).abs() < 1e-12, "{tool:?} vs {target:?}");
            }
        }
        let tool = made.forward(P).unwrap();
        assert_eq!(made.inverse_selected(tool), made.inverse(tool, false));
        if !quirks {
            assert_eq!(made.inverse(tool, true), fresh.inverse(tool, true));
        }
        made.set_verbose(true);
        assert!(made.verbose());
        let before = format!("{made:?}");
        let mut bad = scara_frames();
        bad[4].position.y = f64::INFINITY;
        assert!(!made.setup_coords(bad));
        assert!(!made.setup_geometry([0.5, 0., 1., 1., 1.], true));
        assert_eq!(format!("{made:?}"), before);
    }
}

#[test]
fn numerical_default_setters_and_warnings() {
    let q = [0.25, -0.5, 0.375];
    let mut arm = NumericalArm::default();
    compare(20, &flags(&arm), 0.);
    let mut fixed = arm.clone();
    arm.set_compiled_quirks(true);
    arm.setup_coords(&chain_frames()).unwrap();
    assert_eq!(arm.num_joints(), 0);
    let state = [vec![0.], seven(arm.forward(&[]).unwrap()).to_vec()].concat();
    compare(21, &state, 1e-12);
    fixed.setup_coords(&chain_frames()).unwrap();
    assert_eq!(fixed.num_joints(), 3);

    let moved = chain_frames().map(|f| base() * f);
    let mut made = NumericalArm::new(&chain_frames()).unwrap();
    made.setup_coords(&moved).unwrap();
    let state = [vec![3.], seven(made.forward(&q).unwrap()).to_vec()].concat();
    compare(22, &state, 1e-12);
    let before = format!("{made:?}");
    assert!(made.setup_coords(&moved[..1]).is_err());
    assert!(made.setup_coords(&[Frame::IDENTITY; 66]).is_err());
    let mut bad = moved;
    bad[1].position.z = f64::NAN;
    assert!(made.setup_coords(&bad).is_err());
    made.set_compiled_quirks(true);
    assert!(made.setup_coords(&moved[..3]).is_err());
    made.set_compiled_quirks(false);
    assert_eq!(format!("{made:?}"), before);

    let far = Frame::new(Vec3::X * 9., Quat::IDENTITY);
    let options = |max_iterations, substeps| IkOptions {
        tolerance: 1e-8,
        max_iterations,
        substeps,
    };
    let runs = [
        (0, true, vec![IkWarning::RevertToSeed]),
        (
            4,
            true,
            vec![IkWarning::Fallback, IkWarning::SubstepsFailed],
        ),
        (4, false, vec![]),
    ];
    let print = |warnings: &[IkWarning]| -> String {
        warnings
            .iter()
            .map(|w| format!("WARNING: {}\n", w.message()))
            .collect()
    };
    for (i, (substeps, verbose, warnings)) in runs.into_iter().enumerate() {
        fixed.set_verbose(verbose);
        let seed = [0., -0.25, 0.];
        let outcome = fixed
            .inverse_or_seed(far, &seed, options(8, substeps))
            .unwrap();
        assert!(!outcome.converged);
        assert_eq!(outcome.warnings, warnings);
        compare(23 + i, &outcome.joints, 0.);
        compare(33 + i, &sized(&print(&outcome.warnings)), 0.);
        assert!(fixed.inverse(far, &seed, options(8, substeps)).is_err());
    }
    // As compiled, a solution that needs the last allowed correction gives the seed.
    let target = fixed.forward(&q).unwrap();
    let mut results = [vec![], vec![]];
    let mut first = [0; 2];
    for (quirks, (result, first)) in results.iter_mut().zip(&mut first).enumerate() {
        fixed.set_compiled_quirks(quirks == 1);
        for n in 1..=8 {
            let seed = [0., -0.25, 0.];
            let outcome = fixed.inverse_or_seed(target, &seed, options(n, 0)).unwrap();
            if outcome.converged && *first == 0 {
                *first = n;
                let reached = fixed.forward(&outcome.joints).unwrap();
                assert!((reached.position - target.position).norm() < 1e-8);
            }
            assert_eq!(outcome.converged, *first != 0);
            result.extend(outcome.joints);
        }
    }
    compare(27, &results[1], 1e-8);
    assert_eq!(first[1], first[0] + 1);
    assert_eq!(results[0][3 * first[0] - 3..21], results[1][3 * first[0]..]);

    let mut turn = NumericalArm::new(&[Frame::IDENTITY; 2]).unwrap();
    turn.set_verbose(true);
    let target = turn.forward(&[2.4]).unwrap();
    let outcome = turn.inverse_or_seed(target, &[0.], options(3, 24)).unwrap();
    assert!(outcome.converged);
    // Both solvers stop at a residual below the tolerance of 1e-8.
    compare(26, &outcome.joints, 1e-8);
    compare(36, &sized(&print(&outcome.warnings)), 0.);
    assert!(turn
        .inverse_or_seed(target, &[0., 0.], options(3, 24))
        .is_err());
    assert!(turn.inverse_or_seed(target, &[0.], options(0, 0)).is_err());
}

fn times(path: &impl TrajectoryInterpolator) -> Vec<f64> {
    let (d, c) = (path.durations(), path.motion_times_cumulative());
    [
        &[path.total_motion_time(), d.len() as f64, c.len() as f64][..],
        d,
        c,
    ]
    .concat()
}

fn reject_times(path: &mut impl TrajectoryInterpolator) {
    let before = times(path);
    for bad in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(!path.set_total_motion_time(bad));
        assert!(!path.set_durations(&[1., bad, 1.]));
    }
    assert!(!path.set_durations(&[1., 1.]));
    assert_eq!(times(path), before);
}

#[test]
fn joint_space_setup_and_times() {
    let points = [vec![1., -2.], vec![4., 2.], vec![4., 0.], vec![2., 1.]];
    let next = [vec![0., 0.], vec![1., -1.], vec![3., 1.]];
    for quirks in [true, false] {
        let mut path = JointTrajectory::default();
        path.set_compiled_quirks(quirks);
        compare(40, &times(&path), 0.);
        assert_eq!(path.joints(), 0);
        assert!(path.setup(8., &points, TimeLaw::Poly345, None));
        let first = path.evaluate(2.5);
        assert!(path.set_total_motion_time(5.) && path.set_durations(&[1., 2., 3.]));
        // The setters leave the motion.
        assert_eq!(path.evaluate(2.5), first);
        let mut state = times(&path);
        for t in [0., 2.5, 5.5, 7.75] {
            state.extend(path.evaluate(t).unwrap());
        }
        compare(41, &state, 1e-12);
        reject_times(&mut path);
        assert!(!path.setup(2., &next, TimeLaw::Linear, Some(&[1., 0.5])));
        if quirks {
            assert!(!path.setup(2., &[vec![0.], vec![1.]], TimeLaw::Linear, None));
        }
        assert_eq!(path.evaluate(2.5), first);
        assert!(path.setup(2., &next, TimeLaw::Linear, Some(&[1.5, 0.5])));
        if quirks {
            let mut state = times(&path);
            for t in [0.5, 1.75, 5.5, 8.5, 9.75, 10.] {
                state.extend(path.evaluate(t).unwrap());
            }
            compare(42, &state, 1e-12);
        } else {
            // The motion is that of the new waypoints alone.
            let new = JointTrajectory::new(2., &next, TimeLaw::Linear, Some(&[1.5, 0.5])).unwrap();
            assert_eq!(times(&path), times(&new));
            assert!(path.cumulative().is_empty());
            for t in [0.5, 1.75] {
                assert_eq!(path.evaluate(t), new.evaluate(t));
            }
            assert!((path.evaluate(0.75).unwrap()[0] - 0.5).abs() < 1e-15);
        }
    }
}

#[test]
fn operation_space_functions_and_times() {
    let points = [
        Frame::IDENTITY,
        Frame::new(Vec3::X, Quat::new(0.8, 0.6, 0., 0.)),
        Frame::new(Vec3::new(1., 2., 0.), Quat::new(0.5, 0.5, 0.5, -0.5)),
        Frame::new(Vec3::new(1., 2., -2.), Quat::new(-0.6, 0., 0.8, 0.)),
    ];
    let mut path = PoseTrajectory::default();
    compare(50, &times(&path), 0.);
    assert!(path.positions().is_empty() && path.rotations().is_empty());
    assert!(path.evaluate(0.).is_none() && path.position_at(0.).is_none());
    assert!(path.rotation_at(0.).is_none() && path.parameter(0.).is_none());
    let laws = [
        (Position::Line, Rotation::BSpline1),
        (Position::BSpline2, Rotation::BSpline2),
        (Position::Bezier, Rotation::Squad),
    ];
    for (i, (position, rotation)) in laws.into_iter().enumerate() {
        let timing = [Timing::Single(TimeLaw::Poly345); 2];
        assert!(path.setup(5., &points, position, rotation, timing, None));
        let middle = path.evaluate(2.5);
        assert!(!path.setup(5., &points[..1], position, rotation, timing, None));
        if i == 0 {
            assert!(path.set_total_motion_time(7.) && path.set_durations(&[1., 2., 3.]));
            let mut state = times(&path);
            state.extend(path.positions().iter().flat_map(|p| [p.x, p.y, p.z]));
            state.extend(path.rotations().iter().flat_map(|q| [q.w, q.x, q.y, q.z]));
            compare(51, &state, 1e-12);
            reject_times(&mut path);
        }
        assert_eq!(path.evaluate(2.5), middle);
        let mut state = Vec::new();
        for t in [0., 0.75, 2.5, 3.25, 4.875] {
            let u = path.parameter(t).unwrap();
            let (p, q) = (path.position_at(u).unwrap(), path.rotation_at(u).unwrap());
            state.extend(seven(Frame {
                position: p,
                rotation: q,
            }));
        }
        compare(52 + i, &state, 1e-12);
        assert!(path.position_at(f64::NAN).is_none() && path.rotation_at(f64::NAN).is_none());
    }
}

#[test]
fn verbose_actuation_lines() {
    let make = |verbose| {
        let mut act = RobotActuation::new(
            1,
            Some("0 0.5\n0.5 1\n"),
            "0 1\n0.75 2\n1.5 1\n",
            None,
            true,
        )
        .unwrap();
        assert!(act.set_time_offsets(0.25, 0.5));
        act.set_verbose(verbose);
        act
    };
    for verbose in [true, false] {
        let mut act = make(verbose);
        let (mut lines, mut phases) = (String::new(), String::new());
        for i in 0..=24 {
            act.update(f64::from(i) / 8. + 1. / 3.).unwrap();
            if let Some(line) = act.message() {
                lines += &format!("{line}\n");
            }
            phases += &format!("{}\n", Phase::name(act.phase()));
        }
        compare(if verbose { 60 } else { 62 }, &sized(&lines), 0.);
        if verbose {
            for i in 0..5 {
                act.set_phase(Phase::from_index(i).unwrap());
                phases += &format!("{}\n", Phase::name(act.phase()));
            }
            compare(61, &text(&phases), 0.);
        }
    }
}
