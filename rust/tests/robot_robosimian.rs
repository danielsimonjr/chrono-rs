//! Replays `robot-robosimian.csv`: the parts, the links and the masses of the
//! C++ `RoboSimian`.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        robosimian::{ActuationMode, DriverCallback, JointKind, Limb, RoboSimian, MOTORS},
        Phase, RobotActuation,
    },
};

const CSV: &str = include_str!("robot-robosimian.csv");
// Frame products, a principal decomposition and its inverse: closed-form arithmetic.
const TOLERANCE: f64 = 1e-12;

fn rows(kind: f64, variant: f64) -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|line| {
            line.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|v| v[0] == kind && v[1] == variant)
        .collect()
}

fn same_sign(q: Quat, reference: &[f64]) -> [f64; 4] {
    let q = [q.w, q.x, q.y, q.z];
    let dot: f64 = q.iter().zip(reference).map(|(a, b)| a * b).sum();
    q.map(|v| if dot < 0. { -v } else { v })
}

fn close(name: &str, actual: &[f64], expected: &[f64], worst: &mut f64) {
    assert_eq!(actual.len(), expected.len(), "{name}");
    for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
        *worst = worst.max((a - b).abs());
        assert!((a - b).abs() < TOLERANCE, "{name} field {i}: {a} vs {b}");
    }
}

fn variant(index: usize) -> RoboSimian {
    if index == 0 {
        let rotation = Quat::from_axis_angle(Vec3::Z, 0.75) * Quat::from_axis_angle(Vec3::X, 0.125);
        RoboSimian::new(
            Vec3::new(0.25, -0.5, 0.75),
            rotation,
            true,
            ActuationMode::Speed,
        )
        .unwrap()
    } else {
        let rotation = Quat::from_axis_angle(Vec3::Y, -0.25) * Quat::from_axis_angle(Vec3::Z, 2.5);
        RoboSimian::new(
            Vec3::new(-1., 2., 0.5),
            rotation,
            false,
            ActuationMode::Angle,
        )
        .unwrap()
    }
}

#[test]
fn parts_links_and_masses_match_the_cpp_assembly() {
    let mut worst = 0f64;
    let mut samples = 0;
    for index in 0..2 {
        let robot = variant(index);
        let v = index as f64;
        let parts = rows(0., v);
        assert_eq!(parts.len(), robot.parts().len());
        for (row, part) in parts.iter().zip(robot.parts()) {
            let r = part.reference;
            let mut actual = vec![part.mass, r.position.x, r.position.y, r.position.z];
            actual.extend(same_sign(r.rotation, &row[7..11]));
            actual.extend([part.com.x, part.com.y, part.com.z]);
            actual.extend(part.inertia);
            close(
                &format!("part {} of variant {index}", row[2]),
                &actual,
                &row[3..],
                &mut worst,
            );
            samples += 1;
        }
        let links = rows(1., v);
        assert_eq!(links.len(), robot.joints().len());
        for (row, joint) in links.iter().zip(robot.joints()) {
            let kind = match joint.kind {
                JointKind::Lock => 0.,
                JointKind::SpeedMotor => 2.,
                JointKind::AngleMotor => 3.,
            };
            assert_eq!(
                [kind, joint.first as f64, joint.second as f64],
                [row[3], row[4], row[5]]
            );
            let p = joint.frame.position;
            let mut actual = vec![p.x, p.y, p.z];
            actual.extend(same_sign(joint.frame.rotation, &row[9..13]));
            close(
                &format!("link {} of variant {index}", row[2]),
                &actual,
                &row[6..],
                &mut worst,
            );
            samples += 1;
        }
        let masses = &rows(2., v)[0];
        let mut actual = vec![if index == 0 { robot.mass() } else { -1. }];
        actual.extend(Limb::ALL.map(|limb| robot.limb_mass(limb)));
        close("masses", &actual, &masses[2..], &mut worst);
        samples += 1;
    }
    assert_eq!(samples, 42 + 41 + 41 + 40 + 2);
    println!("assembly samples {samples}, largest error {worst:e}");
}

#[test]
fn names_and_indices_follow_the_cpp_order() {
    let robot = variant(0);
    let names = robot.part_names();
    assert_eq!(names[0], "chassis_body");
    assert_eq!(names[1], "sled_body");
    assert_eq!(names[2], "limb1_link1_body");
    assert_eq!(names[41], "limb4_link8_body");
    assert_eq!(robot.wheel_body(Limb::RearLeft), 31);
    let joint = &robot.joints()[1 + 10 * 2 + 9];
    assert_eq!(
        (joint.name, joint.limb, joint.kind),
        ("joint8", Some(Limb::RearLeft), JointKind::SpeedMotor)
    );
    assert_eq!(robot.joints()[1].first, 0, "joint1 hangs on the chassis");
}

const START: &str = include_str!("../../data/robot/robosimian/actuation/driving_start.txt");
const CYCLE: &str = include_str!("../../data/robot/robosimian/actuation/driving_cycle.txt");
const STOP: &str = include_str!("../../data/robot/robosimian/actuation/driving_stop.txt");

fn driven(mode: ActuationMode) -> RoboSimian {
    let mut robot = RoboSimian::new(Vec3::new(0., 0., 1.), Quat::IDENTITY, true, mode).unwrap();
    let mut driver = RobotActuation::new(MOTORS, Some(START), CYCLE, Some(STOP), true).unwrap();
    assert!(driver.set_time_offsets(1.0, 0.5));
    robot.set_driver(driver).unwrap();
    robot
}

#[test]
fn driver_setpoints_match_the_cpp_over_all_phases() {
    // Linear interpolation of the tables and backward differences over 5 ms.
    const DRIVER_TOLERANCE: f64 = 1e-11;
    let mut worst = 0f64;
    let mut samples = 0;
    let mut phases = [false; 5];
    for (variant, mode) in [(2., ActuationMode::Speed), (3., ActuationMode::Angle)] {
        let mut robot = driven(mode);
        robot.set_compiled_quirks(true);
        for row in rows(3., variant) {
            if row[2] == 700. {
                assert!(robot.set_phase(Phase::Stop));
            }
            robot.update_actuation(row[3], 0.005).unwrap();
            let phase = robot.driver().unwrap().phase();
            assert_eq!(phase.index() as f64, row[4], "phase at step {}", row[2]);
            phases[phase.index()] = true;
            let mut actual = Vec::with_capacity(64);
            for limb in Limb::ALL {
                actual.extend(robot.motor_actuations(limb).into_iter().flatten());
            }
            for (i, (a, b)) in actual.iter().zip(&row[5..]).enumerate() {
                worst = worst.max((a - b).abs());
                assert!(
                    (a - b).abs() < DRIVER_TOLERANCE,
                    "variant {variant} step {} value {i}: {a} vs {b}",
                    row[2]
                );
            }
            assert_eq!(actual.len(), row.len() - 5);
            samples += 1;
        }
    }
    assert_eq!(samples, 1600);
    assert_eq!(phases, [true; 5]);
    println!("driver samples {samples}, largest error {worst:e}");
}

#[test]
fn rejected_actuation_keeps_the_state() {
    let mut robot = driven(ActuationMode::Angle);
    robot.update_actuation(0.5, 0.01).unwrap();
    let before = robot.motor_functions();
    let phase = robot.driver().unwrap().phase();
    assert!(robot.update_actuation(f64::NAN, 0.01).is_err());
    assert!(robot.update_actuation(0.6, 0.).is_err());
    assert!(robot.update_actuation(0.6, f64::INFINITY).is_err());
    assert!(robot.activate(Limb::RearLeft, 8, 0.6, 1.).is_err());
    assert!(robot.activate(Limb::RearLeft, 2, 0.6, f64::NAN).is_err());
    let mut values = [0.25; 8];
    values[7] = f64::INFINITY;
    assert!(robot.activate_limb(Limb::FrontLeft, 0.6, &values).is_err());
    // A step of 1e-320 s makes the backward difference overflow.
    let smallest = 0.5 + f64::EPSILON * 0.25;
    assert!(robot
        .activate(Limb::FrontLeft, 0, smallest.max(0.5000000000000001), 1e300)
        .is_err());
    assert_eq!(robot.motor_functions(), before);
    assert_eq!(robot.driver().unwrap().phase(), phase);
    let wrong = RobotActuation::new(
        8,
        None,
        "0 1 2 3 4 5 6 7 8\n1 1 2 3 4 5 6 7 8\n",
        None,
        false,
    )
    .unwrap();
    assert!(robot.set_driver(wrong).is_err());
    assert_eq!(robot.driver().unwrap().motors(), MOTORS);
    // Activate stores the negative value; the derivative is a backward difference.
    robot.activate(Limb::FrontRight, 3, 1.0, 0.5).unwrap();
    let [value, rate] = robot.motor_actuations(Limb::FrontRight)[3];
    assert_eq!(value, -0.5);
    assert!((rate - (-0.5 - before[3][0]) / 0.5).abs() < 1e-15);
}

#[test]
fn angle_mode_integrates_the_wheel_speed() {
    // In the cycle table the wheel speed (every eighth column) is nonzero; the angle
    // actuation is the running sum of speed * step, negated by Activate.
    let mut speed = driven(ActuationMode::Speed);
    let mut angle = driven(ActuationMode::Angle);
    let mut sum = [0.; 4];
    for k in 0..400 {
        let t = k as f64 * 0.01;
        speed.update_actuation(t, 0.01).unwrap();
        angle.update_actuation(t, 0.01).unwrap();
        for limb in Limb::ALL {
            let w = -speed.motor_actuations(limb)[7][0];
            sum[limb as usize] += w * 0.01;
            let a = -angle.motor_actuations(limb)[7][0];
            assert!((a - sum[limb as usize]).abs() < 1e-12);
            assert_eq!(
                angle.motor_actuations(limb)[0],
                speed.motor_actuations(limb)[0]
            );
        }
    }
    assert!(sum.iter().all(|s| s.abs() > 0.1), "{sum:?}");
}

#[test]
fn callback_records_the_cycle_start() {
    let mut callback = DriverCallback::default();
    callback.on_phase_change(Phase::Start, Phase::Cycle, 1.5, 2.0);
    callback.on_phase_change(Phase::Cycle, Phase::Cycle, 9.0, 3.0);
    assert_eq!((callback.start_x, callback.start_time), (1.5, 2.0));
    assert_eq!(callback.distance(2.5), 1.0);
    assert_eq!(callback.duration(4.0), 2.0);
    assert_eq!(callback.average_speed(2.5, 4.0), Some(0.5));
    assert_eq!(callback.average_speed(2.5, 2.0), None);
    callback.on_phase_change(Phase::Hold, Phase::Start, 7.0, 5.0);
    assert_eq!(callback.start_x, 1.5);
}
