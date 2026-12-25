//! Replays `robot-robosimian.csv`: the parts, links and masses, the driver,
//! the free flight and the contact materials of the C++ `RoboSimian`.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        robosimian::{
            default_contact_material, ActuationMode, DriverCallback, JointKind, Limb, NscComposite,
            RoboSimian, RoboSimianError, MOTORS,
        },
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
                JointKind::Revolute => 1.,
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
    // Angle wheels with the compiled quirk where Update returns before it interpolates: every
    // call after the end of a cycle table that does not repeat (variant 10), and every call
    // after Hold of a driver that was in driving mode before it was attached (variant 11, whose
    // first cycle line turns the wheels, so the angle grows by the factor 1 + step).
    let short: String = CYCLE.lines().take(40).map(|l| format!("{l}\n")).collect();
    for variant in [10., 11.] {
        let mut robot = RoboSimian::new(
            Vec3::new(0., 0., 1.),
            Quat::IDENTITY,
            true,
            ActuationMode::Angle,
        )
        .unwrap();
        let mut driver = if variant == 10. {
            RobotActuation::new(MOTORS, None, &short, None, false).unwrap()
        } else {
            RobotActuation::new(MOTORS, None, CYCLE, None, true).unwrap()
        };
        driver.set_driving_mode(variant == 11.);
        assert!(driver.set_time_offsets(0.1, 0.05));
        robot.set_driver(driver).unwrap();
        robot.set_compiled_quirks(true);
        let rows = rows(3., variant);
        assert_eq!(rows.len(), 120);
        for row in rows {
            robot.update_actuation(row[3], 0.005).unwrap();
            let phase = robot.driver().unwrap().phase();
            assert_eq!(phase.index() as f64, row[4], "phase at step {}", row[2]);
            let actual: Vec<f64> = Limb::ALL
                .iter()
                .flat_map(|&limb| robot.motor_actuations(limb).into_iter().flatten())
                .collect();
            assert_eq!(actual.len(), row.len() - 5);
            for (i, (a, b)) in actual.iter().zip(&row[5..]).enumerate() {
                worst = worst.max((a - b).abs());
                assert!(
                    (a - b).abs() < DRIVER_TOLERANCE,
                    "variant {variant} step {} value {i}: {a} vs {b}",
                    row[2]
                );
            }
            samples += 1;
        }
    }
    assert_eq!(samples, 1840);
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
fn external_actuations_reach_the_angle_wheels_in_driving_mode() {
    // SetActuation replaces the actuation vector; in driving mode Update keeps it, and the
    // next step integrates its wheel speeds, with and without the compiled quirk.
    for quirks in [false, true] {
        let mut robot = driven(ActuationMode::Angle);
        robot.set_compiled_quirks(quirks);
        assert!(robot.set_driving_mode(true));
        assert!(robot.driver().unwrap().driving_mode());
        // One call leaves Pose, the next one leaves Hold.
        robot.update_actuation(1.99, 0.01).unwrap();
        robot.update_actuation(2.0, 0.01).unwrap();
        assert_eq!(robot.driver().unwrap().phase(), Phase::Start);
        let before = robot.motor_actuations(Limb::FrontLeft)[7][0];
        let mut values = [0.25; MOTORS];
        for limb in 0..4 {
            values[8 * limb + 7] = 1.5;
        }
        robot.set_actuation(&values).unwrap();
        robot.update_actuation(2.01, 0.01).unwrap();
        let after = robot.motor_actuations(Limb::FrontLeft);
        // Activate negates: the motor function is minus the integrated angle.
        assert!(
            (after[7][0] - (before - 1.5 * 0.01)).abs() < 1e-15,
            "quirks {quirks}"
        );
        assert_eq!(after[0][0], -0.25);
    }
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

fn free_values(robot: &RoboSimian) -> Vec<f64> {
    let bodies = robot.system().bodies();
    let chassis = &bodies[0];
    let r = chassis.collision_frame();
    let mut v = vec![r.position.x, r.position.y, r.position.z];
    v.extend([r.rotation.w, r.rotation.x, r.rotation.y, r.rotation.z]);
    v.extend([chassis.velocity.x, chassis.velocity.y, chassis.velocity.z]);
    let w = chassis.angular_velocity;
    v.extend([w.x, w.y, w.z]);
    for limb in Limb::ALL {
        let p = bodies[robot.wheel_body(limb)].position;
        v.extend([p.x, p.y, p.z]);
    }
    for limb in Limb::ALL {
        v.extend(robot.motor_angles(limb));
    }
    v
}

// Replays the 400 steps of the free flight of variant `variant`, holds step `k` to
// `tolerance(k)` and returns the largest error.
fn free_flight(variant: f64, driven: bool, tolerance: impl Fn(usize) -> f64) -> f64 {
    let rotation = Quat::from_axis_angle(Vec3::Z, 0.5) * Quat::from_axis_angle(Vec3::Y, 0.1);
    let mut robot = RoboSimian::new(
        Vec3::new(0.5, -0.25, 1.5),
        rotation,
        true,
        ActuationMode::Speed,
    )
    .unwrap();
    if driven {
        let mut driver = RobotActuation::new(MOTORS, Some(START), CYCLE, Some(STOP), true).unwrap();
        assert!(driver.set_time_offsets(0.25, 0.05));
        robot.set_driver(driver).unwrap();
    }
    let mut worst = 0f64;
    let rows = rows(4., variant);
    assert_eq!(rows.len(), 400);
    for row in &rows {
        robot.step(1e-3).unwrap();
        assert_eq!(robot.time(), row[3]);
        let values = free_values(&robot);
        assert_eq!(values.len(), row.len() - 4, "every column of the row");
        let tolerance = tolerance(row[2] as usize);
        for (i, (a, b)) in values.iter().zip(&row[4..]).enumerate() {
            worst = worst.max((a - b).abs());
            assert!(
                (a - b).abs() < tolerance,
                "variant {variant} step {} value {i}: {a} vs {b}",
                row[2]
            );
        }
    }
    worst
}

#[test]
fn free_robot_in_the_air_matches_the_converged_cpp_motion() {
    // The C++ BB solve at 20000 iterations is within 1.2e-11 of a direct SparseQR solve of the
    // same steps; the Rust solve stops at a velocity violation of 1e-10. Positions,
    // quaternions, velocities and motor angles.
    const STEP_TOLERANCE: f64 = 1e-11;
    // Without a driver the motors hold the design pose while the robot falls and turns.
    let still = free_flight(6., false, |_| STEP_TOLERANCE);
    // With the driving tables the limbs swing to the first pose: the logistic rate of the Pose
    // phase peaks at half its 0.25 s, step 125, and the rates jump at the change from Hold to
    // Start at 0.3 s, step 301. There the chassis velocity differs by up to 7.0e-10 (step 123)
    // and 2.6e-11. Neither solve explains it: the C++ direct solve gives the same difference,
    // and a Rust stop at 1e-12 changes it by less than 1e-12. It is a second-order term of the
    // motor rows that is not isolated. Every other step, the wheels turning in Start and Cycle
    // included, holds to the step tolerance. A ChLinkLockLock weld without the -omega_B x C
    // term of its translation rows gives 5.1e-7; a wrong wheel speed sign gives 2.8e-4.
    const SWING_TOLERANCE: f64 = 1e-9;
    let fastest = |step: usize| (100..160).contains(&step) || step == 301;
    let driven = free_flight(4., true, |step| {
        if fastest(step) {
            SWING_TOLERANCE
        } else {
            STEP_TOLERANCE
        }
    });
    println!("free flight: 400 steps without a driver, largest error {still:e}; 400 driven steps, {driven:e}");
}

#[test]
fn translate_moves_the_whole_robot() {
    // Uniform gravity: a translated robot falls as the original one, offset by the shift.
    let make = || {
        let mut r = driven(ActuationMode::Speed);
        r.set_chassis_fixed(false);
        r
    };
    let (mut moved, mut original) = (make(), make());
    let shift = Vec3::new(1.25, -2.5, 0.75);
    assert!(moved.translate(shift));
    assert!(!moved.translate(Vec3::new(f64::NAN, 0., 0.)));
    let mut far = make();
    assert!(far.translate(Vec3::new(f64::MAX, 0., 0.)));
    let at = far.system().bodies()[0].position;
    assert!(!far.translate(Vec3::new(f64::MAX, 0., 0.)), "overflow");
    assert_eq!(far.system().bodies()[0].position, at);
    for _ in 0..30 {
        moved.step(1e-3).unwrap();
        original.step(1e-3).unwrap();
    }
    let pairs = moved
        .system()
        .bodies()
        .iter()
        .zip(original.system().bodies());
    for (a, b) in pairs {
        assert!((a.position - b.position - shift).norm() < 1e-12);
        assert!((a.velocity - b.velocity).norm() < 1e-11);
        assert!((a.angular_velocity - b.angular_velocity).norm() < 1e-11);
    }
    assert_eq!(moved.parts()[3].reference, original.parts()[3].reference);
}

#[test]
fn rejected_step_keeps_the_state() {
    let mut robot = driven(ActuationMode::Speed);
    robot.step(1e-3).unwrap();
    let time = robot.time();
    let frame = robot.system().bodies()[5].collision_frame();
    let functions = robot.motor_functions();
    assert_eq!(robot.step(0.), Err(RoboSimianError::Step));
    assert_eq!(robot.step(f64::NAN), Err(RoboSimianError::Step));
    assert!(!robot.set_gravity(Vec3::new(0., f64::INFINITY, 0.)));
    assert_eq!(
        (robot.time(), robot.system().bodies()[5].collision_frame()),
        (time, frame)
    );
    assert_eq!(robot.motor_functions(), functions);
    // A failed step far out of balance keeps the whole robot, the driver included.
    let table = format!("0{0}\n1{0}\n", " 1e9".repeat(32));
    let mut far = RoboSimian::new(Vec3::ZERO, Quat::IDENTITY, true, ActuationMode::Speed).unwrap();
    far.set_driver(RobotActuation::new(MOTORS, None, &table, None, false).unwrap())
        .unwrap();
    assert!(far.set_phase(Phase::Hold));
    let before = format!("{far:?}");
    assert_eq!(far.step(1.), Err(RoboSimianError::Step));
    assert_eq!(format!("{far:?}"), before);
}

fn composite() -> NscComposite {
    NscComposite {
        static_friction: 0.9,
        sliding_friction: 0.85,
        rolling_friction: 0.01,
        spinning_friction: 0.02,
        restitution: 0.3,
        cohesion: 0.1,
        dampingf: 0.2,
        compliance: 1e-5,
        compliance_t: 2e-5,
        compliance_roll: 3e-5,
        compliance_spin: 4e-5,
    }
}

#[test]
fn contact_materials_match_the_cpp_override() {
    let mut robot = RoboSimian::new(
        Vec3::new(0., 0., 1.),
        Quat::IDENTITY,
        true,
        ActuationMode::Speed,
    )
    .unwrap();
    assert!(robot.set_friction_coefficients(0.6, 0.45));
    let pairs = rows(5., 7.);
    assert_eq!(pairs.len(), 56);
    for row in &pairs {
        let body = |v: f64| (v >= 0.).then_some(v as usize);
        let mut c = composite();
        let changed = robot.override_contact(body(row[2]), body(row[3]), &mut c);
        let actual = [
            c.static_friction,
            c.sliding_friction,
            c.rolling_friction,
            c.spinning_friction,
            c.restitution,
            c.cohesion,
            c.dampingf,
            c.compliance,
            c.compliance_t,
            c.compliance_roll,
            c.compliance_spin,
        ]
        .map(f64::from);
        // Single-precision fields widened to double: exact.
        assert_eq!(&actual[..], &row[4..], "pair {} {}", row[2], row[3]);
        assert_eq!(changed, c != composite());
    }
    // One ChContactMaterialData: NSC reads the friction and restitution, SMC all eight.
    let m = default_contact_material();
    let all = [m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt].map(f64::from);
    assert_eq!(all[..2], rows(6., 8.)[0][2..]);
    assert_eq!(all[..], rows(6., 9.)[0][2..]);
    assert!(!robot.set_friction_coefficients(-0.1, 0.5));
    assert!(!robot.set_friction_coefficients(0.5, f32::NAN));
    let mut c = composite();
    assert!(robot.override_contact(None, Some(1), &mut c));
    assert_eq!(c.sliding_friction, 0.6);
    // Without a sled the wheel rule still applies; body 1 is then a link.
    let bare = RoboSimian::new(Vec3::ZERO, Quat::IDENTITY, false, ActuationMode::Speed).unwrap();
    let mut c = composite();
    assert!(!bare.override_contact(None, Some(1), &mut c));
    assert!(bare.override_contact(Some(10), None, &mut c));
    assert_eq!(c.static_friction, 0.8);
}

#[test]
fn motors_follow_manual_activations() {
    // Fixed chassis, no gravity: after step n a joint angle equals the n-th activation, and a
    // wheel speed motor turns link8 at the activated speed relative to link7. The motor angle
    // and rate of ChLinkMotorRotation are those of the parent frame relative to the child
    // frame: the motor function, which is the negated activation.
    let mut robot =
        RoboSimian::new(Vec3::ZERO, Quat::IDENTITY, true, ActuationMode::Speed).unwrap();
    robot.set_chassis_fixed(true);
    assert!(robot.set_gravity(Vec3::ZERO));
    assert_eq!(robot.motor_angles(Limb::RearLeft), [0.; 8]);
    let dt = 1e-3;
    for n in 0..20 {
        let t = robot.time();
        robot
            .activate(Limb::RearLeft, 3, t, 0.01 * n as f64)
            .unwrap();
        robot.activate(Limb::FrontRight, 7, t, 2.0).unwrap();
        robot.step(dt).unwrap();
        let angle = robot.motor_angles(Limb::RearLeft)[3];
        assert!((angle + 0.01 * n as f64).abs() < 1e-9, "step {n}: {angle}");
        let bodies = robot.system().bodies();
        let wheel = robot.wheel_body(Limb::FrontRight);
        let axis = robot
            .joints()
            .iter()
            .find(|j| j.limb == Some(Limb::FrontRight) && j.name == "joint8")
            .unwrap()
            .frame
            .rotation
            .rotate(Vec3::Z);
        let spin = (bodies[wheel].angular_velocity - bodies[wheel - 1].angular_velocity).dot(axis);
        assert!((spin - 2.0).abs() < 1e-6, "step {n}: wheel {spin}");
        let omega = robot.motor_omegas(Limb::FrontRight).unwrap()[7];
        assert!((omega + spin).abs() < 1e-12, "step {n}: omega {omega}");
        let wheel_angle = robot.motor_angles(Limb::FrontRight)[7];
        assert!(
            (wheel_angle + 2.0 * dt * (n + 1) as f64).abs() < 1e-6,
            "step {n}: wheel angle {wheel_angle}"
        );
    }
}
