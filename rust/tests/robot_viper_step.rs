//! Replays `robot-viper-step.csv`: the C++ `Viper` stepped in the air with
//! `Viper::Update` in the loop under the speed driver and DC motor control.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        rover::DriveMode,
        viper::{Meshes, Part, Viper, ViperError, Wheel, MAX_MOTOR_ANGLE},
    },
};
use std::f64::consts::PI;

const CSV: &str = include_str!("robot-viper-step.csv");
// The C++ BB solve converges: 10000 and 40000 iterations give positions
// within 1e-15 m, velocities within 1e-11 and accelerations within 1e-8 of
// the 20000 of the reference, and drive motor torques within 1e-8 N m. The
// Rust BB solve of the joint rows stops at a projected violation of 1e-10
// per row (`VELOCITY_TOLERANCE` of `joints.rs`), which the about 150 rows of
// the rover add up to a few 1e-10 m/s and rad/s: velocities hold to 1e-9,
// accelerations (velocity over the 1 ms step) to 1e-6 and the multipliers of
// the motor torques to 1e-6 N m. Positions integrate the velocities.
const POSITION: f64 = 1e-11;
const VELOCITY: f64 = 1e-9;
const ACCELERATION: f64 = 1e-6;
const TORQUE: f64 = 1e-6;
// The spring force is 800000 N/m times the length and 10000 N s/m times its
// rate: 800000 POSITION + 10000 VELOCITY.
const SPRING_FORCE: f64 = 2e-5;
const STEP: f64 = 1e-3;

const MESHES: Meshes = Meshes {
    chassis: include_str!("../../data/robot/viper/col/viper_chassis.obj"),
    wheel: include_str!("../../data/robot/viper/col/viper_wheel.obj"),
    upper_left: include_str!("../../data/robot/viper/col/viper_L_up_sus.obj"),
    upper_right: include_str!("../../data/robot/viper/col/viper_R_up_sus.obj"),
    lower_left: include_str!("../../data/robot/viper/col/viper_L_bt_sus.obj"),
    lower_right: include_str!("../../data/robot/viper/col/viper_R_bt_sus.obj"),
    upright_left: include_str!("../../data/robot/viper/col/viper_L_steer.obj"),
    upright_right: include_str!("../../data/robot/viper/col/viper_R_steer.obj"),
};

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn rover(variant: usize) -> Viper {
    let mode = if variant == 0 {
        Viper::speed_driver(0.05, PI)
    } else {
        let mut mode = Viper::dc_motor_control();
        if let DriveMode::DcMotor { stall_torque, .. } = &mut mode {
            stall_torque[1] = 450.;
        }
        mode
    };
    Viper::new(&MESHES, Vec3::new(0., 0., 0.5), Quat::IDENTITY, mode).unwrap()
}

// Inputs of the generator before the Update of `step`.
fn drive(robot: &mut Viper, variant: usize, step: usize) {
    if step >= 50 {
        assert!(robot
            .control_mut()
            .set_steering(if variant == 0 { 0.25 } else { -0.125 }));
    }
    if step >= 100 {
        assert!(robot.set_lifting(if variant == 0 { 0.0625 } else { -0.03125 }));
    }
}

struct Check {
    worst: [f64; 4],
    samples: usize,
}

impl Check {
    fn close(
        &mut self,
        class: usize,
        tolerance: f64,
        name: &str,
        actual: &[f64],
        expected: &[f64],
    ) {
        assert_eq!(actual.len(), expected.len(), "{name}");
        for (i, (a, b)) in actual.iter().zip(expected).enumerate() {
            let error = (a - b).abs();
            assert!(
                error.is_finite() && error <= tolerance,
                "{name} field {i}: {a} vs {b}"
            );
            self.worst[class] = self.worst[class].max(error);
        }
    }
}

fn v3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn same_sign(q: Quat, reference: &[f64]) -> [f64; 4] {
    let q = [q.w, q.x, q.y, q.z];
    let dot: f64 = q.iter().zip(reference).map(|(a, b)| a * b).sum();
    q.map(|v| if dot < 0. { -v } else { v })
}

fn part_of(body: usize) -> Part {
    if body == 0 {
        return Part::Chassis;
    }
    let wheel = Wheel::ALL[(body - 1) / 4];
    [
        Part::Wheel(wheel),
        Part::UpperArm(wheel),
        Part::LowerArm(wheel),
        Part::Upright(wheel),
    ][(body - 1) % 4]
}

fn replay(variant: usize, check: &mut Check) {
    let all = rows();
    let mut robot = rover(variant);
    // The table holds the compiled angle motors, one step late.
    robot.set_compiled_quirks(true);
    for step in 0..200 {
        drive(&mut robot, variant, step);
        robot.step(STEP).unwrap();
        for v in all
            .iter()
            .filter(|v| v[0] == 0. && v[1] == variant as f64 && v[2] == step as f64)
        {
            let body = v[3] as usize;
            let name = format!("variant {variant} step {step} body {body}");
            let m = if body < 17 {
                robot.set_compiled_quirks(false);
                let m = robot.part_motion(part_of(body)).unwrap();
                robot.set_compiled_quirks(true);
                m
            } else {
                robot.steering_rod_motion(Wheel::ALL[body - 17]).unwrap()
            };
            check.close(0, POSITION, &name, &v3(m.frame.position), &v[4..7]);
            check.close(
                0,
                POSITION,
                &name,
                &same_sign(m.frame.rotation, &v[7..11]),
                &v[7..11],
            );
            check.close(1, VELOCITY, &name, &v3(m.velocity), &v[11..14]);
            check.close(1, VELOCITY, &name, &v3(m.angular_velocity), &v[14..17]);
            check.close(2, ACCELERATION, &name, &v3(m.acceleration), &v[23..26]);
            check.close(
                2,
                ACCELERATION,
                &name,
                &v3(m.angular_acceleration),
                &v[26..29],
            );
            if body < 17 {
                let stale = robot.part_motion(part_of(body)).unwrap();
                check.close(2, ACCELERATION, &name, &v3(stale.acceleration), &v[17..20]);
                check.close(
                    2,
                    ACCELERATION,
                    &name,
                    &v3(stale.angular_acceleration),
                    &v[20..23],
                );
                assert_eq!(stale.velocity, m.velocity);
            }
            check.samples += 1;
        }
        for v in all
            .iter()
            .filter(|v| v[0] == 1. && v[1] == variant as f64 && v[2] == step as f64)
        {
            let wheel = Wheel::ALL[v[3] as usize];
            let name = format!("variant {variant} step {step} wheel {}", v[3]);
            check.close(
                3,
                TORQUE,
                &name,
                &v3(robot.wheel_contact_force(wheel)),
                &v[4..7],
            );
            check.close(
                3,
                TORQUE,
                &name,
                &v3(robot.wheel_contact_torque(wheel)),
                &v[7..10],
            );
            check.close(
                3,
                TORQUE,
                &name,
                &v3(robot.wheel_applied_force(wheel).unwrap()),
                &v[10..13],
            );
            check.close(
                3,
                TORQUE,
                &name,
                &v3(robot.wheel_applied_torque(wheel).unwrap()),
                &v[13..16],
            );
            check.close(
                3,
                TORQUE,
                &name,
                &[robot.wheel_traction_torque(wheel)],
                &v[16..17],
            );
            check.close(
                1,
                VELOCITY,
                &name,
                &[robot.shaft_speeds()[wheel as usize]],
                &v[17..18],
            );
            check.close(3, TORQUE, &name, &[robot.shaft_load(wheel)], &v[18..19]);
            check.close(
                0,
                POSITION,
                &name,
                &[robot.steer_motor_angle(wheel)],
                &v[19..20],
            );
            let (angle, rate) = (
                robot.drive_motor_angle(wheel).unwrap_or(0.),
                robot.drive_motor_rate(wheel).unwrap_or(0.),
            );
            check.close(0, POSITION, &name, &[angle], &v[20..21]);
            check.close(1, VELOCITY, &name, &[rate], &v[21..22]);
            let spring = robot.spring_state(wheel).unwrap();
            check.close(0, POSITION, &name, &[spring.length], &v[22..23]);
            check.close(3, SPRING_FORCE, &name, &[spring.force], &v[23..24]);
            check.samples += 1;
        }
    }
}

#[test]
fn replays_the_rover_stepped_with_the_speed_driver() {
    let mut check = Check {
        worst: [0.; 4],
        samples: 0,
    };
    replay(0, &mut check);
    println!(
        "robot-viper-step speed: {} samples, largest errors {:?}",
        check.samples, check.worst
    );
}

#[test]
fn replays_the_rover_stepped_under_dc_motor_control() {
    let mut check = Check {
        worst: [0.; 4],
        samples: 0,
    };
    replay(1, &mut check);
    println!(
        "robot-viper-step dc: {} samples, largest errors {:?}",
        check.samples, check.worst
    );
}

#[test]
fn rejects_a_bad_step_and_keeps_the_state() {
    let mut robot = rover(0);
    robot.step(STEP).unwrap();
    let before = robot.system().bodies().to_vec();
    let time = robot.time();
    let speeds = robot.shaft_speeds();
    for dt in [0., -STEP, f64::NAN, f64::INFINITY] {
        assert_eq!(robot.step(dt), Err(ViperError::Step));
    }
    // A lift angle beyond the motor range is refused at the step, the driver
    // update included.
    assert!(robot.set_lifting(MAX_MOTOR_ANGLE + 0.5));
    assert_eq!(robot.step(STEP), Err(ViperError::Step));
    assert_eq!(robot.time(), time);
    assert_eq!(robot.shaft_speeds(), speeds);
    for (a, b) in robot.system().bodies().iter().zip(&before) {
        assert_eq!(
            (a.position, a.velocity, a.orientation),
            (b.position, b.velocity, b.orientation)
        );
    }
    assert!(robot.set_lifting(0.) && robot.step(STEP).is_ok());
    assert!(robot.time() > time);
}

#[test]
fn reports_the_motor_handles_of_each_mode() {
    let speed = rover(0);
    let dc = rover(1);
    for wheel in Wheel::ALL {
        assert_eq!(speed.drive_motor_angle(wheel), Some(0.));
        assert_eq!(dc.drive_motor_angle(wheel), None);
        assert_eq!(dc.drive_motor_rate(wheel), None);
        assert_eq!(dc.wheel_traction_torque(wheel), 0.);
        assert_eq!(speed.wheel_contact_force(wheel), Vec3::ZERO);
        let spring = speed.spring_state(wheel).unwrap();
        assert!(
            (spring.length - speed.links()[7 * wheel as usize + 6].rest_length()).abs() < 1e-15
        );
    }
    assert_eq!(speed.body_index(Part::Upright(Wheel::RightBack)), 16);
    assert_eq!(speed.steering_rod_index(Wheel::LeftFront), 17);
}

#[test]
fn steps_at_the_steering_limit_with_the_suspension_lifted() {
    // The default solve must not fail on the redundant suspension loops at
    // the 30 degree steering limit with the suspension lifted.
    for variant in [0, 1] {
        let mut robot = rover(variant);
        assert!(robot.control_mut().set_steering(PI / 6.));
        assert!(robot.set_lifting(0.3));
        for step in 0..500 {
            assert_eq!(robot.step(STEP), Ok(()), "variant {variant} step {step}");
        }
        let lift = robot.lift_motor_angle(Wheel::LeftFront);
        assert!((lift - 0.3).abs() < 1e-6, "lift {lift}");
    }
}
