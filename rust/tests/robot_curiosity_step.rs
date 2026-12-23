//! Replays `robot-curiosity-step.csv`: the C++ `Curiosity` stepped in the
//! air with `Curiosity::Update` in the loop under the speed driver and DC
//! motor control.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        curiosity::{Chassis, Curiosity, CuriosityError, Meshes, Part, Side, Wheel},
        rover::DriveMode,
        viper,
    },
};
use std::f64::consts::PI;

const CSV: &str = include_str!("robot-curiosity-step.csv");
// The C++ ChSolverBB solve of the redundant differential loops stalls at
// 2000 iterations: 4096, 20000 and 80000 iterations differ from it by up to
// 8.2e-11 m in positions, 4.6e-8 in velocities (5.7e-8 rad/s in shaft
// speeds), 6.8e-5 in accelerations, 2.8e-9 in applied loads, 2.3e-5 N m in
// drive motor torques and 8.3e-12 N m in shaft loads. The Rust ChSolverBB
// takes the same 2000 iterations; the tolerances are 1.2 to 2.3 times those
// spreads.
const POSITION: f64 = 1e-10;
const VELOCITY: f64 = 1.3e-7;
const ACCELERATION: f64 = 1.5e-4;
const APPLIED: f64 = 6e-9;
const TRACTION: f64 = 5.2e-5;
const SHAFT_LOAD: f64 = 1.6e-11;
const STEP: f64 = 1e-3;

const MESHES: Meshes = Meshes {
    rocker_left: include_str!("../../data/robot/curiosity/col/curiosity_F_L_arm.obj"),
    rocker_right: include_str!("../../data/robot/curiosity/col/curiosity_F_R_arm.obj"),
    bogie_left: include_str!("../../data/robot/curiosity/col/curiosity_B_L_arm.obj"),
    bogie_right: include_str!("../../data/robot/curiosity/col/curiosity_B_R_arm.obj"),
    balancer: include_str!("../../data/robot/curiosity/col/curiosity_balancer.obj"),
    bar_left: include_str!("../../data/robot/curiosity/col/curiosity_bar_L.obj"),
    bar_right: include_str!("../../data/robot/curiosity/col/curiosity_bar_R.obj"),
};

fn rows() -> Vec<Vec<f64>> {
    CSV.lines()
        .map(|line| line.split(',').map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn rover(variant: usize) -> Curiosity {
    let mode = if variant == 0 {
        Curiosity::speed_driver(0.05, PI)
    } else {
        let mut mode = Curiosity::dc_motor_control();
        if let DriveMode::DcMotor { stall_torque, .. } = &mut mode {
            stall_torque[1] = 450.;
        }
        mode
    };
    let at = Vec3::new(0., 0., 0.5);
    Curiosity::new(&MESHES, Chassis::FullRover, at, Quat::IDENTITY, mode).unwrap()
}

// Inputs of the generator before the Update of `step`.
fn drive(robot: &mut Curiosity, variant: usize, step: usize) {
    if step == 50 {
        let angle = if variant == 0 { 0.25 } else { -0.125 };
        assert!(robot.control_mut().set_steering(angle));
    }
    if step == 100 {
        if variant == 0 {
            assert!(robot.set_steering(1.6, Wheel::LeftFront));
            assert!(robot.set_steering(-0.5, Wheel::RightFront));
        } else {
            assert!(robot.set_steering(-1.7, Wheel::RightFront));
        }
    }
}

struct Check {
    worst: [f64; 6],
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

fn replay(variant: usize, check: &mut Check) {
    let all = rows();
    let mut robot = rover(variant);
    let at = |kind: f64, step: usize| {
        all.iter()
            .filter(move |v| v[0] == kind && v[1] == variant as f64 && v[2] == step as f64)
    };
    for step in 0..200 {
        drive(&mut robot, variant, step);
        robot.step(STEP).unwrap();
        for v in at(0., step) {
            let part = Part::from_index(v[3] as usize).unwrap();
            let name = format!("variant {variant} step {step} {part:?}");
            let m = robot.part_motion(part).unwrap();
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
            robot.set_compiled_quirks(true);
            let stale = robot.part_motion(part).unwrap();
            robot.set_compiled_quirks(false);
            check.close(2, ACCELERATION, &name, &v3(stale.acceleration), &v[17..20]);
            check.close(
                2,
                ACCELERATION,
                &name,
                &v3(stale.angular_acceleration),
                &v[20..23],
            );
            check.samples += 1;
        }
        for v in at(1., step) {
            let wheel = Wheel::ALL[v[3] as usize];
            let name = format!("variant {variant} step {step} {wheel:?}");
            let loads = [
                robot.wheel_contact_force(wheel),
                robot.wheel_contact_torque(wheel),
                robot.wheel_applied_force(wheel).unwrap(),
                robot.wheel_applied_torque(wheel).unwrap(),
            ];
            for (k, load) in loads.into_iter().enumerate() {
                let name = format!("{name} load {k}");
                check.close(3, APPLIED, &name, &v3(load), &v[4 + 3 * k..7 + 3 * k]);
            }
            check.close(
                4,
                TRACTION,
                &format!("{name} traction"),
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
            let shaft = format!("{name} shaft load");
            check.close(
                5,
                SHAFT_LOAD,
                &shaft,
                &[robot.shaft_load(wheel)],
                &v[18..19],
            );
            let angle = robot.drive_motor_angle(wheel).unwrap_or(0.);
            let rate = robot.drive_motor_rate(wheel).unwrap_or(0.);
            check.close(0, POSITION, &name, &[angle], &v[19..20]);
            check.close(1, VELOCITY, &name, &[rate], &v[20..21]);
            check.samples += 1;
        }
        for v in at(2., step) {
            let side = [Side::Left, Side::Right][v[3] as usize % 2];
            let (angle, rate) = if v[3] < 2. {
                robot.rocker_steer_motor(side)
            } else {
                robot.bogie_steer_motor(side)
            };
            let name = format!("variant {variant} step {step} steering motor {}", v[3]);
            check.close(0, POSITION, &name, &[angle], &v[4..5]);
            check.close(1, VELOCITY, &name, &[rate], &v[5..6]);
            check.samples += 1;
        }
    }
}

#[test]
fn replays_the_rover_stepped_with_the_speed_driver() {
    let mut check = Check {
        worst: [0.; 6],
        samples: 0,
    };
    replay(0, &mut check);
    println!(
        "robot-curiosity-step speed: {} samples, largest errors {:?}",
        check.samples, check.worst
    );
}

#[test]
fn replays_the_rover_stepped_under_dc_motor_control() {
    let mut check = Check {
        worst: [0.; 6],
        samples: 0,
    };
    replay(1, &mut check);
    println!(
        "robot-curiosity-step dc: {} samples, largest errors {:?}",
        check.samples, check.worst
    );
}

#[test]
fn the_solve_to_a_tolerance_steps_the_redundant_differential() {
    // The active-set correction fails on the singular rows of the redundant
    // differential while a steering motor turns at 1.5 rad/s (step 105 of
    // the speed variant, step 160 under DC motor control); the continued
    // projected solve meets the tolerance there.
    for (variant, steps) in [(0, 120), (1, 170)] {
        let mode = rover(variant).control().mode().clone();
        let at = Vec3::new(0., 0., 0.5);
        let mut robot = Curiosity::in_system(
            viper::default_system(),
            &MESHES,
            Chassis::FullRover,
            at,
            Quat::IDENTITY,
            mode,
        )
        .unwrap();
        for step in 0..steps {
            drive(&mut robot, variant, step);
            assert_eq!(robot.step(STEP), Ok(()), "variant {variant} step {step}");
        }
    }
}

#[test]
fn clamps_the_steering_at_85_degrees() {
    let mut robot = rover(0);
    assert!(robot.set_steering(1.6, Wheel::LeftFront));
    let command = robot.update(0., &[0.; 6]).unwrap();
    assert_eq!(command.steer[0], 85. * PI / 180.);
}

#[test]
fn rejects_a_bad_step_and_keeps_the_state() {
    let mut robot = rover(0);
    robot.step(STEP).unwrap();
    let before = robot.system().bodies().to_vec();
    let time = robot.time();
    let speeds = robot.shaft_speeds();
    for dt in [0., -STEP, f64::NAN, f64::INFINITY] {
        assert_eq!(robot.step(dt), Err(CuriosityError::Step));
    }
    assert_eq!(robot.time(), time);
    assert_eq!(robot.shaft_speeds(), speeds);
    for (a, b) in robot.system().bodies().iter().zip(&before) {
        assert_eq!(
            (a.position, a.velocity, a.orientation),
            (b.position, b.velocity, b.orientation)
        );
    }
    assert!(robot.step(STEP).is_ok() && robot.time() > time);
}

#[test]
fn names_the_parts_in_body_order() {
    let robot = rover(1);
    for index in 0..18 {
        let part = Part::from_index(index).unwrap();
        assert_eq!(part.index(), index);
        assert_eq!(robot.body_index(part), index);
        let state = robot.parts()[index];
        let m = robot.part_motion(part).unwrap();
        assert_eq!(m.frame.position, state.reference.position);
    }
    assert_eq!(Part::from_index(18), None);
    assert_eq!(Part::BogieUpright(Side::Right).index(), 11);
    for wheel in Wheel::ALL {
        assert_eq!(robot.drive_motor_angle(wheel), None);
        assert_eq!(robot.wheel_traction_torque(wheel), 0.);
    }
}
