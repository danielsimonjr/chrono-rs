//! Replays `robot-curiosity.csv`: the parts, the links and the driver of the C++ `Curiosity`.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        curiosity::{Chassis, Curiosity, CuriosityError, Meshes, Wheel},
        rover::{DriveMode, Link, LinkKind, RoverCommand},
    },
};
use std::f64::consts::PI;

const CSV: &str = include_str!("robot-curiosity.csv");
// Mass properties from the mesh sums and frame products: closed-form arithmetic.
const TOLERANCE: f64 = 1e-11;

const MESHES: Meshes = Meshes {
    rocker_left: include_str!("../../data/robot/curiosity/col/curiosity_F_L_arm.obj"),
    rocker_right: include_str!("../../data/robot/curiosity/col/curiosity_F_R_arm.obj"),
    bogie_left: include_str!("../../data/robot/curiosity/col/curiosity_B_L_arm.obj"),
    bogie_right: include_str!("../../data/robot/curiosity/col/curiosity_B_R_arm.obj"),
    balancer: include_str!("../../data/robot/curiosity/col/curiosity_balancer.obj"),
    bar_left: include_str!("../../data/robot/curiosity/col/curiosity_bar_L.obj"),
    bar_right: include_str!("../../data/robot/curiosity/col/curiosity_bar_R.obj"),
};

fn rover(chassis: Chassis, mode: DriveMode) -> Curiosity {
    let rotation = Quat::from_axis_angle(Vec3::Z, 0.75) * Quat::from_axis_angle(Vec3::X, 0.125);
    Curiosity::new(
        &MESHES,
        chassis,
        Vec3::new(0.25, -0.5, 0.75),
        rotation,
        mode,
    )
    .unwrap()
}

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

fn link_values(link: &Link) -> Vec<f64> {
    let p = link.frame.position;
    if link.kind == LinkKind::Spring {
        vec![
            p.x,
            p.y,
            p.z,
            link.end.x,
            link.end.y,
            link.end.z,
            link.rest_length(),
        ]
    } else {
        vec![p.x, p.y, p.z]
    }
}

fn check_links(robot: &Curiosity, variant: f64, worst: &mut f64) -> usize {
    let rows = rows(1., variant);
    assert_eq!(rows.len(), robot.links().len());
    let kinds = [
        LinkKind::Revolute,
        LinkKind::Universal,
        LinkKind::SpeedMotor,
        LinkKind::AngleMotor,
        LinkKind::Spring,
    ];
    for (link, v) in robot.links().iter().zip(&rows) {
        let name = format!("link {variant} {}", v[2]);
        assert_eq!(
            (link.kind, link.first, link.second),
            (kinds[v[3] as usize], v[4] as usize, v[5] as usize),
            "{name}"
        );
        let values = link_values(link);
        if link.kind == LinkKind::Spring {
            close(&name, &values, &v[6..13], worst);
        } else {
            close(&name, &values, &v[6..9], worst);
            close(
                &name,
                &same_sign(link.frame.rotation, &v[9..13]),
                &v[9..13],
                worst,
            );
        }
    }
    rows.len()
}

// Drive motor functions, steering motors, then the shaft loads.
fn command_values(command: &RoverCommand) -> Vec<f64> {
    let mut out: Vec<f64> = command.drive.iter().flatten().copied().collect();
    out.extend(command.steer);
    out.extend(&command.shaft_load);
    out
}

fn check_parts(robot: &Curiosity, variant: f64, worst: &mut f64) -> usize {
    let parts = rows(0., variant);
    for v in &parts {
        let part = robot.parts()[v[2] as usize];
        let (p, c) = (part.reference.position, part.com);
        let name = format!("part {variant} {}", v[2]);
        close(&name, &[part.mass, p.x, p.y, p.z], &v[3..7], worst);
        close(
            &name,
            &same_sign(part.reference.rotation, &v[7..11]),
            &v[7..11],
            worst,
        );
        close(&name, &[c.x, c.y, c.z], &v[11..14], worst);
        close(&name, &part.inertia, &v[14..20], worst);
    }
    parts.len()
}

#[test]
fn replays_parts_links_and_driver() {
    let mut worst = 0f64;
    let mut samples = 0;
    let mut robot = rover(Chassis::FullRover, Curiosity::speed_driver(0.5, PI));
    let parts = check_parts(&robot, 0., &mut worst);
    assert_eq!(parts, robot.parts().len());
    samples += parts;
    samples += check_links(&robot, 0., &mut worst);

    // The command script of the generator, call by call.
    let calls = rows(2., 0.);
    let mut call = |robot: &mut Curiosity, n: usize| {
        let v = &calls[n];
        let command = robot.update(v[3], &[0.; 6]).unwrap();
        close(
            &format!("call 0 {n}"),
            &command_values(&command),
            &v[4..],
            &mut worst,
        );
    };
    call(&mut robot, 0);
    call(&mut robot, 1);
    assert!(robot.control_mut().set_steering(0.25));
    call(&mut robot, 2);
    call(&mut robot, 3);
    assert!(robot.control_mut().set_steering(2.) && robot.set_steering(-0.75, Wheel::RightFront));
    assert!(!robot.set_steering(0.5, Wheel::LeftMiddle));
    call(&mut robot, 4);
    assert!(robot.set_steering(-85. * PI / 180., Wheel::LeftFront));
    call(&mut robot, 5);
    call(&mut robot, 6);
    call(&mut robot, 7);
    samples += calls.len();

    let mut scarecrow = rover(Chassis::Scarecrow, Curiosity::speed_driver(0., -2.));
    samples += check_parts(&scarecrow, 2., &mut worst);
    for (n, v) in rows(2., 2.).iter().enumerate() {
        let command = scarecrow.update(v[3], &[0.; 6]).unwrap();
        close(
            &format!("call 2 {n}"),
            &command_values(&command),
            &v[4..],
            &mut worst,
        );
        samples += 1;
    }

    let mut robot = rover(Chassis::FullRover, Curiosity::dc_motor_control());
    assert!(
        robot.control_mut().set_stall_torque(450., 1)
            && robot.control_mut().set_no_load_speed(2., 4)
    );
    samples += check_links(&robot, 1., &mut worst);
    let speeds = [
        [0., 0., 0., 0., 0., 0.],
        [-1., -2., -1.5, -0.5, -1.5, -4.],
        [-4., -PI, -2.5, 1., -2.5, 0.25],
        [0.5, -3.5, -2., -PI, -2., -3.],
        [-PI / 2., -0.25, -1.75, 2., -1.75, -1.],
    ];
    let calls = rows(2., 1.);
    assert_eq!(calls.len(), speeds.len());
    for (n, (v, s)) in calls.iter().zip(&speeds).enumerate() {
        assert!(robot.control_mut().set_steering(0.125 * n as f64 - 0.25));
        let command = robot.update(v[3], s).unwrap();
        close(
            &format!("call 1 {n}"),
            &command_values(&command),
            &v[4..],
            &mut worst,
        );
    }
    samples += calls.len();
    assert_eq!(samples, CSV.lines().count());
    println!("robot-curiosity: {samples} samples, largest error {worst:e}");
}

#[test]
fn rejects_invalid_input() {
    let q = Quat::IDENTITY;
    let full = Chassis::FullRover;
    let bad = Meshes {
        balancer: "not a mesh",
        ..MESHES
    };
    assert_eq!(
        Curiosity::new(&bad, full, Vec3::ZERO, q, DriveMode::Direct).unwrap_err(),
        CuriosityError::Mesh("balancer")
    );
    assert_eq!(
        Curiosity::new(
            &MESHES,
            full,
            Vec3::new(0., f64::INFINITY, 0.),
            q,
            DriveMode::Direct
        )
        .unwrap_err(),
        CuriosityError::Pose
    );
    assert_eq!(
        Curiosity::new(
            &MESHES,
            full,
            Vec3::ZERO,
            q,
            Curiosity::speed_driver(f64::NAN, 1.)
        )
        .unwrap_err(),
        CuriosityError::Driver
    );
    let mut robot = Curiosity::new(&MESHES, full, Vec3::ZERO, q, DriveMode::Direct).unwrap();
    let before = robot.control().clone();
    assert!(!robot.set_steering(f64::NAN, Wheel::LeftBack));
    assert!(!robot.set_steering(0.5, Wheel::RightMiddle));
    assert!(robot.update(0., &[f64::NAN; 6]).is_none());
    assert_eq!(robot.control(), &before);
    // The back wheels steer the bogie motors, slots 2 and 3; the C++ writes past the array.
    assert!(
        robot.set_steering(0.5, Wheel::LeftBack) && robot.set_steering(-0.25, Wheel::RightBack)
    );
    assert_eq!(
        robot.update(0., &[0.; 6]).unwrap().steer,
        [0., 0., 0.5, -0.25]
    );
    assert!(robot
        .control_mut()
        .set_drive_speeds(&[1., 2., 3., 4., 5., 6.]));
    assert_eq!(
        robot.update(0.5, &[0.; 6]).unwrap().drive[5],
        [6., 12., 24.]
    );
    assert!(robot
        .control_mut()
        .set_steering_angles([0.1, 0.2, 0.3, 0.4]));
    assert!(!robot
        .control_mut()
        .set_steering_angles([0.1, f64::NAN, 0.3, 0.4]));
    assert_eq!(
        robot.update(0.5, &[0.; 6]).unwrap().steer,
        [0.1, 0.2, 0.3, 0.4]
    );
    assert_eq!(robot.wheel_mass(), robot.parts()[17].mass);
    let total: f64 = robot.parts().iter().map(|p| p.mass).sum();
    assert_eq!(robot.rover_mass(), total);
}
