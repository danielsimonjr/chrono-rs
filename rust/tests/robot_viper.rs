//! Replays `robot-viper.csv`: the parts, the links and the driver of the C++ `Viper`.
use chrono_rs::{
    math::{Quat, Vec3},
    robot::{
        rover::{DriveMode, Link, LinkKind, RoverCommand},
        viper::{Meshes, Viper, ViperError, Wheel},
    },
};
use std::f64::consts::PI;

const CSV: &str = include_str!("robot-viper.csv");
// Mass properties from the mesh sums and frame products: closed-form arithmetic.
const TOLERANCE: f64 = 1e-11;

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

fn rover(mode: DriveMode) -> Viper {
    let rotation = Quat::from_axis_angle(Vec3::Z, 0.75) * Quat::from_axis_angle(Vec3::X, 0.125);
    Viper::new(&MESHES, Vec3::new(0.25, -0.5, 0.75), rotation, mode).unwrap()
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

fn check_links(robot: &Viper, variant: f64, worst: &mut f64) -> usize {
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

// Motor functions in link order (lift, drive, steer per wheel), then the shaft loads.
fn command_values(command: &RoverCommand) -> Vec<f64> {
    let mut out = Vec::new();
    for i in 0..4 {
        out.push(command.lift[i]);
        if let Some(d) = command.drive.get(i) {
            out.extend(d);
        }
        out.push(command.steer[i]);
    }
    out.extend(&command.shaft_load);
    out
}

#[test]
fn replays_parts_links_and_driver() {
    let mut worst = 0f64;
    let mut samples = 0;
    let mut robot = rover(Viper::speed_driver(0.5, PI));
    let parts = rows(0., 0.);
    assert_eq!(parts.len(), robot.parts().len());
    for v in &parts {
        let part = robot.parts()[v[2] as usize];
        let (p, c) = (part.reference.position, part.com);
        let name = format!("part {}", v[2]);
        close(&name, &[part.mass, p.x, p.y, p.z], &v[3..7], &mut worst);
        close(
            &name,
            &same_sign(part.reference.rotation, &v[7..11]),
            &v[7..11],
            &mut worst,
        );
        close(&name, &[c.x, c.y, c.z], &v[11..14], &mut worst);
        close(&name, &part.inertia, &v[14..20], &mut worst);
    }
    samples += parts.len();
    samples += check_links(&robot, 0., &mut worst);

    // The command script of the generator, call by call.
    let calls = rows(2., 0.);
    let mut call = |robot: &mut Viper, n: usize| {
        let v = &calls[n];
        let command = robot.update(v[3], &[0.; 4]).unwrap();
        close(
            &format!("call 0 {n}"),
            &command_values(&command),
            &v[4..],
            &mut worst,
        );
    };
    call(&mut robot, 0);
    call(&mut robot, 1);
    assert!(robot.control_mut().set_steering(0.25) && robot.set_lifting(-0.125));
    call(&mut robot, 2);
    call(&mut robot, 3);
    assert!(robot.control_mut().set_steering(1.) && robot.set_steering(-0.75, Wheel::RightBack));
    call(&mut robot, 4);
    assert!(robot.set_steering(-PI / 6., Wheel::LeftFront) && robot.set_lifting(0.375));
    call(&mut robot, 5);
    call(&mut robot, 6);
    call(&mut robot, 7);
    samples += calls.len();

    let mut robot = rover(Viper::dc_motor_control());
    assert!(
        robot.control_mut().set_stall_torque(450., 1)
            && robot.control_mut().set_no_load_speed(2., 2)
    );
    samples += check_links(&robot, 1., &mut worst);
    let speeds = [
        [0., 0., 0., 0.],
        [-1., -2., -1.5, -0.5],
        [-4., -PI, -2.5, 1.],
        [0.5, -3.5, -2., -PI],
        [-PI / 2., -0.25, -1.75, 2.],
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
    println!("robot-viper: {samples} samples, largest error {worst:e}");
}

#[test]
fn rejects_invalid_input() {
    let q = Quat::IDENTITY;
    let bad = Meshes {
        wheel: "not a mesh",
        ..MESHES
    };
    assert_eq!(
        Viper::new(&bad, Vec3::ZERO, q, DriveMode::Direct).unwrap_err(),
        ViperError::Mesh("wheel")
    );
    assert_eq!(
        Viper::new(&MESHES, Vec3::new(f64::NAN, 0., 0.), q, DriveMode::Direct).unwrap_err(),
        ViperError::Pose
    );
    assert_eq!(
        Viper::new(
            &MESHES,
            Vec3::ZERO,
            Quat::new(0., 0., 0., 0.),
            DriveMode::Direct
        )
        .unwrap_err(),
        ViperError::Pose
    );
    assert_eq!(
        Viper::new(&MESHES, Vec3::ZERO, q, Viper::speed_driver(-1., 1.)).unwrap_err(),
        ViperError::Driver
    );
    let mut robot = Viper::new(&MESHES, Vec3::ZERO, q, DriveMode::Direct).unwrap();
    let before = robot.control().clone();
    assert!(!robot.set_steering(f64::NAN, Wheel::LeftBack));
    assert!(!robot.set_direct_control([1.; 4], [f64::INFINITY; 4], [0.; 4]));
    assert!(robot.update(f64::NAN, &[0.; 4]).is_none());
    assert_eq!(robot.control(), &before);
    // Direct control sets the drive speeds, the steering within its limit and the lift.
    assert!(robot.set_direct_control([1., 2., 3., 4.], [0.1, 1., -1., 0.], [0.5; 4]));
    let command = robot.update(0.5, &[0.; 4]).unwrap();
    assert_eq!(
        command.drive.iter().map(|d| d[0]).collect::<Vec<_>>(),
        [1., 2., 3., 4.]
    );
    assert_eq!(command.steer, [0.1, PI / 6., -PI / 6., 0.]);
    assert_eq!(command.lift, [0.5; 4]);
    let mut speed = Viper::new(&MESHES, Vec3::ZERO, q, Viper::speed_driver(0., 1.)).unwrap();
    assert!(!speed.set_direct_control([1.; 4], [0.; 4], [0.; 4]));
    assert_eq!(robot.wheel_mass(), robot.parts()[13].mass);
    assert!(
        (robot.rover_mass() - robot.parts()[..17].iter().map(|p| p.mass).sum::<f64>()).abs()
            < 1e-12
    );
}
