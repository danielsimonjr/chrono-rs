//! Replay the MAN 10t drive and coast maneuver. The Wasm checkpoint
//! captures the persistent shaft loads in the middle of the steering sweep.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::XwdVehicleSpec,
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("MAN/", $name, ".json"),
            include_str!(concat!("../../data/vehicle/MAN/", $name, ".json")),
        )
    };
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected truck.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected truck.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let parts = BTreeMap::from([
        part!("chassis/MAN_10t_Chassis"),
        part!("suspension/MAN_10t_Front1SolidThreeLinkAxle"),
        part!("suspension/MAN_10t_Front2SolidThreeLinkAxle"),
        part!("suspension/MAN_7t_RearSolidThreeLinkAxle"),
        part!("wheel/MAN_5t_Wheel"),
        part!("brake/MAN_5t_BrakeSimple"),
        part!("steering/MAN_5t_RotaryArm"),
        part!("steering/MAN_10t_RotaryArm2"),
        part!("driveline/MAN_5t_DrivelineSimpleXWD"),
    ]);
    let spec = XwdVehicleSpec::from_json(
        include_str!("../../data/vehicle/MAN/vehicle/MAN_10t_Vehicle_8WD.json"),
        &parts,
    )
    .unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let spin = [2., 4., 4., 2., 3., 3., 3., 3.];
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            &spin,
        )
        .unwrap();
    assert_eq!(car.driven, [0, 1, 2, 3]);
    assert_eq!(car.steering_indices, [Some(0), Some(1), None, None]);
    let mut worst = 0_f64;
    for i in 0..=120 {
        let input = 0.04 * (PI * f64::from(i) / 120.).sin().powi(2);
        let command = if i < 90 { 2400. } else { 0. };
        if i == 48 {
            (links, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else {
            if i > 0 {
                for arm in &car.steering {
                    assert!(set_steering(&mut world, arm.actuator(), input));
                }
                links.step(&mut world, &mut train, 0.0002).unwrap();
            }
            car.line.apply(&mut train, command).unwrap();
        }
        if i % 3 != 0 {
            continue;
        }
        let angle = |j: usize| {
            steering_state(&world, car.steering[j].actuator())
                .unwrap()
                .displacement
                .to_degrees()
        };
        let shafts = car.line.axles.iter().map(|&id| train.shafts[id]);
        let speed = shafts.clone().map(|s| s.speed).sum::<f64>() / 8.;
        let rates = car
            .wheels
            .iter()
            .map(|&id| world.wheel_state(id).unwrap().omega);
        // Spindle torques are the negatives of the suspension shaft loads.
        let native = [world.time(), input, angle(0), angle(1), command, speed]
            .into_iter()
            .chain(rates)
            .chain(shafts.map(|s| -s.torque));
        let mut fields = rows.next().expect("missing truck sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j >= 14 {
                worst = worst.max(error);
                1e-3 // N m
            } else {
                1e-6
            };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("41 MAN 10t samples, maximum spindle torque difference {worst:e} N m");
}
