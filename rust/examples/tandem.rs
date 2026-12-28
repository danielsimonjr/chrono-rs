//! Rebuild the three-axle 4WD vehicle and resume the Wasm checkpoint
//! while the first two axles receive torque and the trailing axle is free.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::MultiAxleSpec,
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("generic/", $name, ".json"),
            include_str!(concat!("../../data/vehicle/generic/", $name, ".json")),
        )
    };
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected tandem.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected tandem.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let parts = BTreeMap::from([
        part!("chassis/Chassis"),
        part!("suspension/MacPhersonStrut"),
        part!("wheel/WheelSimple"),
        part!("brake/BrakeSimple"),
        part!("steering/PitmanArm"),
        part!("driveline/Driveline4WD"),
    ]);
    let spec = MultiAxleSpec::from_json(
        include_str!("../../data/vehicle/generic/vehicle/Vehicle_ThreeAxles.json"),
        &parts,
    )
    .unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut links,
            Frame::IDENTITY,
            0.,
            &[0.; 6],
        )
        .unwrap();
    assert_eq!(car.driven, [0, 1]);
    assert_eq!(car.steering_indices, [Some(0), None, None]);
    let actuator = car.steering[0].actuator();
    let mut worst = 0_f64;
    for i in 0..=120 {
        let input = 0.06 * (PI * f64::from(i) / 120.).sin().powi(2);
        if i == 48 {
            (links, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, actuator, input));
            if i == 1 || i == 91 {
                train.shafts[car.line.drive].torque = if i == 1 { 440. } else { 0. };
            }
            links.step(&mut world, &mut train, 0.00025).unwrap();
        }
        if i % 3 != 0 {
            continue;
        }
        let arm = steering_state(&world, actuator).unwrap();
        let drive = train.shafts[car.line.drive];
        let speeds = car
            .wheels
            .iter()
            .map(|&id| world.wheel_state(id).unwrap().omega);
        let torques = if i == 0 {
            vec![0.; 4]
        } else {
            car.line.spindle_torques(&train).unwrap()
        };
        let native = [
            world.time(),
            arm.input,
            arm.displacement.to_degrees(),
            drive.torque,
            drive.speed,
        ]
        .into_iter()
        .chain(speeds)
        .chain(torques);
        let mut fields = rows.next().expect("missing tandem sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j >= 11 {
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
    println!("41 tandem samples, maximum spindle torque difference {worst:e} N m");
}
