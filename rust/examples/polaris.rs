//! Rebuild the bare-rim Polaris and resume the Wasm checkpoint while the
//! driveline is holding its previous loads below the 20 N m update threshold.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{SimpleVehicleSpec, WheelBrake},
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("Polaris/Polaris_", $name, ".json"),
            include_str!(concat!(
                "../../data/vehicle/Polaris/Polaris_",
                $name,
                ".json"
            )),
        )
    };
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected Polaris checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected polaris.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let files = BTreeMap::from([
        part!("Chassis"),
        part!("Front_DoubleWishbone"),
        part!("Rear_TrailingArm"),
        part!("Wheel"),
        part!("BrakeShafts"),
        part!("PitmanArm"),
        part!("Antirollbar"),
        part!("DrivelineSimple"),
    ]);
    let spec = SimpleVehicleSpec::from_json(
        include_str!("../../data/vehicle/Polaris/Polaris.json"),
        &files,
    )
    .unwrap();
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let car = spec
        .install(
            &mut world,
            &mut train,
            &mut couplings,
            Frame::IDENTITY,
            0.,
            [0.; 4],
        )
        .unwrap();
    let actuator = car.steering.actuator();
    let brakes = car.brakes.map(|brake| {
        let WheelBrake::Shaft(id) = brake else {
            panic!("expected four shaft brakes")
        };
        id
    });

    let mut worst = 0_f64;
    for i in 0..=240 {
        let input = 0.015 * (PI * f64::from(i) / 120.).sin().powi(3);
        let command = match i {
            1..=96 => 180.,
            97..=120 => 10.,
            _ => 0.,
        };
        let pedal = if i > 120 { 0.04 } else { 0. };
        if i == 100 {
            (couplings, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, actuator, input));
            if i == 121 {
                assert!(car.line.release(&mut train));
            }
            let (_, update) = car.line.apply(&mut train, command).unwrap();
            assert_eq!(update.is_some(), command >= 20.);
            for brake in &brakes {
                assert!(brake.set(&mut train, pedal));
            }
            couplings.step(&mut world, &mut train, 0.0001).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        // Each axle takes half the command through a 0.25 conical ratio.
        // Axle torques have the opposite sign to the spindle torques.
        let total: f64 = car
            .line
            .axles
            .iter()
            .map(|&id| train.shafts[id].torque)
            .sum();
        let expected = if (1..=120).contains(&i) { -720. } else { 0. };
        assert!((total - expected).abs() < 1e-9);
        let angle = steering_state(&world, actuator)
            .unwrap()
            .displacement
            .to_degrees();
        let [fl, fr, rl, rr] = car.wheels.map(|id| world.wheel_state(id).unwrap().omega);
        let torque = if i == 0 {
            0.
        } else {
            brakes
                .iter()
                .map(|brake| brake.axle_torque(&train).unwrap())
                .sum::<f64>()
                / 4.
        };
        let native = [
            world.time(),
            command,
            pedal,
            input,
            angle,
            fl,
            fr,
            rl,
            rr,
            torque,
        ];
        let mut fields = rows.next().expect("missing Polaris sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-6,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            if (5..=8).contains(&j) {
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("61 Polaris samples, maximum wheel speed difference {worst:e} rad/s");
}
