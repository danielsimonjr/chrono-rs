//! Rebuild the Gator and resume its Wasm checkpoint under drive torque.
//! Compare the rack sweep, wheel speeds and brake reactions through braking.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{ShaftVehicleSpec, WheelBrake},
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("gator/json/Gator_", $name, ".json"),
            include_str!(concat!(
                "../../data/vehicle/gator/json/Gator_",
                $name,
                ".json"
            )),
        )
    };
}

fn heading(chassis: &Body, spindle: &Body) -> f64 {
    let axis = chassis.direction_to_local(spindle.direction_to_world(Vec3::Y));
    (-axis.x).atan2(axis.y).to_degrees()
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected Gator checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected gator.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let files = BTreeMap::from([
        part!("Chassis"),
        part!("SingleWishboneFront"),
        part!("RigidSuspensionRear"),
        part!("Wheel"),
        part!("BrakeShafts"),
        part!("RackPinion"),
        part!("Driveline2WD"),
    ]);
    let spec = ShaftVehicleSpec::from_json(
        include_str!("../../data/vehicle/gator/json/Gator_Vehicle.json"),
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
    for i in 0..=300 {
        let input = 0.1 * (PI * f64::from(i) / 300.).sin().powi(2);
        if i == 100 {
            (couplings, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, actuator, input));
            if i == 1 || i == 121 {
                train.shafts[car.line.drive].torque = if i == 1 { 160. } else { 0. };
            }
            if i == 181 {
                for brake in &brakes {
                    assert!(brake.set(&mut train, 0.06));
                }
            }
            couplings.step(&mut world, &mut train, 0.00025).unwrap();
        }
        if i % 5 != 0 {
            continue;
        }
        let rack = steering_state(&world, actuator).unwrap();
        let body = &world.bodies()[car.chassis.body];
        let [left, right] = car
            .front
            .spindles()
            .map(|id| heading(body, &world.bodies()[id]));
        let drive = train.shafts[car.line.drive];
        let [fl, fr, rl, rr] = car.wheels.map(|id| world.wheel_state(id).unwrap().omega);
        let [a, b] = [2, 3].map(|j| {
            if i == 0 {
                0.
            } else {
                brakes[j].axle_torque(&train).unwrap()
            }
        });
        let native = [
            world.time(),
            rack.input,
            1000. * rack.displacement,
            (left + right) / 2.,
            drive.torque,
            drive.speed,
            fl,
            fr,
            rl,
            rr,
            a,
            b,
        ];
        let mut fields = rows.next().expect("missing Gator sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            assert!(
                error < 1e-6,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            if (6..=9).contains(&j) {
                worst = worst.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("61 Gator samples, maximum wheel speed difference {worst:e} rad/s");
}
