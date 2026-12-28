//! Rebuild the articulated ACV, then resume its Wasm checkpoint mid-turn.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::VehicleSpec,
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("articulated_chassis/ACV_", $name, ".json"),
            include_str!(concat!(
                "../../data/vehicle/articulated_chassis/ACV_",
                $name,
                ".json"
            )),
        )
    };
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected ACV checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected acv.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let parts = BTreeMap::from([
        part!("FrontChassis"),
        part!("RearChassis"),
        part!("Connector"),
        part!("RigidSuspension"),
        part!("Wheel"),
        part!("BrakeSimple"),
        part!("Driveline2WD"),
    ]);
    let spec = VehicleSpec::from_json(
        include_str!("../../data/vehicle/articulated_chassis/ACV_Vehicle.json"),
        &parts,
    )
    .unwrap();
    let mut world = System::new(Vec3::ZERO);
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
    let rear = car.rear_chassis.unwrap();
    let actuator = car.steering.actuator();
    let mut worst_spin = 0_f64;
    for i in 0..=480 {
        let phase = PI * f64::from(i) / 480.;
        let input = 0.25 * (2. * phase).sin().powi(3);
        let torque = 120. * phase.sin().powi(2);
        if i == 192 {
            (couplings, world, train) = resume::restore(&bytes).expect("invalid ACV checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, actuator, input));
            train.shafts[car.line.drive].torque = torque;
            couplings.step(&mut world, &mut train, 0.001).unwrap();
        }
        if i % 6 != 0 {
            continue;
        }
        let angle = steering_state(&world, actuator)
            .unwrap()
            .displacement
            .to_degrees();
        let a = world.bodies()[car.chassis.body].point_to_world(car.chassis.rear);
        let b = world.bodies()[rear.body].point_to_world(rear.front.unwrap());
        let gap = (a - b).norm();
        assert!(gap < 1e-5);
        let [fl, fr, rl, rr] = car.wheels.map(|id| world.wheel_state(id).unwrap().omega);
        let axle = if i == 0 {
            vec![0.; 2]
        } else {
            car.line.spindle_torques(&train).unwrap()
        };
        let native = [
            world.time(),
            input,
            angle,
            gap,
            torque,
            train.shafts[car.line.drive].speed,
            fl,
            fr,
            rl,
            rr,
            axle[0],
            axle[1],
        ];
        let mut fields = rows.next().expect("missing ACV sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j >= 10 { 1e-5 } else { 1e-7 };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            if (6..=9).contains(&j) {
                worst_spin = worst_spin.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("81 ACV samples, maximum wheel speed difference {worst_spin:e} rad/s");
}
