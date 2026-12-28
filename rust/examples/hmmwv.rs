//! Resume the HMMWV turn under braking and compare the last 100 ms with Wasm.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    brake::brake_state,
    coupled::Couplings,
    hmmwv::{HmmwvFull, HmmwvReduced},
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected HMMWV checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected hmmwv.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        resume::restore(&bytes).expect("invalid HMMWV checkpoint");
    let mut rows = csv.lines();
    let full = match rows.next().unwrap().split(',').nth(7) {
        Some("arm_deg") => true,
        Some("rack_mm") => false,
        _ => panic!("missing steering column"),
    };
    let mut rows = rows.skip(3600 / 20);

    // Recreate the layout to recover component IDs and initial shock lengths.
    let mut initial = System::new(Vec3::ZERO);
    let mut shafts = Train::default();
    let mut links = Couplings::default();
    let (actuator, spindles, [front, rear], brakes) = if full {
        let car = HmmwvFull::install(
            &mut initial,
            &mut shafts,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4],
        )
        .unwrap();
        (
            car.pitman.actuator,
            car.front.spindles,
            [car.front.shocks, car.rear.shocks],
            car.brakes,
        )
    } else {
        let car = HmmwvReduced::install(
            &mut initial,
            &mut shafts,
            &mut links,
            Frame::IDENTITY,
            0.,
            [0.; 4],
        )
        .unwrap();
        (
            car.rack.actuator,
            car.front.spindles,
            [car.front.shocks, car.rear.shocks],
            car.brakes,
        )
    };
    assert_eq!(world.bodies().len(), initial.bodies().len());
    let shocks = [front[0], front[1], rear[0], rear[1]];
    let installed = shocks.map(|id| initial.spring_state(id).unwrap().length);
    let mut worst_load = 0_f64;
    for i in 3600..=4000 {
        if i > 3600 {
            assert!(set_steering(&mut world, actuator, 0.12));
            couplings.step(&mut world, &mut train, 0.00025).unwrap();
        }
        if i % 20 != 0 {
            continue;
        }
        let chassis = &world.bodies()[0];
        let p = chassis.position;
        let forward = chassis.direction_to_world(Vec3::X);
        let yaw = forward.y.atan2(forward.x).to_degrees();
        let [left, right] = spindles.map(|id| {
            let axis = world.bodies()[id].direction_to_world(Vec3::Y);
            (-axis.x).atan2(axis.y).to_degrees()
        });
        let steering = steering_state(&world, actuator).unwrap();
        let throttle = train.engines[0].throttle;
        let gear = train.transmissions[0].gear;
        assert_eq!((throttle, gear), (0., 0));
        for &id in &brakes {
            assert_eq!(brake_state(&world, id).unwrap().modulation, 0.2);
        }
        // Wheel and spring arrays both follow front left, front right, rear left, rear right.
        let loads = [0, 1, 2, 3].map(|id| world.wheel_state(id).unwrap().force.z);
        let travel = [0, 1, 2, 3]
            .map(|id| 1000. * (installed[id] - world.spring_state(shocks[id]).unwrap().length));
        let native = [
            world.time(),
            p.x,
            p.y,
            p.z,
            chassis.velocity.norm(),
            yaw,
            steering.input,
            if full {
                steering.displacement.to_degrees()
            } else {
                1000. * steering.displacement
            },
            (left + right) / 2. - yaw,
            throttle,
            f64::from(gear),
            0.2,
        ];
        let mut fields = rows.next().expect("missing HMMWV sample").split(',');
        for (j, value) in native.into_iter().chain(loads).chain(travel).enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = match j {
                12..=15 => {
                    worst_load = worst_load.max(error);
                    0.1 // N
                }
                7 if full => 1e-5,   // degrees
                7 | 16..=19 => 1e-4, // mm
                5 | 8 => 1e-5,       // degrees
                _ => 1e-7,
            };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("21 HMMWV samples, maximum tire load difference {worst_load:e} N");
}
