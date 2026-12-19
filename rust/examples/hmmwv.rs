//! Resume the HMMWV turn under braking and compare the last 100 ms with Wasm.
use chrono_rs::{
    axle::ReducedSpec,
    brake::brake_state,
    coupled::Couplings,
    math::Vec3,
    steering::{set_steering, steering_state},
};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected HMMWV checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected hmmwv.csv")).unwrap();
    let (mut couplings, mut world, mut train) =
        Couplings::restore(&bytes).expect("invalid HMMWV checkpoint");
    let mut rows = csv.lines().skip(1 + 3600 / 20);

    // Shock compression is measured from the installed length, not the free length.
    let installed = [
        include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json"),
        include_str!("../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json"),
    ]
    .map(|json| {
        let shock = ReducedSpec::from_json(json).unwrap().shock;
        (shock.chassis - shock.upright).norm()
    });
    let brakes: Vec<_> = (0..world.joints.len())
        .filter(|&id| brake_state(&world, id).is_some())
        .collect();
    assert_eq!(brakes.len(), 4);
    let mut worst_load = 0_f64;
    for i in 3600..=4000 {
        if i > 3600 {
            assert!(set_steering(&mut world, 1, 0.12));
            couplings.step(&mut world, &mut train, 0.00025).unwrap();
        }
        if i % 20 != 0 {
            continue;
        }
        let chassis = &world.bodies()[0];
        let p = chassis.position;
        let forward = chassis.direction_to_world(Vec3::X);
        let yaw = forward.y.atan2(forward.x).to_degrees();
        let [left, right] = [3, 5].map(|id| {
            let axis = world.bodies()[id].direction_to_world(Vec3::Y);
            (-axis.x).atan2(axis.y).to_degrees()
        });
        let rack = steering_state(&world, 1).unwrap();
        let throttle = train.engines[0].throttle;
        let gear = train.transmissions[0].gear;
        assert_eq!((throttle, gear), (0., 0));
        for &id in &brakes {
            assert_eq!(brake_state(&world, id).unwrap().modulation, 0.2);
        }
        // Wheel and spring IDs both follow front left, front right, rear left, rear right.
        let loads = [0, 1, 2, 3].map(|id| world.wheel_state(id).unwrap().force.z);
        let travel = [0, 1, 2, 3]
            .map(|id| 1000. * (installed[id / 2] - world.spring_state(id).unwrap().length));
        let native = [
            world.time(),
            p.x,
            p.y,
            p.z,
            chassis.velocity.norm(),
            yaw,
            rack.input,
            1000. * rack.displacement,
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
