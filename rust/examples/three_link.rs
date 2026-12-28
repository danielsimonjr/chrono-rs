//! Rebuild the Polaris rear test rig and resume the Wasm checkpoint mid-pulse.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    antiroll::AntirollBarSpec,
    axle::ThreeLinkSpec,
    coupled::Couplings,
    joints::Solver,
    math::Vec3,
    physics::{Body, System},
    shaft::checkpoint::Train,
};
use std::{env, fs};

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected Polaris checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected three-link.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut base = Body::new(1., Vec3::ZERO).unwrap();
    base.fixed = true;
    let chassis = world.add_body(base);
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let axle = ThreeLinkSpec::from_json(include_str!(
        "../../data/vehicle/Polaris/Polaris_Rear_TrailingArm.json"
    ))
    .unwrap()
    .install(
        &mut world,
        &mut train,
        &mut couplings,
        chassis,
        Vec3::new(0., 0., 0.07),
        [0.; 2],
    )
    .unwrap();
    let bar = AntirollBarSpec::from_json(include_str!(
        "../../data/vehicle/Polaris/Polaris_Antirollbar.json"
    ))
    .unwrap()
    .install(
        &mut world,
        chassis,
        axle.arms,
        Vec3::new(-1.999488, 0., 0.4318),
    )
    .unwrap();

    let mut worst_twist = 0_f64;
    for i in 0..=320 {
        let load = if i > 80 && i <= 240 { 2500. } else { 0. };
        if i == 120 {
            // The saved state includes the pulse through 12 ms.
            (couplings, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            world
                .body_mut(axle.spindles[0])
                .unwrap()
                .apply_force(Vec3::Z * load);
            couplings.step(&mut world, &mut train, 0.0001).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let [left, right] = bar.arms.map(|id| {
            let axis = world.bodies()[id].direction_to_world(Vec3::Z);
            axis.x.atan2(axis.z).to_degrees()
        });
        let native = [
            world.time(),
            load,
            world.bodies()[axle.spindles[0]].position.z,
            world.bodies()[axle.spindles[1]].position.z,
            world.spring_state(axle.springs[0]).unwrap().force,
            world.spring_state(axle.springs[1]).unwrap().force,
            world.spring_state(axle.shocks[0]).unwrap().force,
            world.spring_state(axle.shocks[1]).unwrap().force,
            left,
            right,
            right - left,
        ];
        let mut fields = rows.next().expect("missing Polaris sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = match j {
                4..=7 => 1e-3,  // N
                8..=10 => 1e-5, // degrees
                _ => 1e-8,
            };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            if j == 10 {
                worst_twist = worst_twist.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("81 Polaris samples, maximum antiroll twist difference {worst_twist:e} deg");
}
