//! Compare the guided rear axle stands against the WebAssembly samples,
//! resuming the coupled checkpoint partway through the force pulse.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    axle::{GuidedSpec, LeafAxle},
    coupled::Couplings,
    joints::Solver,
    math::Vec3,
    physics::{Body, System},
    shaft::checkpoint::Train,
};
use std::{env, fs};

fn sample(world: &System, y: f64, axle: &LeafAxle) -> [f64; 4] {
    let [left, right] = axle.spindles.map(|id| world.bodies()[id].position.z);
    [
        1000. * (left - right),
        1000. * (world.bodies()[axle.tube].position.y - y),
        world.spring_state(axle.springs[0]).unwrap().force,
        world.spring_state(axle.shocks[0]).unwrap().force,
    ]
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected guided.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected guided.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let mut world = System::new(Vec3::ZERO);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut links = Couplings::default();
    let mut stand = |y, json: &str| {
        let mut base = Body::new(1., Vec3::new(0., y, 0.)).unwrap();
        base.fixed = true;
        let id = world.add_body(base);
        let axle = GuidedSpec::from_json(json)
            .unwrap()
            .install(
                &mut world,
                &mut train,
                &mut links,
                id,
                Vec3::ZERO,
                [0.; 2],
                None,
            )
            .unwrap();
        (y, axle.base)
    };
    let rigs = [
        stand(
            0.,
            include_str!("../../data/vehicle/uaz/suspension/UAZBUS_RearPushPipeAxle.json"),
        ),
        stand(
            3.,
            include_str!("../../data/vehicle/gclass/suspension/G500_RearAxle.json"),
        ),
        stand(
            6.,
            include_str!("../../data/vehicle/duro/suspension/duro_dedion_axle.json"),
        ),
    ];
    let mut worst_force = 0_f64;
    for i in 0..=160 {
        let load = if i > 32 && i <= 128 { 9000. } else { 0. };
        if i == 64 {
            (links, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            for (_, axle) in &rigs {
                world
                    .body_mut(axle.spindles[0])
                    .unwrap()
                    .apply_force(load * Vec3::Z);
            }
            links.step(&mut world, &mut train, 0.0001).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let native = [world.time(), load]
            .into_iter()
            .chain(rigs.iter().flat_map(|(y, axle)| sample(&world, *y, axle)));
        let mut fields = rows.next().expect("missing guided axle sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j >= 4 && j % 4 < 2 {
                worst_force = worst_force.max(error);
                1e-3 // N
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
    println!("41 guided axle samples, maximum force difference {worst_force:e} N");
}
