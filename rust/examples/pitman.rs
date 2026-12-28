//! Sweep the full HMMWV front axle, resuming the Wasm checkpoint mid-turn.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    axle::DoubleSpec,
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state, PitmanSpec},
};
use std::{env, f64::consts::PI, fs};

fn command(i: i32) -> f64 {
    let t = f64::from(i);
    match i {
        ..=100 => 0.1 * (1. - (PI * t / 100.).cos()),
        101..=300 => 0.2 * (PI * (t - 100.) / 200.).cos(),
        _ => -0.1 * (1. + (PI * (t - 300.) / 100.).cos()),
    }
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected Pitman checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected pitman.csv")).unwrap();
    let mut rows = csv.lines().skip(1);

    let mut world = System::new(Vec3::new(0., 0., -9.81));
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut body = Body::new(1., Vec3::ZERO).unwrap();
    body.fixed = true;
    let chassis = world.add_body(body);
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let mount = Frame::new(
        Vec3::new(1.24498 - 1.688965, 0., 0.101322),
        Quat::new(0.98699637, 0., 0.16074256, 0.),
    );
    let pitman = PitmanSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/steering/HMMWV_PitmanArm.json"
    ))
    .unwrap()
    .install(&mut world, chassis, mount)
    .unwrap();
    let axle = DoubleSpec::from_json(include_str!(
        "../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront.json"
    ))
    .unwrap()
    .install(
        &mut world,
        &mut train,
        &mut couplings,
        chassis,
        Vec3::ZERO,
        [0.; 2],
        Some(pitman.link),
    )
    .unwrap();

    let mut worst_yaw = 0_f64;
    for i in 0..=400 {
        let input = command(i);
        if i == 160 {
            // The saved state already includes the step at t = 32 ms.
            (couplings, world, train) = resume::restore(&bytes).expect("invalid Pitman checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, pitman.actuator, input));
            couplings.step(&mut world, &mut train, 0.0002).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let arm = steering_state(&world, pitman.actuator).unwrap();
        assert!((arm.input - input).abs() < 1e-12);
        let [left, right] = axle.spindles.map(|id| {
            let axis = world.bodies()[id].direction_to_world(Vec3::Y);
            (-axis.x).atan2(axis.y).to_degrees()
        });
        let native = [
            world.time(),
            arm.input,
            arm.target.to_degrees(),
            arm.displacement.to_degrees(),
            arm.velocity,
            1000. * world.bodies()[pitman.link].position.y,
            left,
            right,
        ];
        let mut fields = rows.next().expect("missing Pitman sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j < 3 { 1e-9 } else { 1e-5 };
            assert!(
                error < tolerance,
                "step {i}, column {j}, native {value} vs Wasm {measured}"
            );
            if j >= 6 {
                worst_yaw = worst_yaw.max(error);
            }
        }
        assert!(fields.next().is_none());
    }
    assert!(rows.next().is_none());
    println!("101 Pitman samples, maximum spindle heading difference {worst_yaw:e} deg");
}
