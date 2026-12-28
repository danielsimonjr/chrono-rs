//! Rebuild the bare-rim UAZBUS and resume the Wasm checkpoint during
//! an upward pulse on the left front spindle.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, VehicleSpec},
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($path:literal) => {
        (
            concat!("uaz/", $path, ".json"),
            include_str!(concat!("../../data/vehicle/uaz/", $path, ".json")),
        )
    };
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected UAZBUS checkpoint")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected uaz.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let parts = BTreeMap::from([
        part!("chassis/UAZBUS_Chassis"),
        part!("suspension/UAZBUS_FrontLeafspringAxle"),
        part!("suspension/UAZBUS_RearLeafspringAxle"),
        part!("wheel/UAZBUS_Wheel"),
        part!("brake/UAZBUS_BrakeSimple_Front"),
        part!("brake/UAZBUS_BrakeSimple_Rear"),
        part!("steering/UAZBUS_RotaryArm"),
        part!("driveline/UAZBUS_Driveline2WD"),
    ]);
    let spec = VehicleSpec::from_json(
        include_str!("../../data/vehicle/uaz/vehicle/UAZBUS_Vehicle.json"),
        &parts,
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
    let (Axle::Leaf(front), Axle::Leaf(rear)) = (&car.front, &car.rear) else {
        panic!("expected two leaf spring axles")
    };
    let actuator = car.steering.actuator();
    let mut worst_force = 0_f64;
    for i in 0..=160 {
        let input = 0.12 * (PI * f64::from(i) / 160.).sin().powi(2);
        let load = if i > 32 && i <= 128 { 9000. } else { 0. };
        if i == 64 {
            (couplings, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, actuator, input));
            world
                .body_mut(front.spindles[0])
                .unwrap()
                .apply_force(Vec3::Z * load);
            couplings.step(&mut world, &mut train, 0.0001).unwrap();
        }
        if i % 4 != 0 {
            continue;
        }
        let arm = steering_state(&world, actuator).unwrap();
        let chassis = &world.bodies()[car.chassis.body];
        let [left, right] = front.spindles.map(|id| {
            let axis = chassis.direction_to_local(world.bodies()[id].direction_to_world(Vec3::Y));
            (-axis.x).atan2(axis.y).to_degrees()
        });
        let spring = |id| world.spring_state(id).unwrap();
        let [fl, fr] = front.springs.map(spring);
        let [rl, rr] = rear.springs.map(spring);
        let native = [
            world.time(),
            arm.input,
            load,
            arm.displacement.to_degrees(),
            left,
            right,
            1000. * fl.length,
            1000. * fr.length,
            1000. * rl.length,
            1000. * rr.length,
            fl.force,
            spring(front.shocks[0]).force,
        ];
        let mut fields = rows.next().expect("missing UAZBUS sample").split(',');
        for (j, value) in native.into_iter().enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j >= 10 {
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
    println!("41 UAZBUS samples, maximum force difference {worst_force:e} N");
}
