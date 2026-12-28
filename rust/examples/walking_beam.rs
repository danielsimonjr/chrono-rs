//! Rebuild the MTV 6x4 and resume its Wasm checkpoint during a left spindle
//! load pulse. Measure both walking beams relative to the rear chassis.
#[path = "support/coupled.rs"]
mod resume;
use chrono_rs::{
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{set_steering, steering_state},
    wheeled::{Axle, WalkingBeamSpec},
};
use std::{collections::BTreeMap, env, f64::consts::PI, fs};

macro_rules! part {
    ($name:literal) => {
        (
            concat!("mtv/", $name, ".json"),
            include_str!(concat!("../../data/vehicle/mtv/", $name, ".json")),
        )
    };
}

fn main() {
    let mut args = env::args_os().skip(1);
    let bytes = fs::read(args.next().expect("expected walking-beam.bin")).unwrap();
    let csv = fs::read_to_string(args.next().expect("expected walking-beam.csv")).unwrap();
    let mut rows = csv.lines().skip(1);
    let parts = BTreeMap::from([
        part!("chassis/FMTV_Chassis"),
        part!("chassis/MTV_RearChassis"),
        part!("chassis/MTV_ChassisConnector"),
        part!("chassis/MTV_Balancer"),
        part!("suspension/FMTV_ToeBarLeafSpringAxle"),
        part!("suspension/MTV_SolidThreeLinkAxleF"),
        part!("suspension/MTV_SolidThreeLinkAxleR"),
        part!("wheel/FMTV_Wheel"),
        part!("brake/FMTV_BrakeShafts"),
        part!("steering/FMTV_RotaryArm"),
        part!("driveline/FMTV_Driveline4WD"),
    ]);
    // Use the C++ MTV_Solid3LinkAxle1/2 spindle moments in kg m².
    // Both rear JSON files specify zero X and Z moments.
    let spec = WalkingBeamSpec::from_json_with_spindle_inertia(
        include_str!("../../data/vehicle/mtv/vehicle/MTV_Vehicle_WalkingBeam.json"),
        &parts,
        Vec3::new(0.2700752, 0.4822912, 0.2700752),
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
    let vehicle = &car.vehicle;
    let [_, Axle::Truck(middle), Axle::Truck(rear)] = vehicle.axles.as_slice() else {
        panic!("expected two three-link rear axles")
    };
    let actuator = vehicle.steering[0].actuator();
    train.shafts[vehicle.line.drive].torque = 600.;
    let mut worst = 0_f64;
    for i in 0..=120 {
        let input = 0.02 * (1. - (PI * f64::from(i.min(24)) / 24.).cos());
        let load = if i > 24 && i <= 72 { 50000. } else { 0. };
        if i == 48 {
            (links, world, train) = resume::restore(&bytes).expect("invalid checkpoint");
        } else if i > 0 {
            assert!(set_steering(&mut world, actuator, input));
            world
                .body_mut(middle.spindles[0])
                .unwrap()
                .apply_force(Vec3::Z * load);
            links.step(&mut world, &mut train, 0.0002).unwrap();
        }
        if i % 3 != 0 {
            continue;
        }
        let arm = steering_state(&world, actuator).unwrap();
        let drive = train.shafts[vehicle.line.drive];
        let twist = world
            .torsion(car.torsion)
            .unwrap()
            .angle(world.bodies())
            .unwrap();
        let frame = car.rear.chassis.reference_frame(&world).unwrap();
        let pitch = car.balancer.beams.map(|id| {
            let axis = world.bodies()[id].direction_to_world(Vec3::X);
            let local = frame.rotation.conjugate().rotate(axis);
            local.z.atan2(local.x).to_degrees()
        });
        let native = [
            world.time(),
            arm.input,
            arm.displacement.to_degrees(),
            drive.torque,
            drive.speed,
            load,
            twist.to_degrees(),
        ]
        .into_iter()
        .chain(pitch)
        .chain(
            middle
                .springs
                .into_iter()
                .chain(rear.springs)
                .map(|id| world.spring_state(id).unwrap().force),
        );
        let mut fields = rows.next().expect("missing MTV sample").split(',');
        for (j, value) in native.enumerate() {
            let measured: f64 = fields.next().unwrap().parse().unwrap();
            let error = (value - measured).abs();
            let tolerance = if j >= 9 {
                worst = worst.max(error);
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
    println!("41 MTV walking beam samples, maximum spring force difference {worst:e} N");
}
