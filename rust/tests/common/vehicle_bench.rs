//! Reduced HMMWV, shared by the open-loop and closed-loop steering comparisons.
use chrono_rs::{
    axle::ReducedSpec,
    chassis::ChassisSpec,
    coupled::Couplings,
    joints::Solver,
    math::{Frame, Quat, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::{Rack, RackSpec},
    terrain::Terrain,
    wheel::{FialaTire, TMeasyTire, WheelSpec},
};

const CHASSIS: &str = include_str!("../../../data/vehicle/hmmwv/chassis/HMMWV_Chassis.json");
const RACK: &str = include_str!("../../../data/vehicle/hmmwv/steering/HMMWV_RackPinion.json");
const FRONT: &str =
    include_str!("../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json");
const REAR: &str =
    include_str!("../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json");
pub const FIALA: &str = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json");
pub const RIM: &str = include_str!("../../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json");

pub struct Bench {
    pub world: System,
    pub train: Train,
    pub couplings: Couplings,
    pub base: usize,
    pub rack: Rack,
    /// Wheel, spindle, shock, tie rod, shaft and body coupling, FL FR RL RR.
    pub corners: Vec<(usize, usize, usize, usize, usize, usize)>,
}

pub fn vehicle_bench(road: bool) -> Bench {
    vehicle_bench_with_hubs(road, false).0
}

pub fn vehicle_bench_with_hubs(road: bool, stop: bool) -> (Bench, Vec<usize>) {
    let mut world = System::new(-9.81 * Vec3::Z);
    world.joint_solver = Solver::BarzilaiBorwein;
    let mut train = Train::default();
    let mut couplings = Couplings::default();
    let chassis = ChassisSpec::from_json(CHASSIS)
        .unwrap()
        .install(&mut world, Frame::IDENTITY, 3., false)
        .unwrap();
    let base = chassis.body;
    let mount =
        chassis.reference * Frame::new(Vec3::new(1.688965 - 0.25, 0., 0.054), Quat::IDENTITY);
    let rack = RackSpec::from_json(RACK)
        .unwrap()
        .install(&mut world, base, mount)
        .unwrap();
    let rim = WheelSpec::from_json(RIM).unwrap();
    let mut corners = Vec::new();
    let mut hubs = Vec::new();
    let spin = if road { 6.8 } else { 0. };
    if road {
        *world.wheel_terrain_mut() = Terrain::flat(-0.466, 0.5).unwrap();
        world
            .wheel_terrain_mut()
            .add_patch(
                Frame::new(Vec3::new(0., 5., -0.466), Quat::IDENTITY),
                200.,
                10.,
                0.75,
            )
            .unwrap();
    }
    for (source, offset, steering) in [(FRONT, 1.688965, Some(rack.link)), (REAR, -1.688965, None)]
    {
        let axle = ReducedSpec::from_json(source)
            .unwrap()
            .install_with_hubs(
                &mut world,
                &mut train,
                &mut couplings,
                base,
                chassis.reference.transform_point(Vec3::X * offset),
                [spin; 2],
                steering,
                stop,
            )
            .unwrap();
        hubs.extend(axle.hubs);
        for i in 0..2 {
            let spindle = axle.spindles[i];
            let wheel = if stop {
                let tire = TMeasyTire::from_json(include_str!(
                    "../../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"
                ))
                .unwrap();
                world.add_tmeasy_wheel(spindle, rim, 0., tire).unwrap()
            } else {
                let tire = road.then(|| FialaTire::from_json(FIALA).unwrap());
                world.add_wheel(spindle, rim, 0., tire).unwrap()
            };
            corners.push((
                wheel,
                spindle,
                axle.shocks[i],
                axle.rods[i][4],
                axle.shafts[i],
                axle.couplings[i],
            ));
        }
    }
    (
        Bench {
            world,
            train,
            couplings,
            base,
            rack,
            corners,
        },
        hubs,
    )
}
