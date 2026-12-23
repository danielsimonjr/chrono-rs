//! Full and reduced HMMWV assemblies with four-wheel drive, an automatic
//! transmission, simple hub brakes and Fiala tires. Use the coupled solver
//! to advance either vehicle.
use crate::{
    axle::{DoubleAxle, ReducedAxle, ReducedSpec},
    brake::SimpleBrakeSpec,
    chassis::ChassisSpec,
    coupled::Couplings,
    driveline::{Driveline4WD, ShaftSpec},
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::{ShaftPowertrain, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    steering::{ColumnSpec, PitmanArm, PitmanSpec, Rack, RackSpec},
    wheel::{FialaTire, WheelSpec},
    wheeled::{Axle, AxleSpec, Steering, SteeringSpec, SuspensionSpec, Vehicle, VehicleSpec},
};

// Embed the same part files for both the native and browser targets.
macro_rules! part {
    ($name:literal) => {
        include_str!(concat!("../../data/vehicle/hmmwv/", $name, ".json"))
    };
}

/// Pitman arm and steering column of `hmmwv::HMMWV_PitmanArmShafts` (from
/// ChPitmanArmShafts), both read from its description in
/// [crate::vehicle_models]: the arm by [PitmanSpec::from_json], the column
/// (gear ratio 780/30, inertia 0.05 kg.m2, torsional stiffness 2 * 180/pi
/// N.m/rad) by [crate::vehicle_models::pitman_column]. A `rigid_column` has no
/// spring, as with `rigid_connection` in the C++ constructor.
pub fn pitman_arm_shafts(rigid_column: bool) -> Option<(PitmanSpec, ColumnSpec)> {
    let arm = PitmanSpec::from_json(&crate::vehicle_models::json("HMMWV_PitmanArmShafts")?)?;
    let column = crate::vehicle_models::pitman_column("HMMWV_PitmanArmShafts", rigid_column)?;
    Some((arm, column))
}

/// Reduced wishbones and a rack from the data/vehicle/hmmwv part files,
/// mounted at the HMMWV_VehicleReduced.cpp locations. No C++ vehicle file
/// uses these reduced suspension files, and their values differ from the
/// chrono_models classes: the front shock damps at 60068 N·s/m where
/// HMMWV_DoubleWishboneReducedFront uses 128.25 lbf·s/in (about 22460 N·s/m),
/// and the JSON Fiala tire damps at 7500 N·s/m where HMMWV_FialaTire uses 75.
/// Component IDs to retain alongside a [Couplings] checkpoint.
/// Each four-element array is ordered front left, front right, rear left, rear right.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HmmwvReduced {
    pub chassis: usize,
    pub rack: Rack,
    pub front: ReducedAxle,
    pub rear: ReducedAxle,
    pub wheels: [usize; 4],
    pub brakes: [usize; 4],
    pub line: Driveline4WD,
    pub power: ShaftPowertrain,
}

impl HmmwvReduced {
    /// COM in the vehicle reference frame, from HMMWV_Chassis.cpp.
    pub const COM: Vec3 = Vec3::new(0.056, 0., 0.213);

    /// Install a complete vehicle without changing gravity, terrain or solver settings.
    /// The pose is that of the chassis reference frame, with X forward and Z up.
    /// Speed is forward in m/s. Spin is relative to each upright about local +Y in rad/s.
    /// All three systems remain unchanged on failure.
    pub fn install(
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<Self> {
        let mount = |x, z| 0.0254 * Vec3::new(x, 0., z);
        let wheels = [WheelSpec::from_json(part!("wheel/HMMWV_Wheel"))?; 2];
        let spec = VehicleSpec {
            chassis: ChassisSpec::from_json(part!("chassis/HMMWV_Chassis"))?,
            steering: SteeringSpec::Rack(RackSpec::from_json(part!("steering/HMMWV_RackPinion"))?),
            mount: Frame::new(mount(56.735, 3.174), Quat::IDENTITY),
            axles: [
                AxleSpec {
                    suspension: SuspensionSpec::Reduced(Box::new(ReducedSpec::from_json(part!(
                        "suspension/HMMWV_DoubleWishboneReducedFront"
                    ))?)),
                    location: mount(66.59, 1.039),
                    wheels,
                    dual: None,
                    bar: None,
                    brakes: [SimpleBrakeSpec::from_json(part!("brake/HMMWV_BrakeSimple_Front"))?;
                        2],
                },
                AxleSpec {
                    suspension: SuspensionSpec::Reduced(Box::new(ReducedSpec::from_json(part!(
                        "suspension/HMMWV_DoubleWishboneReducedRear"
                    ))?)),
                    location: mount(-66.4, 1.039),
                    wheels,
                    dual: None,
                    bar: None,
                    brakes: [SimpleBrakeSpec::from_json(part!("brake/HMMWV_BrakeSimple_Rear"))?; 2],
                },
            ],
            line: ShaftSpec::from_json(part!("driveline/HMMWV_Driveline4WD"))?,
            driven: vec![0, 1],
            tire: Some(FialaTire::from_json(part!("tire/HMMWV_FialaTire"))?),
            wheelbase: 3.378,
            // HMMWV_Vehicle.h: GetMinTurningRadius and GetMaxSteeringAngle.
            turning_radius: 7.62,
            steering_angle: Some(30.23 * (std::f64::consts::PI / 180.)),
        };
        spec.install_with(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |car, world, train, links| {
                let (line, power) = powertrain(&car, world, train, links)?;
                let (Steering::Rack(rack), Axle::Reduced(front), Axle::Reduced(rear)) =
                    (car.steering, car.front, car.rear)
                else {
                    return None;
                };
                Some(Self {
                    chassis: car.chassis.body,
                    rack,
                    front: *front,
                    rear: *rear,
                    wheels: car.wheels,
                    brakes: car.brakes,
                    line,
                    power,
                })
            },
        )
    }
}

/// Rigid upper and lower control arms and a Pitman steering linkage.
/// Component IDs to retain alongside a [Couplings] checkpoint.
/// Each four-element array is ordered front left, front right, rear left, rear right.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HmmwvFull {
    pub chassis: usize,
    pub pitman: PitmanArm,
    pub front: DoubleAxle,
    pub rear: DoubleAxle,
    pub wheels: [usize; 4],
    pub brakes: [usize; 4],
    pub line: Driveline4WD,
    pub power: ShaftPowertrain,
}

impl HmmwvFull {
    /// COM in the vehicle reference frame, from HMMWV_Chassis.cpp.
    pub const COM: Vec3 = HmmwvReduced::COM;

    /// Install a complete vehicle without changing gravity, terrain or solver settings.
    /// The pose is that of the chassis reference frame, with X forward and Z up.
    /// Speed is forward in m/s. Spin is relative to each upright about local +Y in rad/s.
    /// All three systems remain unchanged on failure.
    pub fn install(
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        frame: Frame,
        speed: f64,
        spin: [f64; 4],
    ) -> Option<Self> {
        // Use the same manifest, part names and parser as a caller supplying a catalog.
        macro_rules! catalog {
            ($($name:literal),+) => {
                std::collections::BTreeMap::from([$((concat!("hmmwv/", $name, ".json"), part!($name))),+])
            };
        }
        let parts = catalog!(
            "chassis/HMMWV_Chassis",
            "steering/HMMWV_PitmanArm",
            "suspension/HMMWV_DoubleWishboneFront",
            "suspension/HMMWV_DoubleWishboneRear",
            "wheel/HMMWV_Wheel",
            "brake/HMMWV_BrakeSimple_Front",
            "brake/HMMWV_BrakeSimple_Rear",
            "driveline/HMMWV_Driveline4WD"
        );
        let mut spec = VehicleSpec::from_json(part!("vehicle/HMMWV_Vehicle_4WD"), &parts)?;
        spec.tire = Some(FialaTire::from_json(part!("tire/HMMWV_FialaTire"))?);
        spec.install_with(
            (world, train, couplings),
            frame,
            speed,
            spin,
            |car, world, train, links| {
                let (line, power) = powertrain(&car, world, train, links)?;
                let (Steering::Pitman(pitman), Axle::Double(front), Axle::Double(rear)) =
                    (car.steering, car.front, car.rear)
                else {
                    return None;
                };
                Some(Self {
                    chassis: car.chassis.body,
                    pitman,
                    front: *front,
                    rear: *rear,
                    wheels: car.wheels,
                    brakes: car.brakes,
                    line,
                    power,
                })
            },
        )
    }
}

fn powertrain(
    vehicle: &Vehicle,
    world: &System,
    train: &mut Train,
    links: &mut Couplings,
) -> Option<(Driveline4WD, ShaftPowertrain)> {
    let line = Driveline4WD::from_ids(&vehicle.line)?;
    let power = ShaftPowertrainSpec::from_json(
        part!("powertrain/HMMWV_EngineShafts"),
        part!("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )?
    .install(world, train, links, vehicle.chassis.body, line.drive)?;
    Some((line, power))
}
