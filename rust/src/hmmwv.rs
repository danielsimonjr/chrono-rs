//! Full and reduced HMMWV assemblies with four-wheel drive, an automatic
//! transmission, simple hub brakes and Fiala tires. Use the coupled solver
//! to advance either vehicle.
use crate::{
    axle::{DoubleAxle, DoubleSpec, ReducedAxle, ReducedSpec},
    brake::SimpleBrakeSpec,
    chassis::{Chassis, ChassisSpec},
    coupled::Couplings,
    driveline::Driveline4WD,
    math::{Frame, Quat, Vec3},
    physics::System,
    powertrain::{ShaftPowertrain, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    steering::{PitmanArm, PitmanSpec, Rack, RackSpec},
    wheel::{FialaTire, WheelSpec},
};

// Embed the same part files for both the native and browser targets.
macro_rules! part {
    ($name:literal) => {
        include_str!(concat!("../../data/vehicle/hmmwv/", $name, ".json"))
    };
}

/// Reduced wishbones and a rack mounted as in HMMWV_VehicleReduced.cpp.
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
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let mount_frame = install_chassis(&mut scene, frame, speed, spin)?;
        let chassis = mount_frame.body;
        let reference = mount_frame.reference;
        // Convert the original mounts in inches to chassis COM coordinates.
        let mount = |x, z| reference.transform_point(0.0254 * Vec3::new(x, 0., z));
        let rack = RackSpec::from_json(part!("steering/HMMWV_RackPinion"))?.install(
            &mut scene,
            chassis,
            Frame::new(mount(56.735, 3.174), Quat::IDENTITY),
        )?;
        let front = ReducedSpec::from_json(part!("suspension/HMMWV_DoubleWishboneReducedFront"))?
            .install(
            &mut scene,
            &mut shafts,
            &mut links,
            chassis,
            mount(66.59, 1.039),
            [spin[0], spin[1]],
            Some(rack.link),
        )?;
        let rear = ReducedSpec::from_json(part!("suspension/HMMWV_DoubleWishboneReducedRear"))?
            .install(
                &mut scene,
                &mut shafts,
                &mut links,
                chassis,
                mount(-66.4, 1.039),
                [spin[2], spin[3]],
                None,
            )?;
        let gear = running_gear(
            &mut scene,
            &mut shafts,
            &mut links,
            chassis,
            [front.shafts, rear.shafts],
            [front.hubs, rear.hubs],
            [front.spindles, rear.spindles],
        )?;
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(Self {
            chassis,
            rack,
            front,
            rear,
            wheels: gear.wheels,
            brakes: gear.brakes,
            line: gear.line,
            power: gear.power,
        })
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
        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let mount_frame = install_chassis(&mut scene, frame, speed, spin)?;
        let chassis = mount_frame.body;
        let reference = mount_frame.reference;
        // HMMWV_Vehicle_4WD.json specifies mounts in the chassis reference frame.
        let pitman = PitmanSpec::from_json(part!("steering/HMMWV_PitmanArm"))?.install(
            &mut scene,
            chassis,
            Frame::new(
                reference.transform_point(Vec3::new(1.24498, 0., 0.101322)),
                Quat::new(0.98699637, 0., 0.16074256, 0.),
            ),
        )?;
        let front = DoubleSpec::from_json(part!("suspension/HMMWV_DoubleWishboneFront"))?.install(
            &mut scene,
            &mut shafts,
            &mut links,
            chassis,
            reference.transform_point(Vec3::new(1.688965, 0., 0.)),
            [spin[0], spin[1]],
            Some(pitman.link),
        )?;
        let rear = DoubleSpec::from_json(part!("suspension/HMMWV_DoubleWishboneRear"))?.install(
            &mut scene,
            &mut shafts,
            &mut links,
            chassis,
            reference.transform_point(Vec3::new(-1.688965, 0., 0.)),
            [spin[2], spin[3]],
            None,
        )?;
        let gear = running_gear(
            &mut scene,
            &mut shafts,
            &mut links,
            chassis,
            [front.shafts, rear.shafts],
            [front.hubs, rear.hubs],
            [front.spindles, rear.spindles],
        )?;
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(Self {
            chassis,
            pitman,
            front,
            rear,
            wheels: gear.wheels,
            brakes: gear.brakes,
            line: gear.line,
            power: gear.power,
        })
    }
}

fn install_chassis(
    world: &mut System,
    frame: Frame,
    speed: f64,
    spin: [f64; 4],
) -> Option<Chassis> {
    if !spin.into_iter().all(f64::is_finite) {
        return None;
    }
    let spec = ChassisSpec::from_json(part!("chassis/HMMWV_Chassis"))?;
    let chassis = spec.install(world, frame, speed, false)?;
    // Suspension and driveline axes are aligned with the body for this model.
    (chassis.reference.rotation == Quat::IDENTITY).then_some(chassis)
}

struct RunningGear {
    wheels: [usize; 4],
    brakes: [usize; 4],
    line: Driveline4WD,
    power: ShaftPowertrain,
}

fn running_gear(
    scene: &mut System,
    shafts: &mut Train,
    links: &mut Couplings,
    chassis: usize,
    axles: [[usize; 2]; 2],
    hubs: [[usize; 2]; 2],
    spindles: [[usize; 2]; 2],
) -> Option<RunningGear> {
    let line = Driveline4WD::hmmwv(
        scene,
        shafts,
        links,
        chassis,
        [axles[0][0], axles[0][1], axles[1][0], axles[1][1]],
    )?;
    let power = ShaftPowertrainSpec::from_json(
        part!("powertrain/HMMWV_EngineShafts"),
        part!("powertrain/HMMWV_AutomaticTransmissionShafts"),
    )?
    .install(scene, shafts, links, chassis, line.drive)?;

    let rim = WheelSpec::from_json(part!("wheel/HMMWV_Wheel"))?;
    let tire = FialaTire::from_json(part!("tire/HMMWV_FialaTire"))?;
    let pads = [
        SimpleBrakeSpec::from_json(part!("brake/HMMWV_BrakeSimple_Front"))?,
        SimpleBrakeSpec::from_json(part!("brake/HMMWV_BrakeSimple_Rear"))?,
    ];
    let mut wheels = [0; 4];
    let mut brakes = [0; 4];
    for i in 0..2 {
        for j in 0..2 {
            let corner = 2 * i + j;
            brakes[corner] = pads[i].install(scene, hubs[i][j], false)?;
            wheels[corner] = scene.add_wheel(spindles[i][j], rim, 0., Some(tire.clone()))?;
        }
    }
    Some(RunningGear {
        wheels,
        brakes,
        line,
        power,
    })
}
