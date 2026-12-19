//! Reduced HMMWV with rack steering, four-wheel drive, an automatic
//! transmission, simple hub brakes and Fiala tires. Mounts follow
//! HMMWV_VehicleReduced.cpp. Use the ordinary coupled solver to advance it.
use crate::{
    axle::{ReducedAxle, ReducedSpec},
    brake::SimpleBrakeSpec,
    coupled::Couplings,
    driveline::Driveline4WD,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    powertrain::{ShaftPowertrain, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    steering::{Rack, RackSpec},
    wheel::{FialaTire, WheelSpec},
};

// Embed the same part files for both the native and browser targets.
macro_rules! part {
    ($name:literal) => {
        include_str!(concat!("../../data/vehicle/hmmwv/", $name, ".json"))
    };
}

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
        if !speed.is_finite()
            || !spin.iter().all(|v| v.is_finite())
            || !frame.position.is_finite()
            || !frame.rotation.is_finite()
            || frame.rotation.norm() < f64::MIN_POSITIVE
        {
            return None;
        }
        let frame = Frame::new(frame.position, frame.rotation);
        let mut body = Body::new(2086.52, frame.transform_point(Self::COM)).ok()?;
        body.orientation = frame.rotation;
        body.inertia = Vec3::new(1078.52, 2955.66, 3570.20);
        body.velocity = frame.rotation.rotate(speed * Vec3::X);
        body.validate().ok()?;

        let mut scene = world.clone();
        let mut shafts = train.clone();
        let mut links = couplings.clone();
        let chassis = scene.add_body(body);
        // Convert the original mounts in inches to chassis COM coordinates.
        let mount = |x, z| 0.0254 * Vec3::new(x, 0., z) - Self::COM;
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
        let line = Driveline4WD::hmmwv(
            &scene,
            &mut shafts,
            &mut links,
            chassis,
            [
                front.shafts[0],
                front.shafts[1],
                rear.shafts[0],
                rear.shafts[1],
            ],
        )?;
        let power = ShaftPowertrainSpec::from_json(
            part!("powertrain/HMMWV_EngineShafts"),
            part!("powertrain/HMMWV_AutomaticTransmissionShafts"),
        )?
        .install(&scene, &mut shafts, &mut links, chassis, line.drive)?;

        let rim = WheelSpec::from_json(part!("wheel/HMMWV_Wheel"))?;
        let tire = FialaTire::from_json(part!("tire/HMMWV_FialaTire"))?;
        let pads = [
            SimpleBrakeSpec::from_json(part!("brake/HMMWV_BrakeSimple_Front"))?,
            SimpleBrakeSpec::from_json(part!("brake/HMMWV_BrakeSimple_Rear"))?,
        ];
        let mut wheels = [0; 4];
        let mut brakes = [0; 4];
        for (i, axle) in [front, rear].iter().enumerate() {
            for j in 0..2 {
                let corner = 2 * i + j;
                brakes[corner] = pads[i].install(&mut scene, axle.hubs[j], false)?;
                wheels[corner] = scene.add_wheel(axle.spindles[j], rim, 0., Some(tire.clone()))?;
            }
        }
        *world = scene;
        *train = shafts;
        *couplings = links;
        Some(Self {
            chassis,
            rack,
            front,
            rear,
            wheels,
            brakes,
            line,
            power,
        })
    }
}
