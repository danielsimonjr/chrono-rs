//! A wheeled trailer: a rear chassis, the connector to the pulling chassis and the axles.
use super::{
    json::{axle, resolve, Mount},
    Axle, AxleSpec, MountedWheels,
};
use crate::{
    antiroll::AntirollBar,
    brake::SimpleBrakeSpec,
    chassis::{Chassis, ChassisSpec, ConnectorSpec},
    coupled::Couplings,
    math::Quat,
    physics::System,
    shaft::checkpoint::Train,
    vehicle_json::Object,
    wheel::FialaTire,
};
use std::collections::BTreeMap;

/// A WheeledTrailer of chrono_vehicle: a rear chassis with its front connector, the connector subsystem and axles.
/// An axle has no steering and no driveline. A brake is optional and a hub brake only.
#[derive(Clone, Debug)]
pub struct TrailerSpec {
    pub chassis: ChassisSpec,
    pub connector: ConnectorSpec,
    pub axles: Vec<AxleSpec<Option<SimpleBrakeSpec>>>,
    /// Optional tire model shared by all wheels. Defaults to bare rims.
    pub tire: Option<FialaTire>,
}

/// Handles of an installed trailer. The connector joint and the actuator follow [crate::chassis::ConnectedChassis].
pub struct TrailerAssembly {
    pub chassis: Chassis,
    pub joint: usize,
    pub actuator: Option<usize>,
    pub axles: Vec<Axle>,
    /// Inner wheel bodies of each axle: left, right.
    pub wheels: Vec<[usize; 2]>,
    pub bars: Vec<Option<AntirollBar>>,
    /// Hub brake IDs of each axle where the trailer has brakes.
    pub brakes: Vec<[Option<usize>; 2]>,
}

fn hub_brake(text: &str) -> Option<Option<SimpleBrakeSpec>> {
    let spec = SimpleBrakeSpec::from_json(text)?;
    (!spec.tracked).then_some(Some(spec))
}

impl TrailerSpec {
    /// Parse a "WheeledTrailer" file. Every input file is resolved by its exact key in `parts`.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        if root.string("Type")? != "Trailer"
            || root.string("Template")? != "WheeledTrailer"
            || !root.only_keys(&["Name", "Type", "Template", "Chassis", "Connector", "Axles"])
        {
            return None;
        }
        let part = |key| {
            let object = root.object(key)?;
            object
                .only_keys(&["Input File"])
                .then(|| resolve(object, "Input File", parts))?
        };
        let chassis = ChassisSpec::from_json_with_parts(part("Chassis")?, parts)?;
        chassis.front.as_ref()?;
        let connector = ConnectorSpec::from_json(part("Connector")?)?;
        let axles = root
            .objects("Axles")?
            .iter()
            .map(|entry| axle(entry, parts, Mount::Main(None), hub_brake, Some(|| None)))
            .collect::<Option<Vec<_>>>()?;
        (!axles.is_empty()).then_some(Self {
            chassis,
            connector,
            axles,
            tire: None,
        })
    }

    /// Mount the rear chassis on `front` and assemble the axles on it, with the initial wheel spins `spin` in rad/s.
    /// The world, the shafts and the couplings are unchanged on failure.
    pub fn install(
        &self,
        world: &mut System,
        shafts: &mut Train,
        links: &mut Couplings,
        front: &Chassis,
        spin: [f64; 2],
    ) -> Option<TrailerAssembly> {
        if !spin.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut scene = world.clone();
        let mut train = shafts.clone();
        let mut couplings = links.clone();
        let assembly =
            self.install_on_trial(&mut scene, &mut train, &mut couplings, front, spin)?;
        *world = scene;
        *shafts = train;
        *links = couplings;
        Some(assembly)
    }

    /// The caller discards all three trial systems on failure.
    pub(crate) fn install_on_trial(
        &self,
        scene: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        front: &Chassis,
        spin: [f64; 2],
    ) -> Option<TrailerAssembly> {
        let attached = self.chassis.attach(scene, front, self.connector)?;
        let rear = attached.chassis;
        // The suspension constructors use chassis-local directions.
        if rear.reference.rotation != Quat::IDENTITY {
            return None;
        }
        let mut assembly = TrailerAssembly {
            chassis: rear,
            joint: attached.joint,
            actuator: attached.actuator,
            axles: Vec::new(),
            wheels: Vec::new(),
            bars: Vec::new(),
            brakes: Vec::new(),
        };
        for spec in &self.axles {
            let axle = spec.install_suspension(scene, train, couplings, rear, spin, None)?;
            let MountedWheels { bar, inner, outer } =
                spec.install_wheels(scene, rear, &axle, self.tire.as_ref())?;
            // Dual wheels are not part of the trailer templates.
            if outer.is_some() {
                return None;
            }
            let mut brakes = [None; 2];
            for (j, hub) in axle.hubs().into_iter().enumerate() {
                if let Some(b) = &spec.brakes[j] {
                    brakes[j] = Some(b.install(scene, hub, false)?);
                }
            }
            assembly.bars.push(bar);
            assembly.wheels.push(inner);
            assembly.brakes.push(brakes);
            assembly.axles.push(axle);
        }
        Some(assembly)
    }
}
