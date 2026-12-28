//! WheeledVehicle manifests with steering links or articulated chassis.
use super::{
    AxleSpec, BalancerSpec, BrakePart, DualWheels, MultiAxleDefinition, MultiAxleSpec,
    ShaftVehicleSpec, SimpleAxlesSpec, SimpleVehicleSpec, SteeringSpec, SuspensionSpec,
    TorsionTruckSpec, VehicleDefinition, VehicleSpec, WalkingBeamSpec, XwdVehicleSpec,
};
use crate::{
    antiroll::AntirollBarSpec,
    axle::{
        DoubleSpec, GenericSpec, GuidedSpec, LeafSpec, MultiLinkSpec, ReducedSpec, RigidAxleSpec,
        SaeSpec, SemiSpec, SingleSpec, SolidSpec, StrutSpec, ThreeLinkSpec, TruckSpec,
    },
    brake::{BrakeSpec, SimpleBrakeSpec},
    chassis::{ChassisSpec, ConnectorSpec},
    driveline::{ShaftSpec, SimpleDriveline},
    math::{Frame, Quat, Vec3},
    steering::{PitmanSpec, RackSpec, RotarySpec},
    vehicle_json::Object,
    wheel::WheelSpec,
};
use std::collections::BTreeMap;

pub(super) fn resolve<'a>(
    part: &Object,
    key: &str,
    parts: &BTreeMap<&str, &'a str>,
) -> Option<&'a str> {
    let name = part.string(key)?;
    if name.is_empty() || name.contains('\0') {
        return None;
    }
    parts.get(name).copied()
}

fn steering(part: &Object, parts: &BTreeMap<&str, &str>) -> Option<(SteeringSpec, Frame)> {
    if !part.only_keys(&["Input File", "Location", "Orientation", "Chassis Index"])
        || part.number_or("Chassis Index", -1.)? != -1.
    {
        return None;
    }
    let &[w, x, y, z] = part.numbers("Orientation")? else {
        return None;
    };
    let rotation = Quat::new(w, x, y, z);
    if rotation.norm() < f64::MIN_POSITIVE {
        return None;
    }
    let mount = Frame::new(part.vector("Location")?, rotation);
    let text = resolve(part, "Input File", parts)?;
    let spec = if let Some(rack) = RackSpec::from_json(text) {
        SteeringSpec::Rack(rack)
    } else if let Some(arm) = RotarySpec::from_json(text) {
        SteeringSpec::Rotary(arm)
    } else {
        SteeringSpec::Pitman(Box::new(PitmanSpec::from_json(text)?))
    };
    Some((spec, mount))
}

fn chassis(part: &Object, parts: &BTreeMap<&str, &str>, omit_contact: bool) -> Option<ChassisSpec> {
    let text = resolve(part, "Input File", parts)?;
    if !omit_contact {
        return ChassisSpec::from_json_with_parts(text, parts);
    }
    let mut spec = ChassisSpec::from_json(text)?;
    spec.has_contact = false;
    Some(spec)
}

fn articulation(
    root: &Object,
    parts: &BTreeMap<&str, &str>,
    omit_contact: bool,
) -> Option<SteeringSpec> {
    let [part] = root.objects("Rear Chassis")? else {
        return None;
    };
    if root.contains("Steering Subsystems")
        || !part.only_keys(&["Input File", "Connector Input File", "Chassis Index"])
        || part.number("Chassis Index")? != -1.
    {
        return None;
    }
    let rear = chassis(part, parts, omit_contact)?;
    let connector = ConnectorSpec::from_json(resolve(part, "Connector Input File", parts)?)?;
    if rear.front.is_none() || !matches!(connector, ConnectorSpec::Articulated { .. }) {
        return None;
    }
    Some(SteeringSpec::Articulated {
        rear: Box::new(rear),
        connector,
    })
}

fn hub_brake(text: &str) -> Option<SimpleBrakeSpec> {
    let spec = SimpleBrakeSpec::from_json(text)?;
    (!spec.tracked).then_some(spec)
}

pub(super) fn brake_part(text: &str) -> Option<BrakePart> {
    if let Some(hub) = hub_brake(text) {
        return Some(BrakePart::Hub(hub));
    }
    let spec = BrakeSpec::from_json(text)?;
    (!spec.tracked).then_some(BrakePart::Shaft(spec))
}

impl SuspensionSpec {
    /// The spec as the compiled C++ reads and installs it: [SaeSpec::with_compiled_quirks] for the SAE leaf spring axles,
    /// [MultiLinkSpec::compiled_quirks] for the multi-link, unchanged for the other templates.
    pub fn with_compiled_quirks(self) -> Self {
        match self {
            Self::Sae(s) => Self::Sae(Box::new(s.with_compiled_quirks())),
            Self::Multi(mut s) => {
                s.compiled_quirks = true;
                Self::Multi(s)
            }
            other => other,
        }
    }

    /// Read the suspension template once and pass the decoded part to its builder.
    pub fn from_json(text: &str) -> Option<Self> {
        let part = Object::parse_suspension(text)?;
        Some(match part.part()? {
            ("Suspension", "GenericWheeledSuspension" | "HendricksonPRIMAXX") => {
                Self::Generic(Box::new(GenericSpec::from_object(&part)?))
            }
            ("Suspension", "SAELeafspringAxle" | "SAEToeBarLeafspringAxle") => {
                Self::Sae(Box::new(SaeSpec::from_object(&part)?))
            }
            ("Suspension", "DoubleWishbone") => {
                Self::Double(Box::new(DoubleSpec::from_object(&part)?))
            }
            ("Suspension", "DoubleWishboneReduced") => {
                Self::Reduced(Box::new(ReducedSpec::from_object(&part)?))
            }
            ("Suspension", "MacPhersonStrut") => {
                Self::Strut(Box::new(StrutSpec::from_object(&part)?))
            }
            ("Suspension", "SolidAxle") => Self::Solid(Box::new(SolidSpec::from_object(&part)?)),
            ("Suspension", "SolidThreeLinkAxle" | "SolidBellcrankThreeLinkAxle") => {
                Self::Truck(Box::new(TruckSpec::from_object(&part)?))
            }
            ("Suspension", "SingleWishbone") => {
                Self::Single(Box::new(SingleSpec::from_object(&part)?))
            }
            ("Suspension", "MultiLink") => {
                Self::Multi(Box::new(MultiLinkSpec::from_object(&part)?))
            }
            ("Suspension", "ThreeLinkIRS") => {
                Self::Three(Box::new(ThreeLinkSpec::from_object(&part)?))
            }
            ("Suspension", "SemiTrailingArm") => {
                Self::Semi(Box::new(SemiSpec::from_object(&part)?))
            }
            ("Suspension", "LeafspringAxle" | "ToeBarLeafspringAxle") => {
                Self::Leaf(Box::new(LeafSpec::from_object(&part)?))
            }
            ("Suspension", "RigidSuspension" | "RigidPinnedAxle") => {
                Self::Rigid(RigidAxleSpec::from_object(&part)?)
            }
            _ => Self::Guided(Box::new(GuidedSpec::from_object(&part)?)),
        })
    }
}

pub(super) enum Mount {
    Main(Option<usize>),
    ArticulatedFront,
    ArticulatedRear,
    WalkingRear(Option<Vec3>),
    /// A leaf-spring axle on a rear chassis with a torsion connector.
    TorsionRear,
}

/// Parse one axle entry. `absent` gives the brake of an axle without brake files, for a trailer without brakes.
pub(super) fn axle<B>(
    part: &Object,
    parts: &BTreeMap<&str, &str>,
    mount: Mount,
    brake: fn(&str) -> Option<B>,
    absent: Option<fn() -> B>,
) -> Option<AxleSpec<B>> {
    let (steering_index, chassis_index) = match mount {
        Mount::Main(link) => (link.map_or(-1., |i| i as f64), -1.),
        Mount::ArticulatedFront => (-1., -1.),
        Mount::ArticulatedRear | Mount::WalkingRear(_) | Mount::TorsionRear => (-1., 0.),
    };
    let subchassis_index = if matches!(mount, Mount::WalkingRear(_)) {
        0.
    } else {
        -1.
    };
    if !part.only_keys(&[
        "Chassis Index",
        "Subchassis Index",
        "Suspension Input File",
        "Suspension Location",
        "Antirollbar Input File",
        "Antirollbar Location",
        "Steering Index",
        "Left Wheel Input File",
        "Right Wheel Input File",
        "Wheel Separation",
        "Left Inside Wheel Input File",
        "Right Inside Wheel Input File",
        "Left Outside Wheel Input File",
        "Right Outside Wheel Input File",
        "Left Brake Input File",
        "Right Brake Input File",
        "Tire Input File",
        "Output",
    ]) || (part.contains("Tire Input File") && part.string("Tire Input File").is_none())
        || (part.contains("Output") && part.boolean("Output").is_none())
        || part.number_or("Steering Index", -1.)? != steering_index
        || part.number_or("Chassis Index", -1.)? != chassis_index
        || part.number_or("Subchassis Index", -1.)? != subchassis_index
    {
        return None;
    }
    let input = |key| resolve(part, key, parts);
    let file = input("Suspension Input File")?;
    let suspension = if let Mount::WalkingRear(Some(inertia)) = mount {
        let part = Object::parse_suspension(file)?;
        SuspensionSpec::Truck(Box::new(TruckSpec::from_object_with_spindle_inertia(
            &part, inertia,
        )?))
    } else {
        SuspensionSpec::from_json(file)?
    };
    if matches!(mount, Mount::ArticulatedFront | Mount::ArticulatedRear) {
        if !matches!(suspension, SuspensionSpec::Rigid(_)) {
            return None;
        }
    } else if steering_index >= 0.
        && match &suspension {
            SuspensionSpec::Rigid(_) | SuspensionSpec::Three(_) | SuspensionSpec::Semi(_) => true,
            SuspensionSpec::Leaf(spec) => spec.steering.is_none(),
            SuspensionSpec::Truck(spec) => spec.steering.is_none(),
            SuspensionSpec::Guided(spec) => spec.base.steering.is_none(),
            SuspensionSpec::Sae(spec) => spec.base.steering.is_none(),
            SuspensionSpec::Generic(spec) => !spec.supports_steering(),
            _ => false,
        }
    {
        // A steered axle requires a tie rod or drag link.
        return None;
    }
    if steering_index < 0.
        && matches!(&suspension, SuspensionSpec::Generic(spec) if spec.requires_steering())
    {
        return None;
    }
    let bar = if part.contains("Antirollbar Input File") || part.contains("Antirollbar Location") {
        if matches!(
            suspension,
            SuspensionSpec::Rigid(_)
                | SuspensionSpec::Leaf(_)
                | SuspensionSpec::Guided(_)
                | SuspensionSpec::Solid(_)
                | SuspensionSpec::Truck(_)
                | SuspensionSpec::Sae(_)
        ) || matches!(&suspension, SuspensionSpec::Generic(spec) if !spec.supports_antiroll())
        {
            return None;
        }
        Some((
            AntirollBarSpec::from_json(input("Antirollbar Input File")?)?,
            part.vector("Antirollbar Location")?,
        ))
    } else {
        None
    };
    let pair = |left, right| {
        Some([
            WheelSpec::from_json(input(left)?)?,
            WheelSpec::from_json(input(right)?)?,
        ])
    };
    let (wheels, dual) = if part.contains("Wheel Separation") {
        let separation = part.number("Wheel Separation")?;
        if separation <= 0.
            || part.contains("Left Wheel Input File")
            || part.contains("Right Wheel Input File")
        {
            return None;
        }
        let outer = pair(
            "Left Outside Wheel Input File",
            "Right Outside Wheel Input File",
        )?;
        (
            pair(
                "Left Inside Wheel Input File",
                "Right Inside Wheel Input File",
            )?,
            Some(DualWheels { separation, outer }),
        )
    } else {
        if [
            "Left Inside Wheel Input File",
            "Right Inside Wheel Input File",
            "Left Outside Wheel Input File",
            "Right Outside Wheel Input File",
        ]
        .iter()
        .any(|key| part.contains(key))
        {
            return None;
        }
        (
            pair("Left Wheel Input File", "Right Wheel Input File")?,
            None,
        )
    };
    Some(AxleSpec {
        suspension,
        bar,
        location: part.vector("Suspension Location")?,
        wheels,
        dual,
        brakes: match absent {
            Some(none)
                if !part.contains("Left Brake Input File")
                    && !part.contains("Right Brake Input File") =>
            {
                [none(), none()]
            }
            _ => [
                brake(input("Left Brake Input File")?)?,
                brake(input("Right Brake Input File")?)?,
            ],
        },
    })
}

impl VehicleSpec {
    /// Resolve every input file by its exact key in the supplied map. No
    /// filesystem access or path normalization is performed. Tires are separate.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::shaft_manifest(text, parts, false, hub_brake)
    }

    /// Explicitly omit chassis collision geometry when loading the vehicle.
    /// Tire contact with the road is independent of this setting.
    pub fn from_json_without_contact(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::shaft_manifest(text, parts, true, hub_brake)
    }
}

impl ShaftVehicleSpec {
    /// Load a shaft driveline with a simple hub or shaft brake per wheel.
    /// A 4WD driveline may name the rear axle twice, as the compiled Duro and U401 do.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::shaft_manifest(text, parts, false, brake_part)
    }

    /// Omit chassis contact geometry while retaining wheel contact.
    pub fn from_json_without_contact(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::shaft_manifest(text, parts, true, brake_part)
    }
}

impl<B> VehicleDefinition<ShaftSpec, B> {
    fn shaft_manifest(
        text: &str,
        parts: &BTreeMap<&str, &str>,
        omit_contact: bool,
        brake: fn(&str) -> Option<B>,
    ) -> Option<Self> {
        Self::manifest(
            text,
            parts,
            omit_contact,
            brake,
            |file| {
                let line = ShaftSpec::from_json(file)?;
                Some((line, line.wheel_count(), true))
            },
            LineKind::Shaft,
        )
    }
}

impl SimpleVehicleSpec {
    /// Load a two-axle SimpleDriveline with simple or shaft brakes. If Wheelbase
    /// is omitted, use the longitudinal spacing of the suspension origins.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, false)
    }

    /// Explicitly omit chassis collision geometry while retaining tire contact.
    pub fn from_json_without_contact(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, true)
    }

    fn parse(text: &str, parts: &BTreeMap<&str, &str>, omit_contact: bool) -> Option<Self> {
        Self::manifest(
            text,
            parts,
            omit_contact,
            brake_part,
            |file| {
                let SimpleDriveline::Simple(line) = SimpleDriveline::from_json(file)? else {
                    return None;
                };
                Some((line, 4, false))
            },
            LineKind::Simple,
        )
    }
}

fn vehicle(
    text: &str,
    parts: &BTreeMap<&str, &str>,
    omit_contact: bool,
) -> Option<(Object, ChassisSpec)> {
    vehicle_root(text, parts, omit_contact, false)
}

fn vehicle_root(
    text: &str,
    parts: &BTreeMap<&str, &str>,
    omit_contact: bool,
    walking: bool,
) -> Option<(Object, ChassisSpec)> {
    let root = Object::parse_vehicle(text)?;
    if root.part()? != ("Vehicle", "WheeledVehicle")
        || root.contains("Subchassis") != walking
        || !root.only_keys(&[
            "Type",
            "Template",
            "Name",
            "Chassis",
            "Rear Chassis",
            "Subchassis",
            "Axles",
            "Steering Subsystems",
            "Driveline",
            "Wheelbase",
            "Minimum Turning Radius",
            "Maximum Steering Angle (deg)",
            "Powertrain",
        ])
        || (root.contains("Powertrain") && manifest_powertrain(&root).is_none())
    {
        return None;
    }
    // WheeledVehicle::Create takes any number for both limits.
    root.number_or("Minimum Turning Radius", 20.)?;
    root.number_or("Maximum Steering Angle (deg)", 0.)?;
    let base = root.object("Chassis")?;
    let drive = root.object("Driveline")?;
    if !base.only_keys(&["Input File"]) || !drive.only_keys(&["Input File", "Suspension Indexes"]) {
        return None;
    }
    let chassis = chassis(base, parts, omit_contact)?;
    chassis.driver?;
    Some((root, chassis))
}

/// The engine and transmission files of the `Powertrain` object of a
/// WheeledVehicle manifest, as WheeledVehicle::Create reads them with
/// create_powertrain (both keys required).
fn manifest_powertrain(root: &Object) -> Option<[String; 2]> {
    let power = root.object("Powertrain")?;
    if !power.only_keys(&["Engine Input File", "Transmission Input File"]) {
        return None;
    }
    Some([
        power.string("Engine Input File")?.to_owned(),
        power.string("Transmission Input File")?.to_owned(),
    ])
}

/// The files that WheeledVehicle::Create reads with create_powertrain and
/// create_tires: the engine and transmission files of the `Powertrain`
/// object and the `Tire Input File` of each axle, in axle order. The vehicle
/// parsers accept these keys and leave them to
/// [super::WheeledVehicle::from_manifest], as the C++ class does with both
/// flags false. A `Powertrain` object needs both file keys and no other,
/// and a tire file is a string, whatever the flags; C++ asserts the
/// powertrain keys only when it creates the powertrain.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ManifestFiles {
    /// Engine and transmission file names, or None without a `Powertrain`.
    pub powertrain: Option<[String; 2]>,
    /// The tire file of each axle, or None for an axle without one.
    pub tires: Vec<Option<String>>,
}

impl ManifestFiles {
    /// Read the files of a WheeledVehicle manifest. None for a text that is
    /// not a WheeledVehicle manifest or a key of the wrong type.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_vehicle(text)?;
        if root.part()? != ("Vehicle", "WheeledVehicle") {
            return None;
        }
        let powertrain = match root.contains("Powertrain") {
            true => Some(manifest_powertrain(&root)?),
            false => None,
        };
        let tires = root
            .objects("Axles")?
            .iter()
            .map(|axle| match axle.contains("Tire Input File") {
                true => axle.string("Tire Input File").map(|f| Some(f.to_owned())),
                false => Some(None),
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Self { powertrain, tires })
    }
}

/// `Minimum Turning Radius` in metres (20 when absent) and `Maximum Steering
/// Angle (deg)` in radians (None when absent), as WheeledVehicle::Create
/// reads them: any number, CH_DEG_TO_RAD being CH_PI / 180.
fn steering_limits(root: &Object) -> Option<(f64, Option<f64>)> {
    let radius = root.number_or("Minimum Turning Radius", 20.)?;
    let angle = match root.contains("Maximum Steering Angle (deg)") {
        true => Some(root.number("Maximum Steering Angle (deg)")? * (std::f64::consts::PI / 180.)),
        false => None,
    };
    Some((radius, angle))
}

// Avoid truncating fractional indices or saturating negative values to zero.
fn index(value: f64, count: usize) -> Option<usize> {
    (0..count).find(|&i| value == i as f64)
}

fn driven_axles(
    drive: &Object,
    wheels: Option<usize>,
    count: usize,
    shaft_pair: bool,
) -> Option<Vec<usize>> {
    let values = drive.numbers("Suspension Indexes")?;
    if !(1..=count).contains(&values.len()) || wheels.is_some_and(|n| 2 * values.len() != n) {
        return None;
    }
    let indices = values
        .iter()
        .map(|&v| index(v, count))
        .collect::<Option<Vec<_>>>()?;
    // ChShaftsDriveline4WD::Initialize attaches the two differential boxes independently.
    // Duro_Vehicle.cpp:255–256 and U401_Vehicle.cpp:125–126 put both on the rear axle.
    let rear_pair = shaft_pair && count == 2 && wheels == Some(4) && indices == [1, 1];
    (rear_pair || indices.windows(2).all(|p| p[0] < p[1])).then_some(indices)
}

impl MultiAxleSpec {
    /// Load two to four axles and their steering assignments from the supplied part catalog.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, false, shaft_line)
    }

    /// Explicitly omit chassis collision geometry while retaining tire contact.
    pub fn from_json_without_contact(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, true, shaft_line)
    }
}

fn shaft_line(text: &str) -> Option<(ShaftSpec, Option<usize>)> {
    let spec = ShaftSpec::from_json(text)?;
    Some((spec, Some(spec.wheel_count())))
}

impl XwdVehicleSpec {
    /// Read a SimpleDrivelineXWD vehicle, retaining the selected axle indices.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, false, xwd_line)
    }

    /// Explicitly omit chassis collision geometry while retaining tire contact.
    pub fn from_json_without_contact(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, true, xwd_line)
    }
}

fn xwd_line(text: &str) -> Option<(f64, Option<usize>)> {
    let SimpleDriveline::Xwd { bias } = SimpleDriveline::from_json(text)? else {
        return None;
    };
    Some((bias, None))
}

impl SimpleAxlesSpec {
    /// Read a vehicle with a SimpleDriveline on two of its axles or a SimpleDrivelineXWD on any of them.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, false, |text| {
            let line = SimpleDriveline::from_json(text)?;
            let wheels = matches!(line, SimpleDriveline::Simple(_)).then_some(4);
            Some((line, wheels))
        })
    }
}

impl<D> MultiAxleDefinition<D> {
    fn parse(
        text: &str,
        parts: &BTreeMap<&str, &str>,
        omit_contact: bool,
        driveline: impl FnOnce(&str) -> Option<(D, Option<usize>)>,
    ) -> Option<Self> {
        let (root, chassis) = vehicle(text, parts, omit_contact)?;
        let entries = root.objects("Axles")?;
        let mounts = root.objects("Steering Subsystems")?;
        if root.contains("Rear Chassis")
            || !(2..=4).contains(&entries.len())
            || !(1..=entries.len()).contains(&mounts.len())
        {
            return None;
        }
        let drive = root.object("Driveline")?;
        let (line, wheels) = driveline(resolve(drive, "Input File", parts)?)?;
        let driven = driven_axles(drive, wheels, entries.len(), false)?;
        // Identical catalog entries can have different mounts and actuators.
        let steering = mounts
            .iter()
            .map(|part| steering(part, parts))
            .collect::<Option<Vec<_>>>()?;
        let mut axles = Vec::with_capacity(entries.len());
        let mut steering_indices = Vec::with_capacity(entries.len());
        for entry in entries {
            let link = match entry.number_or("Steering Index", -1.)? {
                -1. => None,
                value => Some(index(value, steering.len())?),
            };
            axles.push(axle(entry, parts, Mount::Main(link), brake_part, None)?);
            steering_indices.push(link);
        }
        let wheelbase = root.number_or(
            "Wheelbase",
            axles.first()?.location.x - axles.last()?.location.x,
        )?;
        let (turning_radius, steering_angle) = steering_limits(&root)?;
        let result = Self {
            chassis,
            steering,
            steering_indices,
            axles,
            line,
            driven,
            tire: None,
            wheelbase,
            turning_radius,
            steering_angle,
        };
        result.valid_layout().then_some(result)
    }
}

impl WalkingBeamSpec {
    /// Load a walking-beam manifest. Both rear spindles must have valid inertia.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        Self::parse(text, parts, None)
    }

    /// Explicitly supply the rear spindle moments in kg·m² for files with
    /// [0, positive, 0] placeholders on both rear axles. Valid moments are
    /// never overwritten. The original catalog is left unchanged.
    pub fn from_json_with_spindle_inertia(
        text: &str,
        parts: &BTreeMap<&str, &str>,
        inertia: Vec3,
    ) -> Option<Self> {
        Self::parse(text, parts, Some(inertia))
    }

    fn parse(text: &str, parts: &BTreeMap<&str, &str>, inertia: Option<Vec3>) -> Option<Self> {
        let (root, main) = vehicle_root(text, parts, false, true)?;
        let [back] = root.objects("Rear Chassis")? else {
            return None;
        };
        let [beam] = root.objects("Subchassis")? else {
            return None;
        };
        let [front, middle, last] = root.objects("Axles")? else {
            return None;
        };
        let [mount] = root.objects("Steering Subsystems")? else {
            return None;
        };
        if !back.only_keys(&["Input File", "Connector Input File", "Chassis Index"])
            || back.number("Chassis Index")? != -1.
            || !beam.only_keys(&["Input File", "Subchassis Location", "Chassis Index"])
            || beam.number("Chassis Index")? != 0.
        {
            return None;
        }
        let rear = chassis(back, parts, false)?;
        let connector = ConnectorSpec::from_json(resolve(back, "Connector Input File", parts)?)?;
        let balancer = BalancerSpec::from_json(resolve(beam, "Input File", parts)?)?;
        let drive = root.object("Driveline")?;
        let (line, wheels) = shaft_line(resolve(drive, "Input File", parts)?)?;
        let axles = vec![
            axle(front, parts, Mount::Main(Some(0)), brake_part, None)?,
            axle(middle, parts, Mount::WalkingRear(inertia), brake_part, None)?,
            axle(last, parts, Mount::WalkingRear(inertia), brake_part, None)?,
        ];
        let spacing = axles[0].location.x - (main.rear.x - rear.front?.x + axles[2].location.x);
        let (turning_radius, steering_angle) = steering_limits(&root)?;
        let result = Self {
            vehicle: MultiAxleSpec {
                chassis: main,
                steering: vec![steering(mount, parts)?],
                steering_indices: vec![Some(0), None, None],
                axles,
                line,
                driven: driven_axles(drive, wheels, 3, false)?,
                tire: None,
                wheelbase: root.number_or("Wheelbase", spacing)?,
                turning_radius,
                steering_angle,
            },
            rear,
            connector,
            balancer,
            location: beam.vector("Subchassis Location")?,
        };
        result.valid_layout().then_some(result)
    }
}

impl TorsionTruckSpec {
    /// Load the manifest of a two-axle truck whose rear axle lies on a rear
    /// chassis with a torsion connector. `Wheelbase` defaults to the distance
    /// of the axles.
    pub fn from_json(text: &str, parts: &BTreeMap<&str, &str>) -> Option<Self> {
        let (root, main) = vehicle(text, parts, false)?;
        let [back] = root.objects("Rear Chassis")? else {
            return None;
        };
        let [front, last] = root.objects("Axles")? else {
            return None;
        };
        let [mount] = root.objects("Steering Subsystems")? else {
            return None;
        };
        if !back.only_keys(&["Input File", "Connector Input File", "Chassis Index"])
            || back.number("Chassis Index")? != -1.
        {
            return None;
        }
        let rear = chassis(back, parts, false)?;
        let connector = ConnectorSpec::from_json(resolve(back, "Connector Input File", parts)?)?;
        let drive = root.object("Driveline")?;
        let (line, wheels) = shaft_line(resolve(drive, "Input File", parts)?)?;
        let axles = vec![
            axle(front, parts, Mount::Main(Some(0)), brake_part, None)?,
            axle(last, parts, Mount::TorsionRear, brake_part, None)?,
        ];
        let spacing = axles[0].location.x - (main.rear.x - rear.front?.x + axles[1].location.x);
        let (turning_radius, steering_angle) = steering_limits(&root)?;
        let result = Self {
            vehicle: MultiAxleSpec {
                chassis: main,
                steering: vec![steering(mount, parts)?],
                steering_indices: vec![Some(0), None],
                axles,
                line,
                driven: driven_axles(drive, wheels, 2, true)?,
                tire: None,
                wheelbase: root.number_or("Wheelbase", spacing)?,
                turning_radius,
                steering_angle,
            },
            rear,
            connector,
        };
        result.valid_layout().then_some(result)
    }
}

pub(super) enum LineKind<B> {
    Shaft,
    Simple,
    /// Any driveline and the brake of an axle without brake files, see [super::ModelVehicleSpec].
    Model(fn() -> B),
}

impl<D, B> VehicleDefinition<D, B> {
    pub(super) fn manifest(
        text: &str,
        parts: &BTreeMap<&str, &str>,
        omit_contact: bool,
        brake: fn(&str) -> Option<B>,
        driveline: fn(&str) -> Option<(D, usize, bool)>,
        kind: LineKind<B>,
    ) -> Option<Self> {
        let (root, chassis) = vehicle(text, parts, omit_contact)?;
        let drive = root.object("Driveline")?;
        let articulated = root.contains("Rear Chassis");
        let (simple, absent) = match kind {
            LineKind::Shaft => (false, None),
            LineKind::Simple => (true, None),
            LineKind::Model(none) => (false, Some(none)),
        };
        let model = absent.is_some();
        let (steering, mount) = if articulated {
            if simple || model {
                return None;
            }
            (articulation(&root, parts, omit_contact)?, Frame::IDENTITY)
        } else {
            let [mounting] = root.objects("Steering Subsystems")? else {
                return None;
            };
            steering(mounting, parts)?
        };
        let [front, rear] = root.objects("Axles")? else {
            return None;
        };
        let (front_mount, rear_mount) = if articulated {
            (Mount::ArticulatedFront, Mount::ArticulatedRear)
        } else {
            (Mount::Main(Some(0)), Mount::Main(None))
        };
        let axles = [
            axle(front, parts, front_mount, brake, absent)?,
            axle(rear, parts, rear_mount, brake, absent)?,
        ];
        // Compare suspension mounts in the main chassis frame at zero yaw.
        let rear_origin = match &steering {
            SteeringSpec::Articulated { rear, .. } => chassis.rear.x - rear.front?.x,
            _ => 0.,
        };
        let spacing = axles[0].location.x - (rear_origin + axles[1].location.x);
        // The suspension points of a model class can hold the distance between its axles
        // (artcar::ARTcar_Vehicle): its suspensions share one location and it declares the wheelbase.
        let together = simple || (model && root.contains("Wheelbase"));
        if !spacing.is_finite() || spacing < 0. || (spacing == 0. && !together) {
            return None;
        }
        // Chrono's fallback compares local suspension coordinates even when
        // the mounts lie on different chassis sections. ACV reports 1 m
        // despite 3 m between axles. Both Polaris mounts have local X=0.
        let wheelbase = if root.contains("Wheelbase") {
            let declared = root.number("Wheelbase")?;
            if declared <= 0. {
                return None;
            }
            declared
        } else {
            let local = axles[0].location.x - axles[1].location.x;
            if !local.is_finite() || local < 0. || (local == 0. && !simple) {
                return None;
            }
            local
        };
        let (line, wheels, shafts) = driveline(resolve(drive, "Input File", parts)?)?;
        // A driveline that takes any number of axles gives 0 wheels.
        let wheels = (wheels > 0).then_some(wheels);
        let driven = driven_axles(drive, wheels, axles.len(), shafts && !articulated)?;
        let (turning_radius, steering_angle) = steering_limits(&root)?;
        Some(Self {
            chassis,
            steering,
            mount,
            axles,
            line,
            driven,
            tire: None,
            wheelbase,
            turning_radius,
            steering_angle,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    macro_rules! fmi {
        ($name:literal) => {
            include_str!(concat!("../../../data/vehicle/fmi/wheeled_vehicle/", $name))
        };
    }
    const VEHICLE: &str = fmi!("Vehicle.json");
    fn parts() -> BTreeMap<&'static str, &'static str> {
        macro_rules! inputs {
            ($($path:literal),*) => { BTreeMap::from([$(($path, fmi!($path))),*]) };
        }
        inputs!(
            "Chassis.json",
            "DoubleWishboneFront.json",
            "DoubleWishboneRear.json",
            "PitmanArm.json",
            "Wheel.json",
            "BrakeSimple_Front.json",
            "BrakeSimple_Rear.json",
            "Driveline2WD.json"
        )
    }

    #[test]
    fn references_are_exact_and_part_roles_are_checked() {
        let mut files = parts();
        let spec = VehicleSpec::from_json(VEHICLE, &files).unwrap();
        assert_eq!(spec.driven, [1]);
        assert!(spec.tire.is_none());
        assert_eq!(spec.wheelbase, 3.378);
        assert!(
            VehicleSpec::from_json(&VEHICLE.replace("Wheel.json", "./Wheel.json"), &files)
                .is_none()
        );
        for (name, replacement) in [
            (
                "Chassis.json",
                include_str!("../../../data/vehicle/mtv/chassis/MTV_RearChassis.json"),
            ),
            (
                "Chassis.json",
                include_str!("../../../data/vehicle/M113/chassis/M113_Chassis_box.json"),
            ),
            (
                "DoubleWishboneFront.json",
                include_str!("../../../data/vehicle/generic/suspension/RigidSuspension.json"),
            ),
            (
                "BrakeSimple_Rear.json",
                include_str!("../../../data/vehicle/M113/brake/M113_TrackBrakeSimple.json"),
            ),
            ("Wheel.json", fmi!("PitmanArm.json")),
        ] {
            let original = files.insert(name, replacement).unwrap();
            assert!(VehicleSpec::from_json(VEHICLE, &files).is_none(), "{name}");
            files.insert(name, original);
        }
        files.remove("Wheel.json");
        assert!(VehicleSpec::from_json(VEHICLE, &files).is_none());
    }

    #[test]
    fn suspension_references_require_matching_steering_and_antiroll_mounts() {
        let mut files = parts();
        let generic = include_str!(
            "../../../data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_replica.json"
        );
        files.insert("DoubleWishboneFront.json", generic);
        files.insert(
            "Bar.json",
            include_str!("../../../data/vehicle/generic/antirollbar/AntirollBarRSD.json"),
        );
        let with_bar = VEHICLE.replace(
            r#""Steering Index": 0,"#,
            r#""Steering Index": 0, "Antirollbar Input File": "Bar.json", "Antirollbar Location": [1, 0, 0],"#,
        );
        let car = VehicleSpec::from_json(&with_bar, &files).unwrap();
        assert!(car.axles[0].bar.is_some());
        let disconnected = generic.replace(r#""Body1": "Steering""#, r#""Body1": "Chassis""#);
        let duplicate = generic.replace(
            r#""Antiroll Body": "LCA""#,
            r#""Antiroll Body": ["LCA", "Left"]"#,
        );
        for bad in [&disconnected, &duplicate] {
            files.insert("DoubleWishboneFront.json", bad);
            assert!(VehicleSpec::from_json(&with_bar, &files).is_none());
        }
        files.insert("DoubleWishboneFront.json", generic);
        // A named Steering endpoint cannot fall back to the unsteered rear axle.
        let rear = files.insert("DoubleWishboneRear.json", generic).unwrap();
        assert!(VehicleSpec::from_json(VEHICLE, &files).is_none());
        files.insert("DoubleWishboneRear.json", rear);
        for part in [
            include_str!(
                "../../../data/vehicle/uaz/suspension/UAZBUS_FrontSAELeafspringAxle_replica.json"
            ),
            include_str!("../../../data/vehicle/uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json"),
        ] {
            files.insert("DoubleWishboneFront.json", part);
            assert!(VehicleSpec::from_json(VEHICLE, &files).is_some());
            assert!(VehicleSpec::from_json(&with_bar, &files).is_none());
        }
        files.insert(
            "DoubleWishboneFront.json",
            include_str!("../../../data/vehicle/uaz/suspension/UAZBUS_RearSAELeafspringAxle.json"),
        );
        assert!(VehicleSpec::from_json(VEHICLE, &files).is_none());
    }

    #[test]
    fn redundant_primaxx_links_hold_under_steering_and_drive_torque() {
        use crate::{
            coupled::Couplings,
            joints::Solver,
            math::Vec3,
            physics::System,
            shaft::checkpoint::Train,
            steering::{set_steering, steering_state},
        };
        macro_rules! part {
            ($name:literal) => {
                (
                    concat!("generic/", $name, ".json"),
                    include_str!(concat!("../../../data/vehicle/generic/", $name, ".json")),
                )
            };
        }
        let files = BTreeMap::from([
            part!("chassis/Chassis"),
            part!("suspension/HendricksonPRIMAXX"),
            part!("wheel/WheelSimple"),
            part!("brake/BrakeSimple"),
            part!("steering/PitmanArm"),
            part!("driveline/Driveline2WD"),
        ]);
        let manifest =
            include_str!("../../../data/vehicle/generic/vehicle/Vehicle_HendricksonPRIMAXX.json");
        let spec = VehicleSpec::from_json(manifest, &files).unwrap();
        for solver in [Solver::Psor, Solver::BarzilaiBorwein] {
            let mut world = System::new(Vec3::ZERO);
            world.joint_solver = solver;
            let mut train = Train::default();
            let mut links = Couplings::default();
            let car = spec
                .install(
                    &mut world,
                    &mut train,
                    &mut links,
                    Frame::IDENTITY,
                    0.,
                    [0.; 4],
                )
                .unwrap();
            let actuator = car.steering.actuator();
            assert!(set_steering(&mut world, actuator, 0.0001));
            train.shafts[car.line.drive].torque = 10.;
            // The mirror-symmetric rods introduce redundant constraint rows.
            // Keep driving after the steering transient has settled.
            for _ in 0..5 {
                links.step(&mut world, &mut train, 0.0001).unwrap();
            }
            let state = steering_state(&world, actuator).unwrap();
            assert!(state.target.abs() > 1e-6);
            assert!((state.displacement - state.target).abs() < 1e-7);
            let torques = car.line.spindle_torques(&train).unwrap();
            assert_eq!(torques.len(), 2);
            assert!(torques.iter().all(|x| x.is_finite() && x.abs() > 1e-6));
        }
    }

    #[test]
    fn rejects_bad_metadata_extra_mechanisms_and_miswired_steering() {
        let files = parts();
        for text in [
            VEHICLE.replace("WheeledVehicle", "TrackedVehicle"),
            VEHICLE.replace("3.378", "0"),
            VEHICLE.replace("7.62", r#""7.62""#),
            VEHICLE.replace("30.23", r#""30.23""#),
            VEHICLE.replace("0.98699637, 0, 0.16074256, 0", "0, 0, 0, 0"),
            VEHICLE.replace("0.98699637, 0, 0.16074256, 0", "1, 0, 0"),
            VEHICLE.replace("-1.688965", "2"),
            VEHICLE.replace(r#""Steering Index": 0"#, r#""Steering Index": 0.5"#),
            VEHICLE.replace(r#""Steering Index": 0,"#, ""),
            VEHICLE.replace(
                r#""Steering Index": 0,"#,
                r#""Steering Index": 0, "Wheel Separation": 0.1,"#,
            ),
            VEHICLE.replace(
                r#""Suspension Input File":"#,
                r#""Antirollbar Input File":"bar.json","Suspension Input File":"#,
            ),
            VEHICLE.replace(
                r#""DoubleWishboneRear.json","#,
                r#""DoubleWishboneRear.json","Steering Index":0,"#,
            ),
            VEHICLE.replacen('{', r#"{"Rear Chassis":[{}],"#, 1),
            VEHICLE.replacen('{', r#"{"Subchassis":[{}],"#, 1),
            VEHICLE.replace(r#""Axles": ["#, r#""Axles": [{},"#),
        ] {
            assert!(VehicleSpec::from_json(&text, &files).is_none(), "{text}");
        }
        // WheeledVehicle::Create keeps a negative angle.
        let spec = VehicleSpec::from_json(&VEHICLE.replace("30.23", "-1"), &files).unwrap();
        assert_eq!(spec.steering_angle, Some(-std::f64::consts::PI / 180.));
    }

    #[test]
    fn driven_axle_indices_must_match_shaft_count_and_order() {
        let mut files = parts();
        let manifest = |indexes| VEHICLE.replace("[ 1 ]", indexes);
        assert_eq!(
            VehicleSpec::from_json(&manifest("[0]"), &files)
                .unwrap()
                .driven,
            [0]
        );
        for invalid in ["[0,1]", "[1,1]", "[1.5]", "[-1]", "[2]"] {
            assert!(
                VehicleSpec::from_json(&manifest(invalid), &files).is_none(),
                "{invalid}"
            );
        }
        files.insert(
            "Driveline2WD.json",
            include_str!("../../../data/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.json"),
        );
        assert_eq!(
            VehicleSpec::from_json(&manifest("[0,1]"), &files)
                .unwrap()
                .driven,
            [0, 1]
        );
        assert_eq!(
            VehicleSpec::from_json(&manifest("[1,1]"), &files)
                .unwrap()
                .driven,
            [1, 1]
        );
        for invalid in [
            "[0]", "[1]", "[1,0]", "[0,0]", "[0,2]", "[1.5,1]", "[-1,1]", "[1,1,1]",
        ] {
            assert!(
                VehicleSpec::from_json(&manifest(invalid), &files).is_none(),
                "{invalid}"
            );
        }
    }

    macro_rules! files {
        ($($name:literal),+ $(,)?) => {
            BTreeMap::from([$(($name, include_str!(concat!("../../../data/vehicle/",$name)))),+])
        };
    }

    const ACV: &str = include_str!("../../../data/vehicle/articulated_chassis/ACV_Vehicle.json");

    fn articulated_parts() -> BTreeMap<&'static str, &'static str> {
        files!(
            "articulated_chassis/ACV_FrontChassis.json",
            "articulated_chassis/ACV_RearChassis.json",
            "articulated_chassis/ACV_Connector.json",
            "articulated_chassis/ACV_RigidSuspension.json",
            "articulated_chassis/ACV_Wheel.json",
            "articulated_chassis/ACV_BrakeSimple.json",
            "articulated_chassis/ACV_Driveline2WD.json",
        )
    }

    #[test]
    fn articulated_vehicle_resolves_pivot_and_preserves_declared_wheelbase() {
        let mut files = articulated_parts();
        let spec = VehicleSpec::from_json(ACV, &files).unwrap();
        assert_eq!(spec.mount, Frame::IDENTITY);
        assert_eq!(spec.driven, [0]);
        assert_eq!(spec.wheelbase, 1.);
        let SteeringSpec::Articulated { rear, connector } = spec.steering else {
            panic!("expected an articulated vehicle");
        };
        assert_eq!(
            connector,
            ConnectorSpec::Articulated {
                max_angle: 30f64.to_radians()
            }
        );
        assert_eq!(spec.chassis.rear.x - rear.front.unwrap().x, -2.);
        assert!(spec
            .axles
            .iter()
            .all(|a| a.bar.is_none() && matches!(a.suspension, SuspensionSpec::Rigid(_))));
        let key = "articulated_chassis/ACV_Driveline2WD.json";
        let all = ACV.replace("[ 0 ]", "[ 0, 1 ]");
        files.insert(
            key,
            include_str!("../../../data/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.json"),
        );
        assert_eq!(VehicleSpec::from_json(&all, &files).unwrap().driven, [0, 1]);
        files.insert(
            key,
            include_str!("../../../data/vehicle/hmmwv/driveline/HMMWV_DrivelineSimple.json"),
        );
        assert!(SimpleVehicleSpec::from_json(&all, &files).is_none());
    }

    #[test]
    fn local_wheelbase_and_default_attachment_indices() {
        let files = articulated_parts();
        let acv = ACV
            .replace(r#""Wheelbase": 1.0,"#, "")
            .replace(r#""Chassis Index": -1,"#, "")
            .replace(
                r#""Suspension Input File":"#,
                r#""Steering Index":-1,"Suspension Input File":"#,
            );
        assert!(!acv.contains("Wheelbase"));
        assert_eq!(VehicleSpec::from_json(&acv, &files).unwrap().wheelbase, 1.);
        let fmi = VEHICLE
            .replace(r#""Wheelbase": 3.378,"#, "")
            .replace(
                r#""Input File": "PitmanArm.json""#,
                r#""Chassis Index":-1,"Input File":"PitmanArm.json""#,
            )
            .replace(
                r#""Suspension Location":"#,
                r#""Chassis Index":-1,"Subchassis Index":-1,"Suspension Location":"#,
            );
        let files = parts();
        assert_eq!(
            VehicleSpec::from_json(&fmi, &files).unwrap().wheelbase,
            2. * 1.688965
        );
        for bad in [
            fmi.replace(r#""Chassis Index":-1"#, r#""Chassis Index":0"#),
            fmi.replace(r#""Subchassis Index":-1"#, r#""Subchassis Index":0"#),
            fmi.replace(r#""Chassis Index":-1"#, r#""Chassis Index":"-1""#),
        ] {
            assert_ne!(bad, fmi);
            assert!(VehicleSpec::from_json(&bad, &files).is_none());
        }
    }

    #[test]
    fn articulated_mounts_and_connector_must_match_roles() {
        let mut files = articulated_parts();
        for bad in [
            ACV.replacen(r#""Chassis Index": -1"#, r#""Chassis Index": 0"#, 1),
            ACV.replace("-1, // attached to main chassis", "0,"),
            ACV.replace(r#""Chassis Index": 0,"#, r#""Chassis Index": -1,"#),
            ACV.replace(r#""Chassis Index": 0,"#, ""),
            ACV.replace(r#""Rear Chassis": ["#, r#""Rear Chassis": [{},"#),
            ACV.replacen('{', r#"{"Steering Subsystems":[{}],"#, 1),
            ACV.replace(
                r#""Suspension Input File":"#,
                r#""Steering Index":0,"Suspension Input File":"#,
            ),
            ACV.replace(
                r#""Suspension Input File":"#,
                r#""Antirollbar Location":[0,0,0],"Suspension Input File":"#,
            ),
            ACV.replace("ACV_RearChassis.json", "ACV_FrontChassis.json"),
        ] {
            assert_ne!(bad, ACV);
            assert!(VehicleSpec::from_json(&bad, &files).is_none(), "{bad}");
        }
        // WheeledVehicle::Create keeps any declared angle of an articulated vehicle.
        let edited = ACV.replace(
            r#""Maximum Steering Angle (deg)": 0"#,
            r#""Maximum Steering Angle (deg)": 2"#,
        );
        assert_ne!(edited, ACV);
        let spec = VehicleSpec::from_json(&edited, &files).unwrap();
        assert_eq!(
            spec.steering_angle,
            Some(2. * (std::f64::consts::PI / 180.))
        );
        let connector = "articulated_chassis/ACV_Connector.json";
        let original = files
            .insert(
                connector,
                r#"{"Type":"ChassisConnector","Template":"ChassisConnectorHitch","Name":"Hitch"}"#,
            )
            .unwrap();
        assert!(VehicleSpec::from_json(ACV, &files).is_none());
        files.insert(connector, original);
        files.insert(
            "articulated_chassis/ACV_RigidSuspension.json",
            fmi!("DoubleWishboneRear.json"),
        );
        assert!(VehicleSpec::from_json(ACV, &files).is_none());
    }

    #[test]
    fn articulated_contact_opt_out_applies_to_both_bodies() {
        for key in [
            "articulated_chassis/ACV_FrontChassis.json",
            "articulated_chassis/ACV_RearChassis.json",
        ] {
            let mut files = articulated_parts();
            let contact = files[key].replacen('{', r#"{"Contact":{},"#, 1);
            files.insert(key, &contact);
            assert!(VehicleSpec::from_json(ACV, &files).is_none());
            let spec = VehicleSpec::from_json_without_contact(ACV, &files).unwrap();
            assert!(!spec.chassis.has_contact);
            assert!(
                matches!(spec.steering, SteeringSpec::Articulated{rear,..} if !rear.has_contact)
            );
        }
    }

    const POLARIS: &str = include_str!("../../../data/vehicle/Polaris/Polaris.json");
    const SIMPLE: &str =
        include_str!("../../../data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_simple.json");

    #[test]
    fn polaris_uses_shaft_brakes_and_zero_origin_spacing() {
        let mut files = files!(
            "Polaris/Polaris_Chassis.json",
            "Polaris/Polaris_Front_DoubleWishbone.json",
            "Polaris/Polaris_Rear_TrailingArm.json",
            "Polaris/Polaris_Wheel.json",
            "Polaris/Polaris_BrakeShafts.json",
            "Polaris/Polaris_PitmanArm.json",
            "Polaris/Polaris_Antirollbar.json",
            "Polaris/Polaris_DrivelineSimple.json",
        );
        let spec = SimpleVehicleSpec::from_json(POLARIS, &files).unwrap();
        assert_eq!(spec.wheelbase, 0.);
        let declared = POLARIS.replacen('{', r#"{"Wheelbase":2.71526,"#, 1);
        assert_eq!(
            SimpleVehicleSpec::from_json(&declared, &files)
                .unwrap()
                .wheelbase,
            2.71526
        );
        assert_eq!(spec.driven, [0, 1]);
        assert!(matches!(spec.axles[1].suspension, SuspensionSpec::Three(_)));
        assert!(spec.axles[1].bar.is_some());
        for brake in spec.axles.iter().flat_map(|a| &a.brakes) {
            assert!(
                matches!(brake, BrakePart::Shaft(b) if b.inertia == 0.4 && b.max_torque == 2000.)
            );
        }
        assert!(VehicleSpec::from_json(POLARIS, &files).is_none());
        files.insert(
            "Polaris/Polaris_BrakeShafts.json",
            include_str!("../../../data/vehicle/M113/brake/M113_TrackBrakeShafts.json"),
        );
        assert!(SimpleVehicleSpec::from_json(POLARIS, &files).is_none());
    }

    #[test]
    fn hmmwv_simple_hub_brakes_and_contact_opt_out() {
        let mut files = files!(
            "hmmwv/chassis/HMMWV_Chassis.json",
            "hmmwv/suspension/HMMWV_DoubleWishboneFront.json",
            "hmmwv/suspension/HMMWV_DoubleWishboneRear.json",
            "hmmwv/wheel/HMMWV_Wheel.json",
            "hmmwv/brake/HMMWV_BrakeSimple_Front.json",
            "hmmwv/brake/HMMWV_BrakeSimple_Rear.json",
            "hmmwv/steering/HMMWV_PitmanArm.json",
            "hmmwv/driveline/HMMWV_DrivelineSimple.json",
        );
        let spec = SimpleVehicleSpec::from_json(SIMPLE, &files).unwrap();
        assert_eq!(spec.wheelbase, 3.378);
        assert_eq!(spec.driven, [0, 1]);
        assert!(spec
            .axles
            .iter()
            .flat_map(|a| &a.brakes)
            .all(|b| matches!(b, BrakePart::Hub(_))));
        assert!(VehicleSpec::from_json(SIMPLE, &files).is_none());
        let omitted = SIMPLE.replace(r#""Wheelbase": 3.378,"#, "");
        assert_eq!(
            SimpleVehicleSpec::from_json(&omitted, &files)
                .unwrap()
                .wheelbase,
            2. * 1.688965
        );
        for bad in [
            SIMPLE.replace("3.378", "0"),
            SIMPLE.replace("3.378", r#""3.378""#),
            SIMPLE.replace("[ 0, 1 ]", "[1,0]"),
            SIMPLE.replace("[ 0, 1 ]", "[0]"),
            omitted.replace("-1.688965", "2"),
        ] {
            assert!(
                SimpleVehicleSpec::from_json(&bad, &files).is_none(),
                "{bad}"
            );
        }
        files.insert(
            "hmmwv/chassis/HMMWV_Chassis.json",
            include_str!("../../../data/vehicle/M113/chassis/M113_Chassis_box.json"),
        );
        assert!(SimpleVehicleSpec::from_json(SIMPLE, &files).is_none());
        let spec = SimpleVehicleSpec::from_json_without_contact(SIMPLE, &files).unwrap();
        assert!(!spec.chassis.has_contact);
        files.insert(
            "hmmwv/driveline/HMMWV_DrivelineSimple.json",
            include_str!("../../../data/vehicle/truck/json/truck_DrivelineSimpleXWD.json"),
        );
        assert!(SimpleVehicleSpec::from_json_without_contact(SIMPLE, &files).is_none());
    }
}
