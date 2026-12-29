//! The truck vehicle classes of chrono_models/vehicle as installed vehicles:
//! their axles, `Get(Spring|Shock)...`, `LogHardpointLocations` and `DebugLog`.
//!
//! [install] reads the description of a class ([super::json]) with the reader
//! of its layout. The logs return data in SI units; the C++ methods print them
//! to the console. Lengths are in m, speeds in m/s, forces in N.
use super::trucks::{self, RollStabilizer};
use crate::{
    axle::{NamedViolation, TsdaQuery},
    coupled::Couplings,
    json::Value,
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::Train,
    steering::Subsystem,
    wheeled::{
        Axle, MultiAxleSpec, ShaftVehicleSpec, Steering, SteeringSpec, SuspensionSpec,
        TorsionTruckSpec, TrailerSpec, WalkingBeamSpec,
    },
};
use std::collections::BTreeMap;

/// The vehicles that [install] takes. `Kraz` is `Kraz_tractor` with
/// `Kraz_trailer` on its chassis; a name that ends in `_Shafts` is the class
/// constructed with `BrakeType::SHAFTS` where the plain name has
/// `BrakeType::SIMPLE`.
pub const TRUCK_VEHICLES: [&str; 13] = [
    "Duro_Vehicle",
    "U401_Vehicle",
    "Kraz",
    "MTV_Vehicle",
    "Kraz_tractor",
    "MTV_Vehicle_Shafts",
    "LMTV_Vehicle",
    "LMTV_Vehicle_Shafts",
    "UAZBUS_Vehicle",
    "UAZBUS_Vehicle_Shafts",
    "UAZBUS_SAEVehicle",
    "mrole_VehicleFull",
    "mrole_VehicleFull_Shafts",
];

/// `OutputInformation::OUT_SPRINGS` of [TruckVehicle::debug_log].
pub const OUT_SPRINGS: u32 = 1;
/// `OutputInformation::OUT_SHOCKS`.
pub const OUT_SHOCKS: u32 = 2;
/// `OutputInformation::OUT_CONSTRAINTS`.
pub const OUT_CONSTRAINTS: u32 = 4;

/// An installed vehicle of [TRUCK_VEHICLES].
#[derive(Clone, Debug)]
pub struct TruckVehicle {
    /// The chassis bodies: the main chassis, then the rear chassis of the MTV
    /// and LMTV or the trailer chassis of `Kraz`.
    pub chassis: Vec<usize>,
    /// The axles in vehicle order, for `Kraz` the three of the tractor then
    /// the three of the trailer.
    pub axles: Vec<Axle>,
    pub steerings: Vec<(SteeringSpec, Steering)>,
    /// The roll stabilizer of `Duro_Vehicle`.
    pub stabilizer: Option<RollStabilizer>,
}

/// One block of `DebugLog(OUT_CONSTRAINTS)`.
#[derive(Clone, Debug, PartialEq)]
pub struct ViolationBlock {
    /// Index of the axle, or of the steering subsystem when `side` is None.
    pub index: usize,
    /// 0 left, 1 right; None for a steering subsystem.
    pub side: Option<usize>,
    pub joints: Vec<NamedViolation>,
}

/// What `DebugLog(what)` reports. A part that `what` leaves out is empty.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DebugLog {
    /// Length, deformation and force of the left and right spring per axle.
    pub springs: Vec<[TsdaQuery; 2]>,
    /// Length, velocity and force of the left and right shock per axle.
    pub shocks: Vec<[TsdaQuery; 2]>,
    /// The joints of the suspensions by axle and side, then of the steerings.
    pub constraints: Vec<ViolationBlock>,
}

// Reads the description `name` with the reader `read` and the files it names.
pub(super) fn spec<T>(name: &str, read: fn(&str, &BTreeMap<&str, &str>) -> Option<T>) -> Option<T> {
    let files = super::input_files(name)?;
    let parts = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
    read(&super::json(name)?, &parts)
}

fn steerings(
    specs: Vec<(SteeringSpec, Frame)>,
    ids: Vec<Steering>,
) -> Vec<(SteeringSpec, Steering)> {
    specs.into_iter().map(|(s, _)| s).zip(ids).collect()
}

/// `Initialize` of the vehicle class `name` (one of [TRUCK_VEHICLES]) with its
/// reference frame at `frame`, the forward speed `speed` (m/s) and the
/// spindle speeds `spin` (rad/s) of `SetInitWheelAngVel`: front left, front
/// right, rear left, rear right. Every steered axle takes the front speeds and
/// every other axle the rear ones, as `mrole_VehicleFull::Initialize` does; so
/// do `Kraz_tractor` and its trailer, whose C++ classes start at rest.
/// None, with the three systems unchanged, for another name, an invalid pose
/// or a value that is not finite.
pub fn install(
    name: &str,
    (world, train, links): (&mut System, &mut Train, &mut Couplings),
    frame: Frame,
    speed: f64,
    spin: [f64; 4],
) -> Option<TruckVehicle> {
    let [fl, fr, rl, rr] = spin;
    let six = [fl, fr, rl, rr, rl, rr];
    match name {
        "Duro_Vehicle" => {
            let spec = spec(name, ShaftVehicleSpec::from_json)?;
            let (car, s) = trucks::install_duro(&spec, (world, train, links), frame, speed, spin)?;
            Some(TruckVehicle {
                chassis: vec![car.chassis.body],
                axles: vec![car.front, car.rear],
                steerings: vec![(spec.steering, car.steering)],
                stabilizer: Some(s),
            })
        }
        "U401_Vehicle" | "UAZBUS_Vehicle" | "UAZBUS_Vehicle_Shafts" | "UAZBUS_SAEVehicle" => {
            let spec = spec(name, ShaftVehicleSpec::from_json)?;
            let car = spec.install(world, train, links, frame, speed, spin)?;
            Some(TruckVehicle {
                chassis: vec![car.chassis.body],
                axles: vec![car.front, car.rear],
                steerings: vec![(spec.steering, car.steering)],
                stabilizer: None,
            })
        }
        "Kraz_tractor" => {
            let spec = spec(name, MultiAxleSpec::from_json)?;
            let car = spec.install(world, train, links, frame, speed, &six)?;
            Some(TruckVehicle {
                chassis: vec![car.chassis.body],
                axles: car.axles,
                steerings: steerings(spec.steering, car.steering),
                stabilizer: None,
            })
        }
        "Kraz" => {
            // Both or neither: share one trial across tractor and trailer.
            let tractor = spec("Kraz_tractor", MultiAxleSpec::from_json)?;
            let trailer = spec("Kraz_trailer", TrailerSpec::from_json)?;
            let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
            let car = tractor.install_on_trial(&mut w, &mut t, &mut l, frame, speed, &six)?;
            let back = trailer.install_on_trial(&mut w, &mut t, &mut l, &car.chassis, [rl, rr])?;
            (*world, *train, *links) = (w, t, l);
            Some(TruckVehicle {
                chassis: vec![car.chassis.body, back.chassis.body],
                axles: car.axles.into_iter().chain(back.axles).collect(),
                steerings: steerings(tractor.steering, car.steering),
                stabilizer: None,
            })
        }
        "MTV_Vehicle" | "MTV_Vehicle_Shafts" => {
            let spec = spec(name, WalkingBeamSpec::from_json)?;
            let car = spec.install(world, train, links, frame, speed, &six)?;
            Some(TruckVehicle {
                chassis: vec![car.vehicle.chassis.body, car.rear.chassis.body],
                axles: car.vehicle.axles,
                steerings: steerings(spec.vehicle.steering, car.vehicle.steering),
                stabilizer: None,
            })
        }
        "LMTV_Vehicle" | "LMTV_Vehicle_Shafts" => {
            let spec = spec(name, TorsionTruckSpec::from_json)?;
            let car = spec.install(world, train, links, frame, speed, &spin)?;
            Some(TruckVehicle {
                chassis: vec![car.vehicle.chassis.body, car.rear.chassis.body],
                axles: car.vehicle.axles,
                steerings: steerings(spec.vehicle.steering, car.vehicle.steering),
                stabilizer: None,
            })
        }
        "mrole_VehicleFull" | "mrole_VehicleFull_Shafts" => {
            let spec = spec(name, MultiAxleSpec::from_json)?;
            let rates = [fl, fr, fl, fr, rl, rr, rl, rr];
            let car = spec.install(world, train, links, frame, speed, &rates)?;
            Some(TruckVehicle {
                chassis: vec![car.chassis.body],
                axles: car.axles,
                steerings: steerings(spec.steering, car.steering),
                stabilizer: None,
            })
        }
        _ => None,
    }
}

impl TruckVehicle {
    /// `DebugLog(what)` of the vehicle classes, `what` a mask of [OUT_SPRINGS],
    /// [OUT_SHOCKS] and [OUT_CONSTRAINTS]; other bits report nothing, as in
    /// C++. Values are in SI units, which the C++ log prints too:
    /// Kraz_tractor.cpp:182-212 labels the same numbers inch and lbf. The
    /// constraint blocks hold every joint of [Axle::constraint_violations].
    /// None when the IDs no longer match `world`.
    pub fn debug_log(&self, world: &System, what: u32) -> Option<DebugLog> {
        let axles: Vec<&Axle> = self.axles.iter().collect();
        let pairs = |query: fn(&[&Axle], &System, usize, usize) -> Option<TsdaQuery>| {
            (0..axles.len())
                .map(|a| Some([query(&axles, world, a, 0)?, query(&axles, world, a, 1)?]))
                .collect::<Option<Vec<_>>>()
        };
        let mut log = DebugLog::default();
        if what & OUT_SPRINGS != 0 {
            log.springs = pairs(trucks::spring_query)?;
        }
        if what & OUT_SHOCKS != 0 {
            log.shocks = pairs(trucks::shock_query)?;
        }
        if what & OUT_CONSTRAINTS != 0 {
            for (index, axle) in self.axles.iter().enumerate() {
                for side in 0..2 {
                    log.constraints.push(ViolationBlock {
                        index,
                        side: Some(side),
                        joints: axle.constraint_violations(world, side)?,
                    });
                }
            }
            for (index, (spec, steering)) in self.steerings.iter().enumerate() {
                let part = match (spec, steering) {
                    (SteeringSpec::Rack(s), Steering::Rack(a)) => Subsystem::Rack(s, a),
                    (SteeringSpec::Rotary(s), Steering::Rotary(a)) => Subsystem::Rotary(s, a),
                    (SteeringSpec::Pitman(s), Steering::Pitman(a)) => Subsystem::Pitman(s, a),
                    _ => return None,
                };
                log.constraints.push(ViolationBlock {
                    index,
                    side: None,
                    joints: part.constraint_violations(world)?,
                });
            }
        }
        Some(log)
    }
}

type Names = &'static [(&'static str, &'static str)];

// The points of `LogHardpointLocations` of the suspension templates that SuspensionSpec::hardpoint_locations does not
// know, in the order of the PointId: the point name and the key of the description that holds it (`Create` of the JSON
// class of the template).
const SHOCK: [(&str, &str); 2] = [
    ("SHOCK_A", "Shock|Location Axle"),
    ("SHOCK_C", "Shock|Location Chassis"),
];
const KNUCKLE: [(&str, &str); 3] = [
    ("KNUCKLE_L", "Knuckle|Location Lower"),
    ("KNUCKLE_U", "Knuckle|Location Upper"),
    ("KNUCKLE_DRL", "Knuckle|Location Draglink"),
];
const SPRING: [(&str, &str); 2] = [
    ("SPRING_A", "Spring|Location Axle"),
    ("SPRING_C", "Spring|Location Chassis"),
];
const AUXILIARY: [(&str, &str); 2] = [
    ("SPRING_A", "Auxiliary Spring|Location Axle"),
    ("SPRING_C", "Auxiliary Spring|Location Chassis"),
];
const SPINDLE: (&str, &str) = ("SPINDLE", "Spindle|COM");
const STEERED: [(&str, &str); 4] = [
    ("TIEROD_K", "Tierod|Location Knuckle"),
    SPINDLE,
    ("KNUCKLE_CM", "Knuckle|COM"),
    ("DRAGLINK_C", "Draglink|Location Chassis"),
];
const TUBE: (&str, &str) = ("AXLE_C", "Axle Tube|Location Connector Chassis");
const STABILIZER: (&str, &str) = ("STABI_CON", "Axle Tube|Location Stabilizer");
const WATT: [(&str, &str); 4] = [
    ("WATT_CNT_LE", "Watt Mechanism|Location Left Link to Center"),
    (
        "WATT_CNT_RI",
        "Watt Mechanism|Location Right Link to Center",
    ),
    ("WATT_LE_CH", "Watt Mechanism|Location Left Link to Chassis"),
    (
        "WATT_RI_CH",
        "Watt Mechanism|Location Right Link to Chassis",
    ),
];
const PANHARD: [(&str, &str); 2] = [
    ("PANHARD_A", "Panhard Rod|Location Connector Axle"),
    ("PANHARD_C", "Panhard Rod|Location Connector Chassis"),
];
const LEAF: [(&str, &str); 5] = [
    ("CLAMP_A", "Leafspring|Location Clamp A"),
    ("CLAMP_B", "Leafspring|Location Clamp B"),
    ("FRONT_HANGER", "Leafspring|Location Front Hanger"),
    ("REAR_HANGER", "Leafspring|Location Rear Hanger"),
    ("SHACKLE", "Leafspring|Location Shackle"),
];
const LINKS: [(&str, &str); 4] = [
    ("TRIANGLE_A", "Triangular Link|Location Axle"),
    ("TRIANGLE_C", "Triangular Link|Location Chassis"),
    ("LINK_A", "Longitudinal Link|Location Axle"),
    ("LINK_C", "Longitudinal Link|Location Chassis"),
];
const WISHBONE: [(&str, &str); 16] = [
    SPINDLE,
    ("UPRIGHT", "Upright|COM"),
    ("UCA_F", "Upper Control Arm|Location Chassis Front"),
    ("UCA_B", "Upper Control Arm|Location Chassis Back"),
    ("UCA_U", "Upper Control Arm|Location Upright"),
    ("UCA_CM", "Upper Control Arm|COM"),
    ("LCA_F", "Lower Control Arm|Location Chassis Front"),
    ("LCA_B", "Lower Control Arm|Location Chassis Back"),
    ("LCA_U", "Lower Control Arm|Location Upright"),
    ("LCA_CM", "Lower Control Arm|COM"),
    ("SHOCK_C", "Shock|Location Chassis"),
    ("SHOCK_A", "Shock|Location Arm"),
    ("SPRING_C", "Spring|Location Chassis"),
    ("SPRING_A", "Spring|Location Arm"),
    ("TIEROD_C", "Tierod|Location Chassis"),
    ("TIEROD_U", "Tierod|Location Upright"),
];

fn point_groups(template: &str) -> Option<Vec<Names>> {
    Some(match template {
        "PushPipeAxle" => vec![&SHOCK, &SPRING, &[SPINDLE, TUBE], &PANHARD],
        "DeDionAxle" => vec![&SHOCK, &SPRING, &[SPINDLE, TUBE, STABILIZER], &WATT],
        "SolidThreeLinkAxle" => vec![&SHOCK, &SPRING, &[SPINDLE], &LINKS],
        "SAELeafspringAxle" => vec![&SHOCK, &AUXILIARY, &[SPINDLE], &LEAF],
        "ToeBarLeafspringAxle" => vec![&SHOCK, &KNUCKLE, &SPRING, &STEERED],
        "ToeBarPushPipeAxle" => vec![&SHOCK, &KNUCKLE, &SPRING, &STEERED, &[TUBE], &PANHARD],
        "ToeBarDeDionAxle" => {
            vec![
                &SHOCK,
                &KNUCKLE,
                &SPRING,
                &STEERED,
                &[TUBE, STABILIZER],
                &WATT,
            ]
        }
        "SAEToeBarLeafspringAxle" => vec![&SHOCK, &KNUCKLE, &AUXILIARY, &STEERED, &LEAF],
        "DoubleWishbone" => vec![&WISHBONE],
        _ => return None,
    })
}

// The points of a template of [point_groups] in the suspension description `part`, as
// SuspensionSpec::hardpoint_locations gives them for its templates.
fn described_points(
    template: &str,
    part: &Value,
    offset: Vec3,
    inches: bool,
) -> Option<Vec<(&'static str, Vec3)>> {
    let unit = if inches { 1. / 0.0254 } else { 1. };
    let point = |&(name, path): &(&'static str, &str)| {
        let value = path.split('|').try_fold(part, |v, key| v.get(key))?;
        let [x, y, z] = value.as_array()? else {
            return None;
        };
        let mut p = Vec3::new(x.as_f64()?, y.as_f64()?, z.as_f64()?);
        // A negative y steers the right knuckle; the left point is its mirror image (ToeBarDeDionAxle.cpp:102-104).
        if name == "KNUCKLE_DRL" {
            p.y = p.y.abs();
        }
        Some((name, offset + unit * p))
    };
    point_groups(template)?.concat().iter().map(point).collect()
}

// The compiled m_pointNames of the toe-bar templates start their tie rod block with TIEROD_C, which is no PointId
// (ChToeBarLeafspringAxle.cpp, ChToeBarPushPipeAxle.cpp, ChToeBarDeDionAxle.cpp and ChSAEToeBarLeafspringAxle.cpp),
// so that TIEROD_K to DRAGLINK_C carry the name of the point before them. The De Dion table also names the
// stabilizer point last, behind the four Watt points.
fn compiled_names(template: &str, names: &mut [&'static str]) {
    if !template.contains("ToeBar") {
        return;
    }
    if let Some(at) = names.iter().position(|&n| n == "TIEROD_K") {
        names[at..at + 4].rotate_right(1);
        names[at] = "TIEROD_C";
    }
    if let Some(at) = names.iter().position(|&n| n == "STABI_CON") {
        names[at..].rotate_left(1);
    }
}

/// The hardpoints of one axle in `LogHardpointLocations`.
#[derive(Clone, Debug, PartialEq)]
pub struct AxleHardpoints {
    /// Index of the axle in the vehicle.
    pub axle: usize,
    /// Name and location of each point of the left side, in the suspension
    /// frame shifted by the offset of the C++ call.
    pub points: Vec<(&'static str, Vec3)>,
}

/// `LogHardpointLocations` of the vehicle class whose description is `name`:
/// the left hardpoints of the axles that the class logs, in m, or in inches
/// for `mrole_VehicleFull` and `Kraz_tractor` as their calls ask for.
/// `mrole_VehicleFull` adds (-37.78, 0, 30.77) and (-170.77, 0, 30.77) inches
/// and logs its axles 0 and 1 of four (mrole_VehicleFull.cpp:273-281). The
/// titles of Kraz_tractor name the right side; the points are those of the
/// left one. By default each point has the name of its PointId;
/// `compiled_quirks` gives the names that the toe-bar templates print. The
/// rear axles of UAZBUS_Vehicle, UAZBUS_SAEVehicle, LMTV_Vehicle and
/// MTV_Vehicle, which C++ casts to the class of the front axle, are read
/// through their own template. None for a class without the method.
pub fn hardpoints(name: &str, compiled_quirks: bool) -> Option<Vec<AxleHardpoints>> {
    if !TRUCK_VEHICLES.contains(&name) || name == "Kraz" {
        return None;
    }
    let vehicle = Value::parse(&super::json(name)?)?;
    let axles = vehicle.get("Axles")?.as_array()?;
    let mrole = name.starts_with("mrole");
    let count = if name == "Kraz_tractor" { 3 } else { 2 };
    let inches = mrole || name == "Kraz_tractor";
    (0..count)
        .map(|axle| {
            let offset = match (mrole, axle) {
                (false, _) => Vec3::ZERO,
                (true, 0) => Vec3::new(-37.78, 0., 30.77),
                (true, _) => Vec3::new(-170.77, 0., 30.77),
            };
            let class = axles.get(axle)?.get("Suspension Input File")?.as_str()?;
            let text = super::json(class)?;
            let known = SuspensionSpec::from_json(&text)?.hardpoint_locations(offset, inches);
            let part = Value::parse(&text)?;
            let template = part.get("Template")?.as_str()?;
            let mut points = match known {
                Some(points) => points,
                None => described_points(template, &part, offset, inches)?,
            };
            if compiled_quirks {
                let mut names: Vec<_> = points.iter().map(|p| p.0).collect();
                compiled_names(template, &mut names);
                for (point, name) in points.iter_mut().zip(names) {
                    point.0 = name;
                }
            }
            Some(AxleHardpoints { axle, points })
        })
        .collect()
}
