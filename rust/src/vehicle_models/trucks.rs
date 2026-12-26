//! The truck models of chrono_models/vehicle: the roll stabilizer that
//! `duro::Duro_Vehicle::Initialize` adds outside its subsystems, and the
//! spring and shock queries of the truck vehicle classes.
//!
//! Masses are in kg, inertias in kg·m², lengths in m.
use super::{
    wrapper::{
        BrakeType, ChassisCollision, DriveKind, EngineKind, ModelClasses, ModelOptions,
        SteeringKind, TireKind, TransmissionKind,
    },
    Edit,
};
use crate::{
    axle::{AxleGuidance, GuidanceSpec, TsdaQuery, VisualCylinder},
    color::Color,
    coupled::Couplings,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMethod, Body, System},
    shaft::checkpoint::Train,
    terrain::DiscMethod,
    wheeled::{Axle, AxleSpec, ShaftVehicle, ShaftVehicleSpec, SuspensionSpec, WheeledVehicle},
};

/// Mass of each rocker arm of the Duro roll stabilizer
/// (`Duro_Vehicle::Initialize`, `rockerArmL->SetMass(25)`).
pub const ROCKER_MASS: f64 = 25.;
/// Principal moments of each rocker arm.
pub const ROCKER_INERTIA: Vec3 = Vec3::new(0.05, 0.1, 0.1);
/// Mass of each of the four rods.
pub const ROD_MASS: f64 = 10.;
/// Principal moments of each rod.
pub const ROD_INERTIA: Vec3 = Vec3::new(0.04, 0.04, 0.01);
/// Height of the upper rod ends above the axle connectors, along the world Z
/// axis as `p1L + ChVector3d(0, 0, 0.2)` adds it.
pub const ROD_HEIGHT: f64 = 0.2;

/// The bodies and joints of the Duro roll stabilizer, IDs in the system.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RollStabilizer {
    /// Rocker arms, left then right.
    pub rockers: [usize; 2],
    /// Front rods, left then right.
    pub front_rods: [usize; 2],
    /// Rear rods, left then right.
    pub rear_rods: [usize; 2],
    /// Revolute joints of the rockers on the chassis, left then right.
    pub pivots: [usize; 2],
    /// Spherical joints in the C++ order: front rod on the axle tube and on
    /// the rocker (left, then right), rear rods on the rear tube (left,
    /// right), then rear rods on the rockers (left, right).
    pub balls: [usize; 8],
    /// Half of the hinge pin that the C++ draws on each rocker, 0.05 m along
    /// the world Y axis at installation, in rocker axes (m).
    pub pin: Vec3,
}

/// `ChDeDionAxle::GetConnectorLocation` and `GetConnectorBody` of an installed
/// De Dion or toe-bar De Dion axle: the stabilizer connector points (left,
/// right) in the world and the axle tube body. `frame` is the chassis
/// reference frame at installation and `location` the suspension location in
/// it. None for another suspension or a description without the point.
pub fn dedion_connectors(
    spec: &AxleSpec<impl Sized>,
    axle: &Axle,
    frame: Frame,
) -> Option<([Vec3; 2], usize)> {
    let (SuspensionSpec::Guided(s), Axle::Guided(a)) = (&spec.suspension, axle) else {
        return None;
    };
    let (GuidanceSpec::DeDion(d), AxleGuidance::DeDion(_)) = (&s.guidance, &a.guidance) else {
        return None;
    };
    let p = d.stabilizer?;
    let point = |y: f64| frame.transform_point(spec.location + Vec3::new(p.x, y, p.z));
    Some(([point(p.y), point(-p.y)], a.base.tube))
}

impl RollStabilizer {
    /// The stabilizer of `Duro_Vehicle::Initialize` between the front and
    /// rear axle tubes: on each side a rocker at the middle of the two upper
    /// rod ends, hinged on the chassis about its lateral axis, and two rods
    /// from the connector points of the axles to 0.2 m above them, each with a
    /// ball joint at either end. The bodies take the chassis rotation and
    /// start at rest, as in C++. `chassis` is the chassis body, `frame` the
    /// chassis reference frame, `front` and `rear` the connector points and
    /// tube bodies of [dedion_connectors]. None, with the world unchanged,
    /// for an ID or point that does not fit.
    pub fn install(
        world: &mut System,
        chassis: usize,
        frame: Frame,
        front: ([Vec3; 2], usize),
        rear: ([Vec3; 2], usize),
    ) -> Option<Self> {
        let mut trial = world.clone();
        let rotation = frame.rotation;
        let up = Vec3::new(0., 0., ROD_HEIGHT);
        let body = |trial: &mut System, mass: f64, inertia: Vec3, at: Vec3| {
            let mut b = Body::new(mass, at).ok()?;
            b.inertia = inertia;
            b.orientation = rotation;
            b.validate().ok()?;
            Some(trial.add_body(b))
        };
        let mut rockers = [0; 2];
        let mut front_rods = [0; 2];
        let mut rear_rods = [0; 2];
        let mut pivots = [0; 2];
        let mut points = [[Vec3::ZERO; 5]; 2];
        for side in 0..2 {
            let p1 = front.0[side];
            let p2 = p1 + up;
            let p5 = rear.0[side];
            let p4 = p5 + up;
            let p3 = (p2 + p4) * 0.5;
            points[side] = [p1, p2, p3, p4, p5];
            rockers[side] = body(&mut trial, ROCKER_MASS, ROCKER_INERTIA, p3)?;
            // ChFrame(p3, chassis rotation * QuatFromAngleX(pi/2)): the hinge axis is the turned Z axis.
            let axis = rotation.rotate(
                Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2).rotate(Vec3::Z),
            );
            pivots[side] = trial.joints.len();
            let hinge = Joint::revolute(rockers[side], chassis, p3, axis, trial.bodies())?;
            trial.joints.push(hinge);
        }
        let mut balls = [0; 8];
        let mut k = 0;
        let mut ball = |trial: &mut System, a: usize, b: usize, at: Vec3| {
            balls[k] = trial.joints.len();
            k += 1;
            let joint = Joint::spherical(a, b, at, trial.bodies())?;
            trial.joints.push(joint);
            Some(())
        };
        for side in 0..2 {
            let [p1, p2, ..] = points[side];
            front_rods[side] = body(&mut trial, ROD_MASS, ROD_INERTIA, (p1 + p2) * 0.5)?;
            ball(&mut trial, front.1, front_rods[side], p1)?;
            ball(&mut trial, rockers[side], front_rods[side], p2)?;
        }
        for side in 0..2 {
            let [.., p4, p5] = points[side];
            rear_rods[side] = body(&mut trial, ROD_MASS, ROD_INERTIA, (p4 + p5) * 0.5)?;
        }
        for side in 0..2 {
            ball(&mut trial, rear.1, rear_rods[side], points[side][4])?;
        }
        for side in 0..2 {
            ball(&mut trial, rockers[side], rear_rods[side], points[side][3])?;
        }
        *world = trial;
        Some(Self {
            rockers,
            front_rods,
            rear_rods,
            pivots,
            balls,
            pin: rotation.conjugate().rotate(Vec3::new(0., 0.05, 0.)),
        })
    }

    /// The stabilizer that [Self::install] put into `world` with its left rocker as body `first` and the chassis
    /// rotation `rotation`: its bodies and joints follow each other. None where they are not.
    pub(super) fn find(world: &System, first: usize, rotation: Quat) -> Option<Self> {
        let joint = world.joints.iter().position(|j| match j {
            Joint::Anchored { a, b, .. } => *a == first || *b == first,
            _ => false,
        })?;
        (first + 6 <= world.bodies().len() && joint + 10 <= world.joints.len()).then(|| Self {
            rockers: [first, first + 1],
            front_rods: [first + 2, first + 3],
            rear_rods: [first + 4, first + 5],
            pivots: [joint, joint + 1],
            balls: std::array::from_fn(|i| joint + 2 + i),
            pin: rotation.conjugate().rotate(Vec3::new(0., 0.05, 0.)),
        })
    }

    /// `Duro_Vehicle::AddVisualizationLink` for the parts of the stabilizer:
    /// the cylinders in body axes and their colors, in the C++ order: arm and
    /// hinge pin of the left and right rocker, then the front and rear rods,
    /// left before right. The C++ draws the pin along the world Y axis
    /// (Duro_Vehicle.cpp:150), so on a vehicle installed at a yaw angle it is
    /// not along the hinge. None when the IDs no longer match `world`.
    pub fn visualization_links(&self, world: &System) -> Option<[(VisualCylinder, Color); 8]> {
        // The end of a rod or arm is the ball joint there, stored in body axes.
        let end = |ball: usize, body: usize| match world.joints.get(ball)? {
            Joint::Anchored { a, local_a, .. } if *a == body => Some(*local_a),
            Joint::Anchored { b, local_b, .. } if *b == body => Some(*local_b),
            _ => None,
        };
        let link = |body: usize, balls: [usize; 2], color: Color| {
            let ends = [
                end(self.balls[balls[0]], body)?,
                end(self.balls[balls[1]], body)?,
            ];
            let radius = 0.03;
            Some((VisualCylinder { body, ends, radius }, color))
        };
        let (red, yellow) = (Color::new(0.8, 0.2, 0.2), Color::new(0.8, 0.8, 0.2));
        let pin = |body: usize| {
            let (ends, radius) = ([self.pin, -self.pin], 0.02);
            (VisualCylinder { body, ends, radius }, red)
        };
        let [[left, right], front, rear] = [self.rockers, self.front_rods, self.rear_rods];
        Some([
            link(left, [1, 6], red)?,
            pin(left),
            link(right, [3, 7], red)?,
            pin(right),
            link(front[0], [0, 1], yellow)?,
            link(front[1], [2, 3], yellow)?,
            link(rear[0], [6, 4], yellow)?,
            link(rear[1], [7, 5], yellow)?,
        ])
    }

    /// The six bodies in the order the C++ adds them to the system: rockers
    /// left and right, front rod left, front rod right, rear rods left and
    /// right.
    pub fn bodies(&self) -> [usize; 6] {
        [
            self.rockers[0],
            self.rockers[1],
            self.front_rods[0],
            self.front_rods[1],
            self.rear_rods[0],
            self.rear_rods[1],
        ]
    }

    /// The ten joints in the order the C++ adds them to the system: the left
    /// pivot, the right pivot, then [Self::balls].
    pub fn joints(&self) -> [usize; 10] {
        let mut out = [0; 10];
        out[..2].copy_from_slice(&self.pivots);
        out[2..].copy_from_slice(&self.balls);
        out
    }
}

/// `Duro_Vehicle::Initialize`: install the vehicle of `spec` (the description
/// `Duro_Vehicle` read by [ShaftVehicleSpec::from_json]) with its reference
/// frame at `frame`, forward speed `speed` (m/s) and spindle speeds `spin`
/// (rad/s), then the [RollStabilizer] between its two De Dion axles. None,
/// with the three systems unchanged, when a part fails or the axles are not
/// De Dion axles with stabilizer points.
pub fn install_duro(
    spec: &ShaftVehicleSpec,
    (world, train, links): (&mut System, &mut Train, &mut Couplings),
    frame: Frame,
    speed: f64,
    spin: [f64; 4],
) -> Option<(ShaftVehicle, RollStabilizer)> {
    let mut scene = world.clone();
    let mut shafts = train.clone();
    let mut couplings = links.clone();
    let car = spec.install(&mut scene, &mut shafts, &mut couplings, frame, speed, spin)?;
    let reference = car.chassis.reference_frame(&scene)?;
    let front = dedion_connectors(&spec.axles[0], &car.front, reference)?;
    let rear = dedion_connectors(&spec.axles[1], &car.rear, reference)?;
    let stabilizer = RollStabilizer::install(&mut scene, car.chassis.body, reference, front, rear)?;
    *world = scene;
    *train = shafts;
    *links = couplings;
    Some((car, stabilizer))
}

/// The stabilizer of [install_duro] on an installed [WheeledVehicle] whose bodies are the last ones of `world`. None,
/// with both unchanged, where [install_duro] refuses the axles `spec` or when other bodies follow.
pub fn add_stabilizer(
    car: &mut WheeledVehicle,
    world: &mut System,
    spec: &[AxleSpec<impl Sized>; 2],
) -> Option<RollStabilizer> {
    let chassis = car.car.chassis;
    let reference = chassis.reference_frame(world)?;
    let front = dedion_connectors(&spec[0], &car.car.front, reference)?;
    let rear = dedion_connectors(&spec[1], &car.car.rear, reference)?;
    let mut scene = world.clone();
    let stabilizer = RollStabilizer::install(&mut scene, chassis.body, reference, front, rear)?;
    car.take_bodies(world.bodies().len(), scene.bodies().len())?;
    *world = scene;
    Some(stabilizer)
}

/// `GetSpringForce`, `GetSpringLength` and `GetSpringDeformation(axle, side)`
/// of the truck vehicle classes (`Duro_Vehicle`, `U401_Vehicle`,
/// `LMTV_Vehicle`, `MTV_Vehicle`, `Kraz_tractor`, `Kraz_trailer`): the spring
/// of side `side` (0 left, 1 right) of axle `axle` of `axles`, in vehicle
/// order. The C++ getters of Duro, U401, LMTV and MTV cast every axle to the
/// class of the front axle (Duro_Vehicle.cpp:269-289), which is undefined for
/// the rear axles; this reads each axle through its own template. None for an
/// axle or side out of range or an axle without a spring.
pub fn spring_query(
    axles: &[&Axle],
    world: &System,
    axle: usize,
    side: usize,
) -> Option<TsdaQuery> {
    axles.get(axle)?.spring_query(world, side)
}

/// `GetShockForce`, `GetShockLength` and `GetShockVelocity(axle, side)` of the
/// truck vehicle classes, as [spring_query] reads the springs.
pub fn shock_query(axles: &[&Axle], world: &System, axle: usize, side: usize) -> Option<TsdaQuery> {
    axles.get(axle)?.shock_query(world, side)
}

/// The vehicle class of a truck wrapper for every driveline, brake and
/// steering choice: the trucks have one driveline (4WD) and one steering (a
/// rotary arm, whatever `SetSteeringType` says), and their vehicle classes
/// build shaft brakes for both brake types (`BrakeType::SIMPLE` falls through
/// to `BrakeType::SHAFTS` in Duro_Vehicle.cpp and U401_Vehicle.cpp).
const fn truck_vehicles(
    class: &'static str,
) -> [((DriveKind, BrakeType, SteeringKind), &'static str); 8] {
    truck_vehicles_by_brake(class, class)
}

/// [truck_vehicles] of a wrapper whose vehicle class builds the brakes that `SetBrakeType` asks for: `simple` and
/// `shafts` are the descriptions of the class with each kind of brake.
const fn truck_vehicles_by_brake(
    simple: &'static str,
    shafts: &'static str,
) -> [((DriveKind, BrakeType, SteeringKind), &'static str); 8] {
    use BrakeType::{Shafts, Simple};
    use SteeringKind::{PitmanArm, PitmanArmShafts, RackPinion, RotaryArm};
    let d = DriveKind::Awd;
    [
        ((d, Simple, PitmanArm), simple),
        ((d, Simple, PitmanArmShafts), simple),
        ((d, Simple, RackPinion), simple),
        ((d, Simple, RotaryArm), simple),
        ((d, Shafts, PitmanArm), shafts),
        ((d, Shafts, PitmanArmShafts), shafts),
        ((d, Shafts, RackPinion), shafts),
        ((d, Shafts, RotaryArm), shafts),
    ]
}

const DURO_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 8] =
    truck_vehicles("Duro_Vehicle");
const U401_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 8] =
    truck_vehicles("U401_Vehicle");

const LMTV_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 8] =
    truck_vehicles_by_brake("LMTV_Vehicle", "LMTV_Vehicle_Shafts");
const UAZBUS_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 8] =
    truck_vehicles_by_brake("UAZBUS_Vehicle", "UAZBUS_Vehicle_Shafts");
const UAZBUS_SAE_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 8] =
    truck_vehicles("UAZBUS_SAEVehicle");
/// `mrole_VehicleFull` builds its two rack-pinions whatever `SetSteeringType` and `SetRigidSteeringColumn` say
/// (mrole_VehicleFull.cpp:79-81).
const MROLE_FULL_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 56] =
    mrole_vehicles("mrole_VehicleFull", "mrole_VehicleFull_Shafts");
/// `mrole_VehicleReduced` has one description, whose brakes [mrole_edits] replaces.
const MROLE_REDUCED_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 56] =
    mrole_vehicles("mrole_VehicleReduced", "mrole_VehicleReduced");
const MTV_VEHICLES: [((DriveKind, BrakeType, SteeringKind), &str); 8] =
    truck_vehicles_by_brake("MTV_Vehicle", "MTV_Vehicle_Shafts");

/// [truck_vehicles_by_brake] for every value of `SetDriveType`.
const fn mrole_vehicles(
    simple: &'static str,
    shafts: &'static str,
) -> [((DriveKind, BrakeType, SteeringKind), &'static str); 56] {
    use DriveKind::{Awd, Awd6, Awd8, Fwd, Rwd, Simple, SimpleXwd};
    let drives = [Fwd, Rwd, Awd, Awd6, Awd8, Simple, SimpleXwd];
    let one = truck_vehicles_by_brake(simple, shafts);
    let mut all = [one[0]; 56];
    let mut i = 0;
    while i < all.len() {
        let ((_, brake, steering), class) = one[i % 8];
        all[i] = ((drives[i / 8], brake, steering), class);
        i += 1;
    }
    all
}

/// The driveline of `mrole_VehicleFull` and `mrole_VehicleReduced` for a drive type, with its driven axles, and the
/// shaft brakes of the latter. FWD and RWD of the full vehicle drive the first and the second steered axle
/// (mrole_VehicleFull.cpp:182-187); the reduced vehicle takes its 4WD for the types of more axles.
pub(super) fn mrole_edits(class: &str, drive: DriveKind, brake: BrakeType) -> Vec<Edit> {
    let full = class != "mrole_VehicleReduced";
    let line = match (drive, full) {
        (DriveKind::Fwd, _) => Some(("mrole_Driveline2WD", "0")),
        (DriveKind::Rwd, _) => Some(("mrole_Driveline2WD", "1")),
        (DriveKind::Awd6, true) => Some(("mrole_Driveline6WD", "0,2,3")),
        (DriveKind::Awd8, true) => Some(("mrole_Driveline8WD", "0,1,2,3")),
        (DriveKind::Simple, true) => Some(("mrole_SimpleDriveline", "2,3")),
        (DriveKind::Simple, false) => Some(("mrole_SimpleDriveline", "0,1")),
        (DriveKind::SimpleXwd, true) => Some(("mrole_SimpleDrivelineXWD", "0,1,2,3")),
        _ => None,
    };
    let mut edits = Vec::new();
    if let Some((line, axles)) = line {
        edits.push(Edit::part("Driveline|Input File", line));
        edits.push(Edit(super::DRIVEN_AXLES, b'v', axles));
    }
    if !full && brake == BrakeType::Shafts {
        edits.extend(
            [
                "Axles[0]|Left Brake Input File",
                "Axles[0]|Right Brake Input File",
                "Axles[1]|Left Brake Input File",
                "Axles[1]|Right Brake Input File",
            ]
            .map(|path| Edit::part(path, "mrole_BrakeShafts")),
        );
    }
    edits
}

/// The rear suspensions of `MTV_Vehicle` without `use_walking_beam`; the description names those with it.
pub(super) const MTV_LEAF_SPRINGS: [Edit; 2] = [
    Edit::part("Axles[1]|Suspension Input File", "MTV_LeafspringAxle1"),
    Edit::part("Axles[2]|Suspension Input File", "MTV_LeafspringAxle2"),
];

const FMTV_ENGINES: &[(EngineKind, &str)] = &[
    (EngineKind::Shafts, "FMTV_EngineShafts"),
    (EngineKind::SimpleMap, "FMTV_EngineSimpleMap"),
    (EngineKind::Simple, "FMTV_EngineSimple"),
];
const FMTV_TRANSMISSIONS: &[(TransmissionKind, &str)] = &[
    (
        TransmissionKind::AutomaticShafts,
        "FMTV_AutomaticTransmissionShafts",
    ),
    (
        TransmissionKind::AutomaticSimpleMap,
        "FMTV_AutomaticTransmissionSimpleMap",
    ),
];
const FMTV_TIRES: &[(TireKind, &str)] = &[
    (TireKind::Rigid, "FMTV_RigidTire"),
    (TireKind::RigidMesh, "FMTV_RigidTire"),
    (TireKind::TMeasy, "FMTV_TMeasyTire"),
];

const UAZBUS_ENGINES: &[(EngineKind, &str)] = &[(EngineKind::SimpleMap, "UAZBUS_EngineSimpleMap")];
const UAZBUS_TRANSMISSIONS: &[(TransmissionKind, &str)] = &[(
    TransmissionKind::AutomaticSimpleMap,
    "UAZBUS_AutomaticTransmissionSimpleMap",
)];
/// Every wheel takes the front TMeasy tire (UAZBUS.cpp, UAZBUS_SAE.cpp), also for a type that they do not handle.
const UAZBUS_TIRES: &[(TireKind, &str)] = &[
    (TireKind::Rigid, "UAZBUS_RigidTire"),
    (TireKind::RigidMesh, "UAZBUS_RigidTire"),
    (TireKind::TMeasy, "UAZBUS_TMeasyTireFront"),
    (TireKind::Pac02, "UAZBUS_Pac02Tire"),
    (TireKind::Fiala, "UAZBUS_TMeasyTireFront"),
    (TireKind::TMsimple, "UAZBUS_TMeasyTireFront"),
    (TireKind::Pac89, "UAZBUS_TMeasyTireFront"),
    (TireKind::Ancf, "UAZBUS_TMeasyTireFront"),
    (TireKind::Ancf4Lumped, "UAZBUS_TMeasyTireFront"),
    (TireKind::Reissner, "UAZBUS_TMeasyTireFront"),
];
const MROLE_ENGINES: &[(EngineKind, &str)] = &[
    (EngineKind::Shafts, "mrole_EngineShafts"),
    (EngineKind::SimpleMap, "mrole_EngineSimpleMap"),
    (EngineKind::Simple, "mrole_EngineSimple"),
];
const MROLE_TRANSMISSIONS: &[(TransmissionKind, &str)] = &[
    (
        TransmissionKind::AutomaticShafts,
        "mrole_AutomaticTransmissionShafts",
    ),
    (
        TransmissionKind::AutomaticSimpleMap,
        "mrole_AutomaticTransmissionSimpleMap",
    ),
];
/// The TMeasy class follows the operation mode, see [TireOperation::tire_class].
const MROLE_TIRES: &[(TireKind, &str)] = &[
    (TireKind::Rigid, "mrole_RigidTire"),
    (TireKind::RigidMesh, "mrole_RigidTire"),
    (TireKind::TMeasy, "mrole_TMeasyTire"),
];

/// The transmission that a wrapper builds with its simple engine whatever `SetTransmissionType` says
/// (LMTV.cpp:109-112); None for an engine class that leaves the choice open.
pub fn own_transmission(engine: &str) -> Option<&'static str> {
    (engine == "FMTV_EngineSimple").then_some("FMTV_AutomaticTransmissionSimple")
}

/// The central tire inflation mode of `mrole::mrole` (`CTIS`): `SelectRoadOperation`, `SelectOffroadSoilOperation`
/// and `SelectOffroadSandOperation`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TireOperation {
    #[default]
    Road,
    Soil,
    Sand,
}

impl TireOperation {
    /// The tire class that the wrapper builds in this mode in place of `class`: `mrole_TMeasyTire` has one class
    /// for each mode, every other tire class is the same in all of them.
    pub fn tire_class(self, class: &'static str) -> &'static str {
        match (class, self) {
            ("mrole_TMeasyTire", Self::Soil) => "mrole_TMeasyTireSoil",
            ("mrole_TMeasyTire", Self::Sand) => "mrole_TMeasyTireSand",
            _ => class,
        }
    }

    /// `mrole::GetMaxTireSpeed` in m/s: 110, 70 and 30 km/h.
    pub fn max_tire_speed(self) -> f64 {
        match self {
            Self::Road => 110. / 3.6,
            Self::Soil => 70. / 3.6,
            Self::Sand => 30. / 3.6,
        }
    }
}

/// The defaults of the `fmtv::LMTV` and `mrole::mrole` constructors (LMTV.cpp, mrole.cpp): those of
/// [TRUCK_DEFAULTS] with the shaft engine and the shaft automatic transmission.
const SHAFT_DEFAULTS: ModelOptions = ModelOptions {
    engine: EngineKind::Shafts,
    transmission: TransmissionKind::AutomaticShafts,
    ..TRUCK_DEFAULTS
};

/// The defaults of the `duro::Duro` and `unimog::U401` constructors
/// (Duro.cpp, U401.cpp): NSC, simple-map engine and automatic simple-map
/// transmission, simple brakes, rigid tires, Pitman arm steering, the chassis
/// at (0, 0, 1) m.
const TRUCK_DEFAULTS: ModelOptions = ModelOptions {
    contact_method: ContactMethod::Nsc,
    chassis_fixed: false,
    chassis_collision: ChassisCollision::None,
    brake: BrakeType::Simple,
    drive: DriveKind::Awd,
    steering: SteeringKind::PitmanArm,
    engine: EngineKind::SimpleMap,
    transmission: TransmissionKind::AutomaticSimpleMap,
    tire: TireKind::Rigid,
    tire_pressure: 0.,
    tire_step_size: -1.,
    tire_collision: DiscMethod::Single,
    init_position: Frame {
        position: Vec3::new(0., 0., 1.),
        rotation: Quat::IDENTITY,
    },
    init_fwd_vel: 0.,
    init_wheel_ang_vel: [0.; 4],
    aerodynamic_drag: None,
    brake_locking: false,
    operation: TireOperation::Road,
};

/// The truck wrappers of [super::wrapper], data of [super::wrapper::VehicleModel]: `duro::Duro`, `unimog::U401`,
/// `uaz::UAZBUS`, `uaz::UAZBUS_SAE`, `fmtv::LMTV`, `fmtv::MTV`, `mrole::mrole_Full` and `mrole::mrole_Reduced`. Each lists the
/// classes that its `Initialize` builds as compiled. Duro builds only the shaft engine and the shaft automatic
/// transmission (the simple-map and simple cases are commented out in Duro.cpp), so its default simple-map choice
/// leaves the vehicle without powertrain; U401 and the UAZBUS build only the simple-map pair. A tire type that Duro
/// or U401 does not handle falls through to the TMsimple tire, one that the UAZBUS does not handle to its TMeasy
/// tire; LMTV and mrole leave the wheels without tires, which their `Initialize` then calls: such a type is refused.
///
/// The compiled `mrole_Reduced::Initialize` crashes: `mrole::Initialize` puts tires on the axles 2 and 3 of every
/// vehicle (mrole.cpp:158, 202, 228, 254) and `mrole_VehicleReduced` has two. The port puts them on those two.
/// The vehicle classes other than those of mrole pass the driven axles `[1, 1]` to ChShaftsDriveline4WD, so both
/// differentials turn the rear axle; the port drives both axles unless
/// [super::wrapper::VehicleModel::set_compiled_quirks] is on. The bodies of the roll stabilizer of the Duro come after
/// those of its subsystems ([add_stabilizer]). `mrole` builds a driveline for each `SetDriveType`.
pub const WRAPPERS: [ModelClasses; 9] = [
    ModelClasses {
        name: "Duro",
        vehicles: &DURO_VEHICLES,
        engines: &[(EngineKind::Shafts, "Duro_EngineShafts")],
        transmissions: &[(
            TransmissionKind::AutomaticShafts,
            "Duro_AutomaticTransmissionShafts",
        )],
        tires: &[
            (TireKind::Rigid, "Duro_RigidTire"),
            (TireKind::RigidMesh, "Duro_RigidTire"),
            (TireKind::TMeasy, "Duro_TMeasyTire"),
            (TireKind::TMsimple, "Duro_TMsimpleTire"),
            (TireKind::Fiala, "Duro_TMsimpleTire"),
            (TireKind::Pac89, "Duro_TMsimpleTire"),
            (TireKind::Pac02, "Duro_TMsimpleTire"),
            (TireKind::Ancf, "Duro_TMsimpleTire"),
            (TireKind::Ancf4Lumped, "Duro_TMsimpleTire"),
            (TireKind::Reissner, "Duro_TMsimpleTire"),
        ],
        defaults: TRUCK_DEFAULTS,
    },
    ModelClasses {
        name: "U401",
        vehicles: &U401_VEHICLES,
        engines: &[(EngineKind::SimpleMap, "U401_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "U401_AutomaticTransmissionSimpleMap",
        )],
        tires: &[
            (TireKind::Rigid, "U401_RigidTire"),
            (TireKind::RigidMesh, "U401_RigidTire"),
            (TireKind::TMeasy, "U401_TMeasyTire"),
            (TireKind::TMsimple, "U401_TMsimpleTire"),
            (TireKind::Fiala, "U401_FialaTire"),
            (TireKind::Pac89, "U401_TMsimpleTire"),
            (TireKind::Pac02, "U401_TMsimpleTire"),
            (TireKind::Ancf, "U401_TMsimpleTire"),
            (TireKind::Ancf4Lumped, "U401_TMsimpleTire"),
            (TireKind::Reissner, "U401_TMsimpleTire"),
        ],
        defaults: TRUCK_DEFAULTS,
    },
    ModelClasses {
        name: "UAZBUS",
        vehicles: &UAZBUS_VEHICLES,
        engines: UAZBUS_ENGINES,
        transmissions: UAZBUS_TRANSMISSIONS,
        tires: UAZBUS_TIRES,
        defaults: ModelOptions {
            brake: BrakeType::Shafts,
            ..TRUCK_DEFAULTS
        },
    },
    ModelClasses {
        name: "UAZBUS_SAE",
        vehicles: &UAZBUS_SAE_VEHICLES,
        engines: UAZBUS_ENGINES,
        transmissions: UAZBUS_TRANSMISSIONS,
        tires: UAZBUS_TIRES,
        defaults: ModelOptions {
            brake: BrakeType::Shafts,
            ..TRUCK_DEFAULTS
        },
    },
    ModelClasses {
        name: "LMTV",
        vehicles: &LMTV_VEHICLES,
        engines: FMTV_ENGINES,
        transmissions: FMTV_TRANSMISSIONS,
        tires: FMTV_TIRES,
        defaults: SHAFT_DEFAULTS,
    },
    ModelClasses {
        name: "MTV",
        vehicles: &MTV_VEHICLES,
        engines: FMTV_ENGINES,
        transmissions: FMTV_TRANSMISSIONS,
        tires: FMTV_TIRES,
        defaults: SHAFT_DEFAULTS,
    },
    ModelClasses {
        name: "mrole_Full",
        vehicles: &MROLE_FULL_VEHICLES,
        engines: MROLE_ENGINES,
        transmissions: MROLE_TRANSMISSIONS,
        tires: MROLE_TIRES,
        defaults: SHAFT_DEFAULTS,
    },
    ModelClasses {
        name: "mrole_Reduced",
        vehicles: &MROLE_REDUCED_VEHICLES,
        engines: MROLE_ENGINES,
        transmissions: MROLE_TRANSMISSIONS,
        tires: MROLE_TIRES,
        defaults: SHAFT_DEFAULTS,
    },
    // kraz::Kraz has no setter for its engine, transmission, tires, brakes, steering and driveline.
    ModelClasses {
        name: "Kraz",
        vehicles: &[(
            (DriveKind::Awd, BrakeType::Simple, SteeringKind::PitmanArm),
            "Kraz_tractor",
        )],
        engines: &[(EngineKind::SimpleMap, "Kraz_tractor_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "Kraz_tractor_AutomaticTransmissionSimpleMap",
        )],
        tires: &[(TireKind::TMeasy, "Kraz_tractor_Tire")],
        defaults: ModelOptions {
            tire: TireKind::TMeasy,
            ..TRUCK_DEFAULTS
        },
    },
];

/// The classes of the trailer that the wrapper named `wrapper` puts behind its vehicle, and of the tires of the trailer.
pub(super) fn trailer(wrapper: &str) -> Option<(&'static str, &'static str)> {
    (wrapper == "Kraz").then_some(("Kraz_trailer", "Kraz_trailer_Tire"))
}
