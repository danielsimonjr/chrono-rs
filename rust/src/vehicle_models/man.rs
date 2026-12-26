//! The wrappers `man::MAN_5t`, `man::MAN_7t` and `man::MAN_10t` as data of [super::wrapper::VehicleModel].
//!
//! `SetDriveline6WD(true)` of MAN_7t and `SetDriveline8WD(true)` of MAN_10t are [DriveKind::Awd6] and
//! [DriveKind::Awd8], which drive every axle through `MAN_5t_SimpleDrivelineXWD`; the default [DriveKind::Awd] drives
//! two axles through `MAN_5t_Driveline4WD`: the first two of three, the last two of four. The classes have no `SetDriveType` and no
//! `SetSteeringType`: another driveline or steering selects no vehicle class.
//!
//! The wrappers build no shaft engine and no shaft transmission ("not implemented for this model"), so those choices
//! leave the vehicle without powertrain. MAN_10t builds the powertrain classes of MAN_7t. A tire type other than the
//! four below builds no tire in C++ and then calls `SetCollisionType` on the missing tire (MAN_5t.cpp, MAN_7t.cpp and
//! MAN_10t.cpp, end of `Initialize`); the port refuses it ([super::wrapper::ModelError::NoTireClass]).
use super::wrapper::{
    BrakeType, ChassisCollision, DriveKind, EngineKind, ModelClasses, ModelOptions, SteeringKind,
    TireKind, TireOperation, TransmissionKind,
};
use crate::{
    math::{Frame, Quat, Vec3},
    physics::contact_material::ContactMethod,
    terrain::DiscMethod,
};

/// The defaults of the three constructors.
const DEFAULTS: ModelOptions = ModelOptions {
    contact_method: ContactMethod::Nsc,
    chassis_fixed: false,
    chassis_collision: ChassisCollision::None,
    brake: BrakeType::Simple,
    drive: DriveKind::Awd,
    steering: SteeringKind::RotaryArm,
    engine: EngineKind::SimpleMap,
    transmission: TransmissionKind::AutomaticSimpleMap,
    tire: TireKind::TMeasy,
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

const TIRES: &[(TireKind, &str)] = &[
    (TireKind::Rigid, "MAN_RigidTire"),
    (TireKind::RigidMesh, "MAN_RigidTire"),
    (TireKind::TMeasy, "MAN_TMeasyTire"),
    (TireKind::TMsimple, "MAN_TMsimpleTire"),
];

const ENGINES_5T: &[(EngineKind, &str)] = &[
    (EngineKind::SimpleMap, "MAN_5t_EngineSimpleMap"),
    (EngineKind::Simple, "MAN_5t_EngineSimple"),
];
const ENGINES_7T: &[(EngineKind, &str)] = &[
    (EngineKind::SimpleMap, "MAN_7t_EngineSimpleMap"),
    (EngineKind::Simple, "MAN_7t_EngineSimple"),
];
const TRANSMISSIONS_5T: &[(TransmissionKind, &str)] = &[(
    TransmissionKind::AutomaticSimpleMap,
    "MAN_5t_AutomaticTransmissionSimpleMap",
)];
const TRANSMISSIONS_7T: &[(TransmissionKind, &str)] = &[(
    TransmissionKind::AutomaticSimpleMap,
    "MAN_7t_AutomaticTransmissionSimpleMap",
)];

type Vehicles = &'static [((DriveKind, BrakeType, SteeringKind), &'static str)];

const VEHICLES_5T: Vehicles = &[
    (
        (DriveKind::Awd, BrakeType::Simple, SteeringKind::RotaryArm),
        "MAN_5t_Vehicle",
    ),
    (
        (DriveKind::Awd, BrakeType::Shafts, SteeringKind::RotaryArm),
        "MAN_5t_Vehicle_Shafts",
    ),
];
const VEHICLES_7T: Vehicles = &[
    (
        (DriveKind::Awd, BrakeType::Simple, SteeringKind::RotaryArm),
        "MAN_7t_Vehicle",
    ),
    (
        (DriveKind::Awd, BrakeType::Shafts, SteeringKind::RotaryArm),
        "MAN_7t_Vehicle_Shafts",
    ),
    (
        (DriveKind::Awd6, BrakeType::Simple, SteeringKind::RotaryArm),
        "MAN_7t_Vehicle_6WD",
    ),
    (
        (DriveKind::Awd6, BrakeType::Shafts, SteeringKind::RotaryArm),
        "MAN_7t_Vehicle_6WD_Shafts",
    ),
];
const VEHICLES_10T: Vehicles = &[
    (
        (DriveKind::Awd, BrakeType::Simple, SteeringKind::RotaryArm),
        "MAN_10t_Vehicle",
    ),
    (
        (DriveKind::Awd, BrakeType::Shafts, SteeringKind::RotaryArm),
        "MAN_10t_Vehicle_Shafts",
    ),
    (
        (DriveKind::Awd8, BrakeType::Simple, SteeringKind::RotaryArm),
        "MAN_10t_Vehicle_8WD",
    ),
    (
        (DriveKind::Awd8, BrakeType::Shafts, SteeringKind::RotaryArm),
        "MAN_10t_Vehicle_8WD_Shafts",
    ),
];

/// `man::MAN_5t`, `man::MAN_7t` and `man::MAN_10t`.
pub const WRAPPERS: &[ModelClasses] = &[
    ModelClasses {
        name: "MAN_5t",
        vehicles: VEHICLES_5T,
        engines: ENGINES_5T,
        transmissions: TRANSMISSIONS_5T,
        tires: TIRES,
        defaults: DEFAULTS,
    },
    ModelClasses {
        name: "MAN_7t",
        vehicles: VEHICLES_7T,
        engines: ENGINES_7T,
        transmissions: TRANSMISSIONS_7T,
        tires: TIRES,
        defaults: DEFAULTS,
    },
    ModelClasses {
        name: "MAN_10t",
        vehicles: VEHICLES_10T,
        engines: ENGINES_7T,
        transmissions: TRANSMISSIONS_7T,
        tires: TIRES,
        defaults: DEFAULTS,
    },
];

/// The transmission that a wrapper builds together with the engine class `engine`, whatever `SetTransmissionType`
/// says: `EngineModelType::SIMPLE` includes the gear shifting. None for the other engines.
pub fn own_transmission(engine: &str) -> Option<&'static str> {
    match engine {
        "MAN_5t_EngineSimple" => Some("MAN_5t_AutomaticTransmissionSimple"),
        "MAN_7t_EngineSimple" => Some("MAN_7t_AutomaticTransmissionSimple"),
        _ => None,
    }
}
