//! The wrapper classes of chrono_models/vehicle (`hmmwv::HMMWV_Full`,
//! `hmmwv::HMMWV_Reduced`, `feda::FEDA`, `sedan::Sedan`, ...): one type,
//! [VehicleModel], that takes the name of the model and holds the options of
//! the C++ setters (`SetTireType`, `SetBrakeType`, `SetInitPosition`, ...).
//! [VehicleModel::initialize] does what the wrapper's `Initialize` does: it
//! builds the vehicle class that the options select, its powertrain and its
//! four tires from the descriptions of [super::json], in a new [System]
//! configured as `ChVehicle` configures its own system, or in a given one
//! ([VehicleModel::initialize_in], the wrapper constructor that takes a
//! `ChSystem`). The [ModelVehicle] it returns forwards `Synchronize`,
//! `Advance`, `GetVehicle`, `GetChassisBody`, `LockAxleDifferential` and the
//! other wrapper calls to [crate::wheeled::WheeledVehicle].
//!
//! Each model lists, per option value, the C++ class that the wrapper builds
//! ([model_classes]). The tags below are the values of the `ChSubsysDefs.h`
//! enums that the wrapper setters take; the classes that they select hold the
//! parameters (for example [crate::wheel::TMeasyModel] for a TMeasy tire).
//! As in C++, an engine or transmission that a model does not provide leaves
//! the vehicle without powertrain (the wrappers print "not implemented" and
//! go on).
//!
//! What the port does not build yet, [VehicleModel::initialize] refuses with
//! [ModelError] and leaves the system unchanged: two rigid tires on one
//! spindle (the twin wheels of `CityBus`: a body of [System] has one contact
//! shape), deformable tires and a powertrain of a shaft and a simple part.
//! [VehicleModel::initialize_lumped_tires] couples explicitly coarsened HMMWV ANCF4 tires.
//! A [System] does not detect the contacts of the chassis shapes of
//! `SetChassisCollisionType` ([VehicleModel::chassis_collision_models]): the
//! caller gives them. The templates of the classes that the options select, not the options, decide
//! the powertrain and the tire model, since a wrapper may build one class for
//! several types.
//!
//! A vehicle has two to four axles. The tires apply their force one step late, as
//! `ChWheel::Synchronize` does ([System::set_tire_force_lag]); a rigid tire has contacts, whose forces the solver
//! finds in the step itself.
use crate::{
    antiroll::AntirollBarSpec,
    coupled::Couplings,
    joints::Solver,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMethod, BbContactSettings, Smc, System},
    powertrain::{ConfiguredPowertrain, ShaftPowertrainSpec},
    shaft::checkpoint::Train,
    terrain::DiscMethod,
    vehicle_core::DriverCommands,
    wheeled::{
        AxleSpec, BalancerSpec, ModelVehicleSpec, MultiAxleSpec, SimpleAxlesSpec, SteeringSpec,
        SuspensionSpec, TorsionTruckSpec, TrailerSpec, VehicleSpec, WalkingBeamSpec,
        WheeledVehicle,
    },
};
use std::collections::BTreeMap;

pub use super::{car_wrappers::ArtcarOptions, trucks::TireOperation, BrakeType};

mod contact;
mod deformable;
pub use deformable::{CoupledTire, InitialTireContact, MountedTire};
mod visual;
pub use visual::{VehiclePart, VehicleShape, VehicleShapes, VehicleVisualization};

/// `TireModelType` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TireKind {
    Rigid,
    RigidMesh,
    Fiala,
    TMeasy,
    TMsimple,
    Pac89,
    Pac02,
    Ancf,
    Ancf4Lumped,
    Reissner,
}

/// `EngineModelType` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngineKind {
    Shafts,
    SimpleMap,
    Simple,
}

/// `TransmissionModelType` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransmissionKind {
    AutomaticShafts,
    AutomaticSimpleMap,
    AutomaticSimpleCvt,
    ManualShafts,
}

/// `DrivelineTypeWV` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveKind {
    Fwd,
    Rwd,
    Awd,
    Awd6,
    Awd8,
    Simple,
    SimpleXwd,
}

/// `SteeringTypeWV` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SteeringKind {
    PitmanArm,
    PitmanArmShafts,
    RackPinion,
    RotaryArm,
}

/// `CollisionType` of ChSubsysDefs.h: the contact shapes of a chassis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChassisCollision {
    None,
    Primitives,
    Hulls,
    Mesh,
}

/// The options of a wrapper, with the defaults of its C++ constructor
/// ([VehicleModel::new]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelOptions {
    /// `SetContactMethod`.
    pub contact_method: ContactMethod,
    /// `SetChassisFixed`.
    pub chassis_fixed: bool,
    /// `SetChassisCollisionType`.
    pub chassis_collision: ChassisCollision,
    /// `SetBrakeType`.
    pub brake: BrakeType,
    /// `SetDriveType` (models with one driveline keep theirs).
    pub drive: DriveKind,
    /// `SetSteeringType` (models with one steering keep theirs).
    pub steering: SteeringKind,
    /// `SetEngineType`.
    pub engine: EngineKind,
    /// `SetTransmissionType`.
    pub transmission: TransmissionKind,
    /// `SetTireType`.
    pub tire: TireKind,
    /// `SetTirePressure` in Pa (FEDA; 0 elsewhere, the ChTire default).
    pub tire_pressure: f64,
    /// `SetTireStepSize` in s; not positive means the step of the system.
    pub tire_step_size: f64,
    /// `SetTireCollisionType`: how each tire samples the terrain.
    pub tire_collision: DiscMethod,
    /// `SetInitPosition`: the chassis reference frame in the world.
    pub init_position: Frame,
    /// `SetInitFwdVel` in m/s.
    pub init_fwd_vel: f64,
    /// `SetInitWheelAngVel` in rad/s, left and right of the first two axles
    /// ([VehicleModel::init_wheel_ang_vels] has every axle).
    pub init_wheel_ang_vel: [f64; 4],
    /// `SetAerodynamicDrag`: drag coefficient, frontal area in m² and air
    /// density in kg/m³, or None.
    pub aerodynamic_drag: Option<[f64; 3]>,
    /// `EnableBrakeLocking`.
    pub brake_locking: bool,
    /// The tire inflation mode of `mrole::mrole` (`SelectRoadOperation`, ...); the other wrappers have none and
    /// ignore it.
    pub operation: TireOperation,
}

/// The classes that a wrapper builds for each option value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModelClasses {
    /// The name of the wrapper class, e.g. `"HMMWV_Full"`.
    pub name: &'static str,
    /// The vehicle class (a description of [super::json]) for a driveline,
    /// brake and steering choice.
    pub vehicles: &'static [((DriveKind, BrakeType, SteeringKind), &'static str)],
    /// The engine class of each engine type that the model provides.
    pub engines: &'static [(EngineKind, &'static str)],
    /// The transmission class of each transmission type.
    pub transmissions: &'static [(TransmissionKind, &'static str)],
    /// The tire class of each tire type.
    pub tires: &'static [(TireKind, &'static str)],
    /// The defaults of the C++ constructor.
    pub defaults: ModelOptions,
}

pub(super) const HMMWV_DEFAULTS: ModelOptions = ModelOptions {
    contact_method: ContactMethod::Nsc,
    chassis_fixed: false,
    chassis_collision: ChassisCollision::None,
    brake: BrakeType::Simple,
    drive: DriveKind::Awd,
    steering: SteeringKind::PitmanArm,
    engine: EngineKind::Shafts,
    transmission: TransmissionKind::AutomaticShafts,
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

const HMMWV_ENGINES: &[(EngineKind, &str)] = &[
    (EngineKind::Shafts, "HMMWV_EngineShafts"),
    (EngineKind::SimpleMap, "HMMWV_EngineSimpleMap"),
    (EngineKind::Simple, "HMMWV_EngineSimple"),
];

const HMMWV_TRANSMISSIONS: &[(TransmissionKind, &str)] = &[
    (
        TransmissionKind::AutomaticShafts,
        "HMMWV_AutomaticTransmissionShafts",
    ),
    (
        TransmissionKind::AutomaticSimpleMap,
        "HMMWV_AutomaticTransmissionSimpleMap",
    ),
    (
        TransmissionKind::AutomaticSimpleCvt,
        "HMMWV_AutomaticTransmissionSimpleCVT",
    ),
];

const HMMWV_TIRES: &[(TireKind, &str)] = &[
    (TireKind::Rigid, "HMMWV_RigidTire"),
    (TireKind::RigidMesh, "HMMWV_RigidTire"),
    (TireKind::Fiala, "HMMWV_FialaTire"),
    (TireKind::TMeasy, "HMMWV_TMeasyTire"),
    (TireKind::TMsimple, "HMMWV_TMsimpleTire"),
    (TireKind::Pac89, "HMMWV_Pac89Tire"),
    (TireKind::Pac02, "HMMWV_Pac02Tire"),
    (TireKind::Ancf, "HMMWV_ANCFTire"),
    (TireKind::Ancf4Lumped, "HMMWV_ANCF4LumpedTire"),
    (TireKind::Reissner, "HMMWV_ReissnerTire"),
];

/// The HMMWV wrapper classes (`hmmwv::HMMWV_Full`, `hmmwv::HMMWV_Reduced`).
const HMMWV: &[ModelClasses] = &[
    ModelClasses {
        name: "HMMWV_Full",
        vehicles: &[
            (
                (DriveKind::Awd, BrakeType::Simple, SteeringKind::PitmanArm),
                "HMMWV_VehicleFull",
            ),
            (
                (
                    DriveKind::Awd,
                    BrakeType::Simple,
                    SteeringKind::PitmanArmShafts,
                ),
                "HMMWV_VehicleFull",
            ),
            (
                (DriveKind::Rwd, BrakeType::Shafts, SteeringKind::RackPinion),
                "HMMWV_VehicleFull_RWD_Shafts_RackPinion",
            ),
        ],
        engines: HMMWV_ENGINES,
        transmissions: HMMWV_TRANSMISSIONS,
        tires: HMMWV_TIRES,
        defaults: HMMWV_DEFAULTS,
    },
    ModelClasses {
        name: "HMMWV_Reduced",
        vehicles: &[(
            (DriveKind::Awd, BrakeType::Simple, SteeringKind::RackPinion),
            "HMMWV_VehicleReduced",
        )],
        engines: HMMWV_ENGINES,
        transmissions: HMMWV_TRANSMISSIONS,
        tires: HMMWV_TIRES,
        defaults: ModelOptions {
            steering: SteeringKind::RackPinion,
            ..HMMWV_DEFAULTS
        },
    },
];

/// The Jeep Cherokee wrapper (`jeep::Cherokee`): one vehicle class with shaft
/// brakes, whose `Create` falls through from the simple to the shaft brakes,
/// the simple-map engine and transmission for every engine and transmission
/// type (the wrapper has no setter for them), and the TMeasy tire for every
/// type but the rigid ones ("Unsupported Tire Model Type! Switching to
/// TMeasy.").
const CHEROKEE: &[ModelClasses] = &[ModelClasses {
    name: "Cherokee",
    vehicles: &[
        (
            (DriveKind::Awd, BrakeType::Shafts, SteeringKind::RotaryArm),
            "Cherokee_Vehicle",
        ),
        (
            (DriveKind::Awd, BrakeType::Simple, SteeringKind::RotaryArm),
            "Cherokee_Vehicle",
        ),
    ],
    engines: &[
        (EngineKind::Shafts, "Cherokee_EngineSimpleMap"),
        (EngineKind::SimpleMap, "Cherokee_EngineSimpleMap"),
        (EngineKind::Simple, "Cherokee_EngineSimpleMap"),
    ],
    transmissions: &[
        (
            TransmissionKind::AutomaticShafts,
            "Cherokee_AutomaticTransmissionSimpleMap",
        ),
        (
            TransmissionKind::AutomaticSimpleMap,
            "Cherokee_AutomaticTransmissionSimpleMap",
        ),
        (
            TransmissionKind::AutomaticSimpleCvt,
            "Cherokee_AutomaticTransmissionSimpleMap",
        ),
        (
            TransmissionKind::ManualShafts,
            "Cherokee_AutomaticTransmissionSimpleMap",
        ),
    ],
    tires: &[
        (TireKind::Rigid, "Cherokee_RigidTire"),
        (TireKind::RigidMesh, "Cherokee_RigidTire"),
        (TireKind::Fiala, "Cherokee_TMeasyTire"),
        (TireKind::TMeasy, "Cherokee_TMeasyTire"),
        (TireKind::TMsimple, "Cherokee_TMeasyTire"),
        (TireKind::Pac89, "Cherokee_TMeasyTire"),
        (TireKind::Pac02, "Cherokee_TMeasyTire"),
        (TireKind::Ancf, "Cherokee_TMeasyTire"),
        (TireKind::Ancf4Lumped, "Cherokee_TMeasyTire"),
        (TireKind::Reissner, "Cherokee_TMeasyTire"),
    ],
    defaults: ModelOptions {
        brake: BrakeType::Shafts,
        steering: SteeringKind::RotaryArm,
        engine: EngineKind::SimpleMap,
        transmission: TransmissionKind::AutomaticSimpleMap,
        tire: TireKind::TMeasy,
        ..HMMWV_DEFAULTS
    },
}];

/// The wrapper classes of the port, one list per model family: a family adds
/// its list here and its constants above, so that two families never edit
/// the same lines.
const FAMILIES: &[&[ModelClasses]] = &[
    HMMWV,
    CHEROKEE,
    &super::trucks::WRAPPERS,
    &super::car_wrappers::WRAPPERS,
    super::man::WRAPPERS,
    &[ModelClasses {
        name: "FEDA",
        vehicles: &[
            (
                (DriveKind::Awd, BrakeType::Simple, SteeringKind::PitmanArm),
                "FEDA_Vehicle",
            ),
            (
                (DriveKind::Awd, BrakeType::Shafts, SteeringKind::PitmanArm),
                "FEDA_Vehicle",
            ),
        ],
        engines: &[(EngineKind::SimpleMap, "FEDA_EngineSimpleMap")],
        transmissions: &[(
            TransmissionKind::AutomaticSimpleMap,
            "FEDA_AutomaticTransmissionSimpleMap",
        )],
        tires: &[
            (TireKind::Rigid, "FEDA_RigidTire"),
            (TireKind::RigidMesh, "FEDA_RigidTire"),
            (TireKind::Pac02, "FEDA_Pac02Tire"),
            (TireKind::TMsimple, "FEDA_TMsimpleTire"),
            (TireKind::TMeasy, "FEDA_TMeasyTire"),
        ],
        defaults: ModelOptions {
            engine: EngineKind::SimpleMap,
            transmission: TransmissionKind::AutomaticSimpleMap,
            tire_pressure: super::feda::WRAPPER_TIRE_PRESSURE,
            ..HMMWV_DEFAULTS
        },
    }],
];

fn models() -> impl Iterator<Item = &'static ModelClasses> {
    FAMILIES.iter().flat_map(|family| family.iter())
}

/// The names of the wrapper classes that [VehicleModel::new] takes.
pub fn model_names() -> Vec<&'static str> {
    models().map(|m| m.name).collect()
}

/// The classes of the wrapper named `name`, or None.
pub fn model_classes(name: &str) -> Option<&'static ModelClasses> {
    models().find(|m| m.name == name)
}

/// Why [VehicleModel::initialize] refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelError {
    /// The model has no vehicle class for the driveline, brake and steering.
    NoVehicleClass,
    /// The model has no class for the tire type.
    NoTireClass,
    /// The port does not build this option yet (see the module documentation).
    Unsupported(&'static str),
    /// The caller did not give the text of this Wavefront file, named by its path in `data/vehicle`.
    MissingFile(&'static str),
    /// A description or a part was refused by its reader or installer.
    Invalid,
}

/// A wrapper class of chrono_models/vehicle and its options, before
/// `Initialize`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleModel {
    classes: &'static ModelClasses,
    tire_surface: crate::tire_fea::links::ContactSettings,
    tire_ground_mask: i16,
    options: ModelOptions,
    /// The initial wheel speeds of the third and the fourth axle.
    further_omegas: [f64; 4],
    /// The number of wheel speeds that the caller set, 0 for the defaults.
    omegas_set: usize,
    compiled_quirks: bool,
    tierod_bodies: bool,
    rigid_column: bool,
    walking_beam: bool,
    artcar: ArtcarOptions,
    ride_height: i32,
    damper_mode: i32,
}

// ChTire::m_stepsize of a new tire in s (ChTire.cpp:40).
const CHRONO_TIRE_STEP: f64 = 1e-3;

impl VehicleModel {
    /// The wrapper named `name` (see [model_names]) with the defaults of its
    /// constructor, or None.
    pub fn new(name: &str) -> Option<Self> {
        let classes = model_classes(name)?;
        Some(Self {
            classes,
            options: classes.defaults,
            tire_surface: Default::default(),
            tire_ground_mask: crate::collision::CollisionModel::default().family_mask(),
            further_omegas: [0.; 4],
            omegas_set: 0,
            compiled_quirks: false,
            tierod_bodies: false,
            rigid_column: false,
            walking_beam: false,
            artcar: ArtcarOptions::default(),
            ride_height: 1,
            damper_mode: 1,
        })
    }

    /// The name of the wrapper class.
    pub fn name(&self) -> &'static str {
        self.classes.name
    }

    /// The options as set.
    pub fn options(&self) -> &ModelOptions {
        &self.options
    }

    /// `SetContactMethod`: the contact law of the system that
    /// [Self::initialize] makes. A given system keeps its own law, as in C++.
    pub fn set_contact_method(&mut self, method: ContactMethod) {
        self.options.contact_method = method;
    }

    /// `SetChassisFixed`.
    pub fn set_chassis_fixed(&mut self, fixed: bool) {
        self.options.chassis_fixed = fixed;
    }

    /// `SetChassisCollisionType`.
    pub fn set_chassis_collision_type(&mut self, collision: ChassisCollision) {
        self.options.chassis_collision = collision;
    }

    /// `SetBrakeType`.
    pub fn set_brake_type(&mut self, brake: BrakeType) {
        self.options.brake = brake;
    }

    /// `SetDriveType`.
    pub fn set_drive_type(&mut self, drive: DriveKind) {
        self.options.drive = drive;
    }

    /// `SetSteeringType`.
    pub fn set_steering_type(&mut self, steering: SteeringKind) {
        self.options.steering = steering;
    }

    /// `SetEngineType`.
    pub fn set_engine_type(&mut self, engine: EngineKind) {
        self.options.engine = engine;
    }

    /// `SetTransmissionType`.
    pub fn set_transmission_type(&mut self, transmission: TransmissionKind) {
        self.options.transmission = transmission;
    }

    /// `SetTireType`.
    pub fn set_tire_type(&mut self, tire: TireKind) {
        self.options.tire = tire;
    }

    /// Ride height and damper mode of the FEDA constructor.
    pub fn feda_settings(&self) -> Option<(i32, i32)> {
        (self.name() == "FEDA").then_some((self.ride_height, self.damper_mode))
    }

    /// Select low (0), on-road (1) or obstacle crossing (2) on the FEDA before initialization.
    pub fn set_ride_height(&mut self, height: i32) -> bool {
        if self.name() != "FEDA" || !(0..=2).contains(&height) {
            return false;
        }
        self.ride_height = height;
        true
    }

    /// Select frequency-sensitive (1), passive low (2) or passive high (3) FEDA damping.
    pub fn set_damper_mode(&mut self, mode: i32) -> bool {
        if self.name() != "FEDA" || !(1..=3).contains(&mode) {
            return false;
        }
        self.damper_mode = mode;
        true
    }

    /// `SetTirePressure` in Pa; false, unchanged, for a value that is not
    /// finite.
    pub fn set_tire_pressure(&mut self, pressure: f64) -> bool {
        let ok = pressure.is_finite();
        if ok {
            self.options.tire_pressure = pressure;
        }
        ok
    }

    /// `SetTireStepSize` in s; false, unchanged, for a value that is not
    /// finite. Without a positive step the bristle states of the tires advance
    /// over the system step; `ChTire` keeps its 1 ms whatever that step is,
    /// as [Self::set_compiled_quirks] does.
    pub fn set_tire_step_size(&mut self, step: f64) -> bool {
        let ok = step.is_finite();
        if ok {
            self.options.tire_step_size = step;
        }
        ok
    }

    /// `SetTireCollisionType`: `SINGLE_POINT`, `FOUR_POINTS` or `ENVELOPE`.
    pub fn set_tire_collision_type(&mut self, collision: DiscMethod) {
        self.options.tire_collision = collision;
    }

    /// `SetInitPosition`; false, unchanged, for a position that is not finite
    /// or a rotation that is not a unit quaternion.
    pub fn set_init_position(&mut self, frame: Frame) -> bool {
        let ok = frame.position.is_finite()
            && frame.rotation.is_finite()
            && (frame.rotation.norm() - 1.).abs() <= 1e-9;
        if ok {
            self.options.init_position = frame;
        }
        ok
    }

    /// `SetInitFwdVel` in m/s; false, unchanged, for a value that is not
    /// finite.
    pub fn set_init_fwd_vel(&mut self, speed: f64) -> bool {
        let ok = speed.is_finite();
        if ok {
            self.options.init_fwd_vel = speed;
        }
        ok
    }

    /// `SetInitWheelAngVel` of a two-axle vehicle in rad/s, front left to
    /// rear right; false, unchanged, for a value that is not finite.
    pub fn set_init_wheel_ang_vel(&mut self, omega: [f64; 4]) -> bool {
        self.set_init_wheel_ang_vels(&omega)
    }

    /// `SetInitWheelAngVel` in rad/s, left and right of every axle from the
    /// front. False, unchanged, for a value that is not finite or a number of
    /// values other than 4, 6 and 8; [Self::initialize_in] refuses
    /// ([ModelError::Invalid]) a number other than that of the wheels, which
    /// `ChWheeledVehicle::Initialize` reads past its end. The compiled `mrole_Full` uses the first four values only,
    /// 1 and 2 for the wheels of the axles 0 and 1, 3 and 4 for those of the axles 2 and 3
    /// (mrole_VehicleFull.cpp:168-175); [Self::set_compiled_quirks] does the same.
    pub fn set_init_wheel_ang_vels(&mut self, omega: &[f64]) -> bool {
        let ok = matches!(omega.len(), 4 | 6 | 8) && omega.iter().all(|x| x.is_finite());
        if ok {
            let (first, further) = omega.split_at(4);
            self.options.init_wheel_ang_vel.copy_from_slice(first);
            self.further_omegas = [0.; 4];
            self.further_omegas[..further.len()].copy_from_slice(further);
            self.omegas_set = omega.len();
        }
        ok
    }

    /// The initial wheel speeds for a vehicle with `axles` axles, or None
    /// when the caller set another number of values.
    pub fn init_wheel_ang_vels(&self, axles: usize) -> Option<Vec<f64>> {
        if axles > 4 || !(self.omegas_set == 0 || self.omegas_set == 2 * axles) {
            return None;
        }
        let first = self.options.init_wheel_ang_vel.iter();
        let all = first.chain(&self.further_omegas).copied();
        Some(all.take(2 * axles).collect())
    }

    /// Start and lock the brakes as the compiled classes do: at an initial
    /// forward speed only the chassis moves, and the shafts start as
    /// [WheeledVehicle::install_spinning] describes, and a brake that locked its
    /// hub keeps it when locking is disabled
    /// ([WheeledVehicle::enable_brake_locking_with]). The tires without a step
    /// of their own take 1 ms at any system step. A step without NSC contacts
    /// takes the brake command, the torques of a shaft engine and converter, the
    /// steering input of a rack and the aerodynamic drag of the synchronization
    /// before ([WheeledVehicle::set_brake_lag],
    /// [WheeledVehicle::set_powertrain_lag],
    /// [WheeledVehicle::set_steering_lag], [WheeledVehicle::set_load_lag]).
    /// Coupled ANCF4 tires replay the compiled Euler damping convention of
    /// [crate::ancf_core::Mesh::set_compiled_quirks]. With these tires HMMWV_Full
    /// also replays the compiled Pitman steering idler Jacobian
    /// ([crate::physics::CompiledQuirks::revolute_spherical_jacobian]). Off by default.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// `SetAerodynamicDrag`; false, unchanged, when `½ cd area air_density`
    /// is not finite.
    pub fn set_aerodynamic_drag(&mut self, cd: f64, area: f64, air_density: f64) -> bool {
        let ok = (0.5 * cd * area * air_density).is_finite();
        if ok {
            self.options.aerodynamic_drag = Some([cd, area, air_density]);
        }
        ok
    }

    /// `EnableBrakeLocking`.
    pub fn enable_brake_locking(&mut self, lock: bool) {
        self.options.brake_locking = lock;
    }

    /// `HMMWV_Full::SetRigidSteeringColumn`. The default column uses a
    /// torsion spring. This setting affects only `PitmanArmShafts`.
    pub fn set_rigid_steering_column(&mut self, rigid: bool) -> bool {
        if self.name() != "HMMWV_Full" {
            return false;
        }
        self.rigid_column = rigid;
        true
    }

    /// `HMMWV_Full::UseTierodBodies`: tie rods as bodies with joints in place
    /// of distance constraints (the default). False, unchanged, for the other
    /// wrappers, which have no such option.
    pub fn use_tierod_bodies(&mut self, bodies: bool) -> bool {
        let ok = self.name() == "HMMWV_Full";
        if ok {
            self.tierod_bodies = bodies;
        }
        ok
    }

    /// `ARTcar::SetMaxMotorVoltageRatio`, `SetStallTorque` and `SetTireRollingResistance`. False, unchanged, for the
    /// other wrappers and for values that [ArtcarOptions::json] refuses.
    pub fn set_artcar_options(&mut self, options: ArtcarOptions) -> bool {
        let ok = self.name() == "ARTcar" && options.json("ARTcar_EngineSimpleMap").is_some();
        if ok {
            self.artcar = options;
        }
        ok
    }

    /// `MTV::UseWalkingBeamRearSuspension`: rear axles with three links in place of leaf springs (the default); their
    /// springs stand on the walking beams either way. False, unchanged, for the other wrappers, which have no such
    /// option.
    pub fn use_walking_beam_rear_suspension(&mut self, walking_beam: bool) -> bool {
        let ok = self.name() == "MTV";
        if ok {
            self.walking_beam = walking_beam;
        }
        ok
    }

    /// `mrole::SelectRoadOperation`, `SelectOffroadSoilOperation` and
    /// `SelectOffroadSandOperation`.
    pub fn select_operation(&mut self, operation: TireOperation) {
        self.options.operation = operation;
    }

    /// `mrole::GetMaxTireSpeed` in m/s for the operation mode, or None for a
    /// wrapper without the modes.
    pub fn max_tire_speed(&self) -> Option<f64> {
        let mrole = self.name().starts_with("mrole_");
        mrole.then(|| self.options.operation.max_tire_speed())
    }

    /// The vehicle, engine, transmission and tire classes that `Initialize`
    /// builds with these options; the engine and transmission are None where
    /// the model does not provide the type.
    pub fn parts(&self) -> Result<ModelParts, ModelError> {
        let o = &self.options;
        let c = self.classes;
        let vehicle = c
            .vehicles
            .iter()
            .find(|(key, _)| *key == (o.drive, o.brake, o.steering))
            .ok_or(ModelError::NoVehicleClass)?
            .1;
        let vehicle = match vehicle {
            "HMMWV_VehicleFull" if self.tierod_bodies => "HMMWV_VehicleFull_Tierods",
            "HMMWV_VehicleFull_RWD_Shafts_RackPinion" if self.tierod_bodies => {
                "HMMWV_VehicleFull_RWD_Shafts_RackPinion_Tierods"
            }
            _ => vehicle,
        };
        let find = |list: &[(TireKind, &'static str)]| {
            list.iter().find(|(k, _)| *k == o.tire).map(|(_, n)| *n)
        };
        let engine = c.engines.iter().find(|(k, _)| *k == o.engine).map(|e| e.1);
        Ok(ModelParts {
            vehicle,
            engine,
            transmission: engine
                .and_then(|e| {
                    super::man::own_transmission(e).or_else(|| super::trucks::own_transmission(e))
                })
                .or_else(|| {
                    let mut list = c.transmissions.iter();
                    list.find(|(k, _)| *k == o.transmission).map(|t| t.1)
                }),
            tire: o
                .operation
                .tire_class(find(c.tires).ok_or(ModelError::NoTireClass)?),
        })
    }

    /// `Initialize` of a wrapper constructed without a system: a new [System]
    /// with gravity -9.81 m/s² along Z, the contact law of
    /// [Self::set_contact_method], the Barzilai-Borwein
    /// solver with 150 iterations and a contact recovery speed of 0.6 m/s, as
    /// `ChVehicle` sets them; the vehicle on a flat terrain at height 0 with
    /// friction 0.8 until the caller sets [System::wheel_terrain_mut].
    pub fn initialize(&self) -> Result<ModelVehicle, ModelError> {
        self.initialize_with(&|_| None)
    }

    /// [Self::initialize] with the Wavefront files that the chassis types `HULLS` and `MESH` and the tire type
    /// `RIGID_MESH` read: `files` returns the text of a file by its path in `data/vehicle`.
    /// [ModelError::MissingFile] for a file that it does not know.
    pub fn initialize_with(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<ModelVehicle, ModelError> {
        self.initialize_with_geometry(files, None)
    }

    /// Initialize an HMMWV with caller-supplied collision geometry in chassis REF axes.
    /// A replacement skips the stock chassis file. Detected NSC and SMC contacts use the
    /// material of the contacting shape. None keeps the standard wrapper behavior.
    pub fn initialize_with_geometry(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        geometry: Option<&crate::utils::body_geometry::BodyGeometry>,
    ) -> Result<ModelVehicle, ModelError> {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        world.joint_solver = Solver::ChronoBb;
        let settings = BbContactSettings {
            max_iterations: 150,
            ..Default::default()
        };
        if !world.set_bb_contact_settings(settings)
            || !world.set_max_penetration_recovery_speed(Some(0.6))
        {
            return Err(ModelError::Invalid);
        }
        if self.options.contact_method == ContactMethod::Smc && !world.set_smc(Some(Smc::default()))
        {
            return Err(ModelError::Invalid);
        }
        let mut train = Train::default();
        let mut links = Couplings::default();
        let systems = (&mut world, &mut train, &mut links);
        let vehicle = self.initialize_in_with_geometry(systems, files, geometry)?;
        Ok(ModelVehicle {
            world,
            train,
            links,
            vehicle,
        })
    }

    /// `Initialize` of a wrapper constructed with a system: the vehicle, its
    /// powertrain and its tires in `world`, `train` and `links`, which stay
    /// unchanged when the call fails. The contact law of `world` stays: C++
    /// uses `SetContactMethod` for the system of the vehicle only.
    pub fn initialize_in(
        &self,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
    ) -> Result<WheeledVehicle, ModelError> {
        self.initialize_in_with((world, train, links), &|_| None)
    }

    /// [Self::initialize_in] with the files of [Self::initialize_with].
    pub fn initialize_in_with(
        &self,
        (world, train, links): (&mut System, &mut Train, &mut Couplings),
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<WheeledVehicle, ModelError> {
        self.initialize_in_with_geometry((world, train, links), files, None)
    }

    /// [Self::initialize_with_geometry] in an existing system, with atomic installation.
    pub fn initialize_in_with_geometry(
        &self,
        (world, train, links): (&mut System, &mut Train, &mut Couplings),
        files: &dyn Fn(&str) -> Option<String>,
        geometry: Option<&crate::utils::body_geometry::BodyGeometry>,
    ) -> Result<WheeledVehicle, ModelError> {
        self.initialize_components((world, train, links), files, geometry, false)
    }

    // HMMWV FEA tires attach to the spindles after the bare wheels are installed.
    fn initialize_components(
        &self,
        (world, train, links): (&mut System, &mut Train, &mut Couplings),
        files: &dyn Fn(&str) -> Option<String>,
        geometry: Option<&crate::utils::body_geometry::BodyGeometry>,
        bare_wheels: bool,
    ) -> Result<WheeledVehicle, ModelError> {
        if !bare_wheels && self.deformable_spec().is_some() {
            return Err(ModelError::NoTireClass);
        }
        let o = &self.options;
        let parts = self.parts()?;
        if geometry.is_none() {
            self.chassis_collision_models(o.contact_method, files)?;
        }
        let mut simple = None;
        let power = match (parts.engine, parts.transmission) {
            (Some(e), Some(t)) => {
                let (e, t) = (self.class_json(e), self.class_json(t));
                let (e, t) = e.zip(t).ok_or(ModelError::Invalid)?;
                // The templates of the classes, not the options, pick the
                // powertrain: a wrapper may build one class for every type.
                let shafts = (
                    template(&e)? == "EngineShafts",
                    template(&t)?.ends_with("TransmissionShafts"),
                );
                match shafts {
                    (true, true) => {
                        Some(ShaftPowertrainSpec::from_json(&e, &t).ok_or(ModelError::Invalid)?)
                    }
                    (false, false) => {
                        let p = ConfiguredPowertrain::from_json(&e, &t);
                        simple = Some(p.ok_or(ModelError::Invalid)?);
                        None
                    }
                    _ => return Err(ModelError::Unsupported("a shaft and a simple part")),
                }
            }
            _ => None,
        };
        let manifest = self.manifest(parts.vehicle).ok_or(ModelError::Invalid)?;
        let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
        let systems = (&mut w, &mut t, &mut l);
        let mut car = self
            .install(&manifest, power.as_ref(), systems)
            .ok_or(ModelError::Invalid)?;
        if let crate::wheeled::Steering::Column(column) = car.car.steering {
            if self.compiled_quirks {
                // Replay the pre-#648 world hinge axis as a body-local direction.
                let arm = w.body(column.arm).ok_or(ModelError::Invalid)?;
                let axis = arm.orientation.rotate(Vec3::Z);
                if !l.set_shaft_direction(column.coupling, axis, &w, &t) {
                    return Err(ModelError::Invalid);
                }
            }
        }
        if let Some(p) = simple {
            car.initialize_simple_powertrain(p)
                .ok_or(ModelError::Invalid)?;
        }
        let mut wheels: Vec<usize> = car.wheels().chain(car.outer_wheels()).collect();
        if !bare_wheels {
            // A wrapper may put another class on the rear axle.
            let tires = [parts.tire, super::car_wrappers::rear_tire(parts.tire)];
            let tires = [
                self.fitted_tire(tires[0], files)?,
                self.fitted_tire(tires[1], files)?,
            ];
            let twins = car.car.outer_wheels[0].iter().flatten().copied();
            let front: Vec<usize> = car.wheels().take(2).chain(twins).collect();
            let others: Vec<usize> = wheels
                .iter()
                .copied()
                .filter(|id| !front.contains(id))
                .collect();
            if car.outer_wheels().next().is_some() && template(&tires[1])? == "RigidTire" {
                return Err(ModelError::Unsupported("two rigid tires on one spindle"));
            }
            for (wheels, tire) in [&front, &others].into_iter().zip(&tires) {
                super::cars::fit_tires(&mut w, wheels, tire, files).ok_or(ModelError::Invalid)?;
            }
        }
        if let Some((class, tire)) = super::trucks::trailer(self.name()) {
            let spec = super::truck_vehicle::spec(class, TrailerSpec::from_json);
            let spec = spec.ok_or(ModelError::Invalid)?;
            let omega = self
                .start_omegas(car.axle_count())
                .ok_or(ModelError::Invalid)?;
            let spin = [omega[omega.len() - 2], omega[omega.len() - 1]];
            let systems = (&mut w, &mut t, &mut l);
            car.attach_trailer(&spec, systems, spin, self.compiled_quirks)
                .ok_or(ModelError::Invalid)?;
            let own = car.trailer().map_or(0, |t| 2 * t.first_axle);
            let behind: Vec<usize> = car.wheels().skip(own).collect();
            let tire = self.class_json(tire).ok_or(ModelError::Invalid)?;
            super::cars::fit_tires(&mut w, &behind, &tire, files).ok_or(ModelError::Invalid)?;
            wheels.extend(behind);
        }
        // The historical FEDA wrapper (47d2a9b0d1) omitted the collision
        // argument for TMeasy only. Current C++ forwards it to all four wheels.
        let collision =
            if self.compiled_quirks && self.name() == "FEDA" && o.tire == TireKind::TMeasy {
                DiscMethod::Single
            } else {
                o.tire_collision
            };
        for wheel in wheels.into_iter().filter(|_| !bare_wheels) {
            let step = match o.tire_step_size {
                h if h > 0. => Some(h),
                _ => self.compiled_quirks.then_some(CHRONO_TIRE_STEP),
            };
            if !w.set_wheel_disc_method(wheel, collision) || !w.set_tire_step(wheel, step) {
                return Err(ModelError::Invalid);
            }
        }
        if let Some([cd, area, rho]) = o.aerodynamic_drag {
            car.set_aerodynamic_drag(&mut w, cd, area, rho)
                .ok_or(ModelError::Invalid)?;
        }
        let lag = self.compiled_quirks;
        car.set_brake_lag(&mut w, lag).ok_or(ModelError::Invalid)?;
        car.set_powertrain_lag(lag);
        car.set_steering_lag(&mut w, lag)
            .ok_or(ModelError::Invalid)?;
        car.set_load_lag(lag);
        // Kraz_tractor_Chassis.cpp:39-40 drops the argument `fixed` of its constructor.
        if o.chassis_fixed && !(self.compiled_quirks && self.name() == "Kraz") {
            w.body_mut(car.car.chassis.body)
                .ok_or(ModelError::Invalid)?
                .fixed = true;
        }
        if o.brake_locking {
            car.enable_brake_locking_with(&mut w, true, self.compiled_quirks)
                .ok_or(ModelError::Invalid)?;
        }
        if let Some(geometry) = geometry {
            let method = w.contact_method().unwrap_or(o.contact_method);
            let body = w
                .body_mut(car.car.chassis.body)
                .ok_or(ModelError::Invalid)?;
            self.install_chassis_geometry(body, method, geometry)?;
        }
        *world = w;
        *train = t;
        *links = l;
        Ok(car)
    }

    /// The description of the vehicle class `class`, with the values of the compiled class under
    /// [Self::set_compiled_quirks].
    fn manifest(&self, class: &str) -> Option<Manifest> {
        if class == "FEDA_Vehicle" {
            let mut feda = super::feda::FedaVehicle::new(
                self.options.brake,
                self.ride_height,
                self.damper_mode,
            );
            feda.compiled_quirks = self.compiled_quirks;
            let spec = feda.spec()?;
            let files = spec
                .files()
                .iter()
                .map(|(k, v)| (k.as_str(), v.as_str()))
                .collect();
            let mut manifest = Manifest::read(spec.manifest(), &files)?;
            if self.compiled_quirks {
                match &mut manifest {
                    Manifest::Two(s) => super::cars::compile_suspensions(s),
                    Manifest::Model(s) => super::cars::compile_suspensions(s),
                    _ => return None,
                }
            }
            return Some(manifest);
        }
        let edits = self.edits(class);
        let text = super::compiled_vehicle(class, self.compiled_quirks, &edits)?;
        let files = super::compiled_input_files(class, self.compiled_quirks, &edits)?;
        let catalog = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        let mut manifest = Manifest::read(&text, &catalog)?;
        if self.name() == "HMMWV_Full" && self.options.steering == SteeringKind::PitmanArmShafts {
            let (arm, column) = crate::hmmwv::pitman_arm_shafts(self.rigid_column)?;
            let Manifest::Two(spec) = &mut manifest else {
                return None;
            };
            spec.steering = SteeringSpec::Column(Box::new(arm), column);
        }
        Some(manifest)
    }

    /// The parts of the vehicle class that follow the options beyond its description.
    fn edits(&self, class: &str) -> Vec<super::Edit> {
        match self.name() {
            "mrole_Full" | "mrole_Reduced" => {
                super::trucks::mrole_edits(class, self.options.drive, self.options.brake)
            }
            "MTV" if !self.walking_beam => super::trucks::MTV_LEAF_SPRINGS.to_vec(),
            _ => Vec::new(),
        }
    }

    /// The initial speeds of the wheels of a vehicle with `axles` axles.
    fn start_omegas(&self, axles: usize) -> Option<Vec<f64>> {
        if self.compiled_quirks && self.name() == "Kraz" {
            // Kraz.cpp:93 does not hand m_initOmega to the tractor.
            return Some(vec![0.; 2 * axles]);
        }
        if self.compiled_quirks && self.name() == "mrole_Full" {
            // mrole_VehicleFull.cpp:168-175 gives the first two speeds to both steered axles and the next two to
            // both rear axles, and reads no other.
            let o = self.options.init_wheel_ang_vel;
            return Some(vec![o[0], o[1], o[0], o[1], o[2], o[3], o[2], o[3]]);
        }
        self.init_wheel_ang_vels(axles)
    }

    /// The vehicle of a manifest.
    fn install(
        &self,
        manifest: &Manifest,
        power: Option<&ShaftPowertrainSpec>,
        systems: (&mut System, &mut Train, &mut Couplings),
    ) -> Option<WheeledVehicle> {
        type Car = WheeledVehicle;
        let (frame, speed) = (self.options.init_position, self.options.init_fwd_vel);
        let quirks = self.compiled_quirks;
        let four = || self.init_wheel_ang_vels(2)?.try_into().ok();
        match manifest {
            Manifest::Two(spec) => {
                Car::install_spinning(spec, power, systems, frame, speed, four()?, quirks)
            }
            Manifest::Model(spec) => {
                let (world, train, links) = systems;
                let at = (&mut *world, train, links);
                let mut car = Car::install_model(spec, power, at, frame, speed, four()?, quirks)?;
                if self.name() == "Duro" {
                    super::trucks::add_stabilizer(&mut car, world, &spec.axles)?;
                    if !quirks {
                        let velocity = frame.rotation.rotate(speed * Vec3::X);
                        for id in car.body_range() {
                            world.body_mut(id)?.velocity = velocity;
                        }
                    }
                }
                Some(car)
            }
            Manifest::Multi(spec) => {
                let omega = self.start_omegas(spec.axles.len())?;
                Car::install_multi_axle(spec, power, systems, frame, speed, &omega, quirks)
            }
            Manifest::Torsion(spec) => {
                let omega = self.start_omegas(spec.vehicle.axles.len())?;
                Car::install_torsion(spec, power, systems, frame, speed, &omega, quirks)
            }
            Manifest::Walking(spec) => {
                let omega = self.start_omegas(spec.vehicle.axles.len())?;
                Car::install_walking_beam(spec, power, systems, frame, speed, &omega, quirks)
            }
            Manifest::Simple(spec) => {
                let omega = self.start_omegas(spec.axles.len())?;
                Car::install_simple_axles(spec, power, systems, frame, speed, &omega, quirks)
            }
        }
    }

    /// The description of an engine, transmission or tire class with the options of the wrapper: the tire pressure of
    /// the FEDA and the motor and tire values of the ARTcar constructor.
    fn class_json(&self, class: &str) -> Option<String> {
        if class == "FEDA_Pac02Tire" {
            super::feda::pac02_json(self.options.tire_pressure)
        } else if self.name() == "ARTcar" {
            self.artcar.json(class)
        } else {
            super::compiled_json(class, self.compiled_quirks)
        }
    }

    fn fitted_tire(
        &self,
        class: &str,
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<String, ModelError> {
        let text = self.class_json(class).ok_or(ModelError::Invalid)?;
        // The template of the class, not the option, picks the model: a
        // wrapper that falls back to another tire class for an option (as
        // `jeep::Cherokee` builds TMeasy tires for every non-rigid type) is
        // built as C++ builds it.
        match template(&text)?.as_str() {
            "RigidTire" => {
                let kind = self.options.tire;
                if let (TireKind::RigidMesh, Some((file, _))) =
                    (kind, super::contact::tire_contact_mesh(class))
                {
                    super::contact::read_file(files, file)?;
                }
                contact::with_contact_mesh(class, kind, text).ok_or(ModelError::Invalid)
            }
            "FialaTire" | "TMeasyTire" | "TMsimpleTire" | "Pac89Tire" | "Pac02Tire" => Ok(text),
            _ => Err(ModelError::Unsupported("deformable tires on a vehicle")),
        }
    }
}

/// A vehicle manifest in the reader that takes it.
enum Manifest {
    Two(VehicleSpec),
    Model(ModelVehicleSpec),
    Multi(MultiAxleSpec),
    Torsion(TorsionTruckSpec),
    Walking(WalkingBeamSpec),
    Simple(SimpleAxlesSpec),
}

impl Manifest {
    /// The first reader that takes the text: two axles with hub brakes and a
    /// shaft driveline, two axles with another brake or driveline, then three
    /// or four axles.
    fn read(text: &str, files: &BTreeMap<&str, &str>) -> Option<Self> {
        let two = || VehicleSpec::from_json(text, files).map(Self::Two);
        let model = || ModelVehicleSpec::from_json(text, files).map(Self::Model);
        let multi = || MultiAxleSpec::from_json(text, files).map(Self::Multi);
        let simple = || SimpleAxlesSpec::from_json(text, files).map(Self::Simple);
        let walking = || WalkingBeamSpec::from_json(text, files).map(Self::Walking);
        let torsion = || TorsionTruckSpec::from_json(text, files).map(Self::Torsion);
        let shafts = || two().or_else(model).or_else(multi);
        shafts().or_else(torsion).or_else(walking).or_else(simple)
    }

    /// The suspension of every axle with its location in the chassis frame.
    fn suspensions(&self) -> Vec<(&SuspensionSpec, Vec3)> {
        fn list<B>(axles: &[AxleSpec<B>]) -> Vec<(&SuspensionSpec, Vec3)> {
            axles.iter().map(|a| (&a.suspension, a.location)).collect()
        }
        match self {
            Self::Two(s) => list(&s.axles),
            Self::Model(s) => list(&s.axles),
            Self::Multi(s) => list(&s.axles),
            Self::Torsion(s) => list(&s.vehicle.axles),
            Self::Walking(s) => list(&s.vehicle.axles),
            Self::Simple(s) => list(&s.axles),
        }
    }

    /// The balancer of the walking beams, with its place in the frame of the rear chassis.
    fn balancer(&self) -> Option<(&BalancerSpec, Vec3)> {
        match self {
            Self::Walking(s) => Some((&s.balancer, s.location)),
            _ => None,
        }
    }

    /// The anti-roll bar of every axle.
    fn bars(&self) -> Vec<Option<&AntirollBarSpec>> {
        fn list<B>(axles: &[AxleSpec<B>]) -> Vec<Option<&AntirollBarSpec>> {
            axles.iter().map(|a| a.bar.as_ref().map(|b| &b.0)).collect()
        }
        match self {
            Self::Two(s) => list(&s.axles),
            Self::Model(s) => list(&s.axles),
            Self::Multi(s) => list(&s.axles),
            Self::Torsion(s) => list(&s.vehicle.axles),
            Self::Walking(s) => list(&s.vehicle.axles),
            Self::Simple(s) => list(&s.axles),
        }
    }

    /// The steering mechanisms with their mounts in the chassis frame.
    fn steering(&self) -> Vec<(&SteeringSpec, Frame)> {
        match self {
            Self::Two(s) => vec![(&s.steering, s.mount)],
            Self::Model(s) => vec![(&s.steering, s.mount)],
            Self::Multi(MultiAxleSpec { steering, .. })
            | Self::Torsion(TorsionTruckSpec {
                vehicle: MultiAxleSpec { steering, .. },
                ..
            })
            | Self::Walking(WalkingBeamSpec {
                vehicle: MultiAxleSpec { steering, .. },
                ..
            })
            | Self::Simple(SimpleAxlesSpec { steering, .. }) => {
                steering.iter().map(|(s, mount)| (s, *mount)).collect()
            }
        }
    }
}

/// The `Template` of a class description.
fn template(text: &str) -> Result<String, ModelError> {
    let json = crate::json::Value::parse(text).ok_or(ModelError::Invalid)?;
    let template = json.get("Template").and_then(|t| t.as_str());
    template.map(str::to_owned).ok_or(ModelError::Invalid)
}

/// The classes that [VehicleModel::initialize] builds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelParts {
    pub vehicle: &'static str,
    pub engine: Option<&'static str>,
    pub transmission: Option<&'static str>,
    /// The tire class of the front axle; [super::car_wrappers::rear_tire] gives that of the rear axle.
    pub tire: &'static str,
}

/// An initialized wrapper with its own system: `GetSystem`, `GetVehicle`
/// and the calls that the wrapper forwards to its vehicle.
#[derive(Clone, Debug)]
pub struct ModelVehicle {
    pub world: System,
    pub train: Train,
    pub links: Couplings,
    pub vehicle: WheeledVehicle,
}

impl ModelVehicle {
    /// `GetChassisBody`: the body ID of the chassis in [Self::world].
    pub fn chassis_body(&self) -> usize {
        self.vehicle.car.chassis.body
    }

    /// `Synchronize(time, driver_inputs, terrain)`; the terrain is the wheel
    /// terrain of [Self::world]. None, with the systems unchanged, when the
    /// vehicle refuses the inputs.
    pub fn synchronize(&mut self, driver: &DriverCommands) -> Option<()> {
        self.vehicle
            .synchronize(&mut self.world, &mut self.train, driver)
    }

    /// `Advance(step)`: one coupled step of the bodies and the shafts.
    pub fn advance(&mut self, step: f64) -> Option<()> {
        self.vehicle
            .advance(&mut self.world, &mut self.train, &mut self.links, step)
            .ok()
    }

    /// `GetRefFrame`: the chassis reference frame in the world with its
    /// velocities.
    pub fn ref_frame(&self) -> Option<MovingFrame> {
        self.vehicle.ref_frame(&self.world)
    }

    /// `LockAxleDifferential(axle, lock)`, every driven axle for None (`axle =
    /// -1`), see [WheeledVehicle::lock_axle_differential].
    pub fn lock_axle_differential(&mut self, axle: Option<usize>, lock: bool) -> Option<()> {
        self.vehicle
            .lock_axle_differential(&mut self.train, axle, lock)
    }

    /// `LockCentralDifferential(which, lock)`, every clutch for None (`which =
    /// -1`), see [WheeledVehicle::lock_central_differential].
    pub fn lock_central_differential(&mut self, which: Option<usize>, lock: bool) -> Option<()> {
        self.vehicle
            .lock_central_differential(&mut self.train, which, lock)
    }

    /// `GetVehicle().GetMass()` in kg.
    pub fn mass(&self) -> Option<f64> {
        self.vehicle.mass(&self.world)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn options_are_validated_and_classes_follow_them() {
        let names = model_names();
        assert!(names.contains(&"HMMWV_Full") && names.contains(&"HMMWV_Reduced"));
        let mut unique = names.clone();
        unique.sort_unstable();
        unique.dedup();
        assert_eq!(unique.len(), names.len(), "a model name is listed twice");
        assert!(VehicleModel::new("HMMWV").is_none());
        let mut m = VehicleModel::new("HMMWV_Full").unwrap();
        assert_eq!(*m.options(), HMMWV_DEFAULTS);
        assert_eq!(m.parts().unwrap().tire, "HMMWV_RigidTire");
        m.set_tire_type(TireKind::RigidMesh);
        let mesh = ModelError::MissingFile("hmmwv/hmmwv_tire_coarse.obj");
        assert!(matches!(m.initialize(), Err(e) if e == mesh));
        m.set_tire_type(TireKind::TMeasy);
        let before = m;
        assert!(!m.set_init_position(Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        }));
        assert!(!m.set_init_fwd_vel(f64::NAN));
        assert!(!m.set_tire_pressure(f64::INFINITY));
        assert!(!m.set_aerodynamic_drag(f64::MAX, 4., 2.));
        assert!(!m.set_init_wheel_ang_vel([0., 0., f64::NAN, 0.]));
        assert!(!m.set_tire_step_size(f64::NAN));
        assert_eq!(m, before);
        m.set_drive_type(DriveKind::Fwd);
        assert_eq!(m.parts(), Err(ModelError::NoVehicleClass));
        m.set_drive_type(DriveKind::Rwd);
        m.set_brake_type(BrakeType::Shafts);
        m.set_steering_type(SteeringKind::RackPinion);
        assert_eq!(
            m.parts().unwrap().vehicle,
            "HMMWV_VehicleFull_RWD_Shafts_RackPinion"
        );
        let reduced = VehicleModel::new("HMMWV_Reduced").unwrap();
        assert_eq!(reduced.options().steering, SteeringKind::RackPinion);
        assert_eq!(reduced.parts().unwrap().vehicle, "HMMWV_VehicleReduced");
        // Every class that a model names has a description.
        for model in models() {
            let names = model.vehicles.iter().map(|v| v.1);
            let names = names.chain(model.engines.iter().map(|e| e.1));
            let names = names.chain(model.transmissions.iter().map(|t| t.1));
            for name in names {
                assert!(super::super::json(name).is_some(), "{name}");
            }
            for &(kind, name) in model.tires {
                let mut wrapper = VehicleModel::new(model.name).unwrap();
                wrapper.set_tire_type(kind);
                // HMMWV FEA classes provide a typed description instead of JSON.
                assert!(
                    super::super::json(name).is_some() || wrapper.deformable_spec().is_some(),
                    "{name}"
                );
            }
        }
    }

    /// ChVehicle.cpp:62-66, and the recovery speed of a new ChSystem.
    #[test]
    fn a_new_system_has_the_gravity_and_solver_of_the_vehicle() {
        let mut m = VehicleModel::new("HMMWV_Full").unwrap();
        m.set_tire_type(TireKind::TMeasy);
        let world = m.initialize().unwrap().world;
        assert_eq!(world.gravity, Vec3::new(0., 0., -9.81));
        assert_eq!(world.joint_solver, Solver::ChronoBb);
        assert_eq!(world.bb_contact_settings().max_iterations, 150);
        assert_eq!(world.max_penetration_recovery_speed(), Some(0.6));
    }
}
