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
//! [ModelError] and leaves the system unchanged: chassis contact shapes
//! (`SetChassisCollisionType` other than NONE: the descriptions hold no
//! shapes), SMC contact, rigid and Fiala tires on the wheels of a vehicle
//! (the wheels of [crate::wheeled::WheeledVehicle] take TMeasy and handling
//! tires), a tire step size other than the step of the system (the port tires
//! integrate over the system step), initial wheel speeds other than zero,
//! brake locking, and powertrains other than the shaft engine and the shaft
//! automatic transmission. The templates of the classes that the options select, not the
//! options, decide the powertrain and the tire model, since a wrapper may build
//! one class for several types.
//!
//! Limits of this version that a model family meets when it adds its data:
//! four wheels (the initial wheel speeds hold four values, the tire side
//! follows the wheel order front left, front right, rear left, rear right,
//! and the Wasm handle has four wheels and four brakes), one vehicle class
//! per driveline, brake and steering choice, and no options beyond the ones
//! shared by the wrappers (no `SetRigidSteeringColumn` or `UseTierodBodies`
//! of `HMMWV_Full`). The tires apply their force one step late, as
//! `ChWheel::Synchronize` does ([System::set_tire_force_lag]).
use crate::{
    coupled::Couplings,
    joints::Solver,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    physics::{contact_material::ContactMethod, BbContactSettings, System},
    powertrain::ShaftPowertrainSpec,
    shaft::checkpoint::Train,
    vehicle_core::DriverCommands,
    wheel::{HandlingModel, Side, TMeasyModel},
    wheeled::{ModelVehicleSpec, VehicleSpec, WheeledVehicle},
};

use super::truck_vehicle::TRUCK_VEHICLES;
pub use super::{trucks::TireOperation, BrakeType};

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
    /// `SetInitPosition`: the chassis reference frame in the world.
    pub init_position: Frame,
    /// `SetInitFwdVel` in m/s.
    pub init_fwd_vel: f64,
    /// `SetInitWheelAngVel` in rad/s, front left to rear right.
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
    /// A description or a part was refused by its reader or installer.
    Invalid,
}

/// A wrapper class of chrono_models/vehicle and its options, before
/// `Initialize`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleModel {
    classes: &'static ModelClasses,
    options: ModelOptions,
    tierod_bodies: bool,
}

impl VehicleModel {
    /// The wrapper named `name` (see [model_names]) with the defaults of its
    /// constructor, or None.
    pub fn new(name: &str) -> Option<Self> {
        let classes = model_classes(name)?;
        Some(Self {
            classes,
            options: classes.defaults,
            tierod_bodies: false,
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

    /// `SetContactMethod`.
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
    /// finite.
    pub fn set_tire_step_size(&mut self, step: f64) -> bool {
        let ok = step.is_finite();
        if ok {
            self.options.tire_step_size = step;
        }
        ok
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

    /// `SetInitWheelAngVel` in rad/s; false, unchanged, for a value that is
    /// not finite.
    pub fn set_init_wheel_ang_vel(&mut self, omega: [f64; 4]) -> bool {
        let ok = omega.iter().all(|x| x.is_finite());
        if ok {
            self.options.init_wheel_ang_vel = omega;
        }
        ok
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
                .and_then(super::trucks::own_transmission)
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
    /// with gravity -9.81 m/s² along Z, NSC contact, the Barzilai-Borwein
    /// solver with 150 iterations and a contact recovery speed of 0.6 m/s, as
    /// `ChVehicle` sets them; the vehicle on a flat terrain at height 0 with
    /// friction 0.8 until the caller sets [System::wheel_terrain_mut].
    pub fn initialize(&self) -> Result<ModelVehicle, ModelError> {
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
        let mut train = Train::default();
        let mut links = Couplings::default();
        let vehicle = self.initialize_in(&mut world, &mut train, &mut links)?;
        Ok(ModelVehicle {
            world,
            train,
            links,
            vehicle,
        })
    }

    /// `Initialize` of a wrapper constructed with a system: the vehicle, its
    /// powertrain and its tires in `world`, `train` and `links`, which stay
    /// unchanged when the call fails.
    pub fn initialize_in(
        &self,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
    ) -> Result<WheeledVehicle, ModelError> {
        let o = &self.options;
        let parts = self.parts()?;
        if o.chassis_collision != ChassisCollision::None {
            return Err(ModelError::Unsupported("chassis contact shapes"));
        }
        if o.contact_method != ContactMethod::Nsc {
            return Err(ModelError::Unsupported("SMC contact"));
        }
        if o.tire_step_size > 0. {
            return Err(ModelError::Unsupported("tire step size"));
        }
        if o.init_wheel_ang_vel != [0.; 4] {
            return Err(ModelError::Unsupported("initial wheel speeds"));
        }
        if o.brake_locking {
            return Err(ModelError::Unsupported("brake locking"));
        }
        let power = match (parts.engine, parts.transmission) {
            (Some(e), Some(t)) => {
                let (e, t) = (super::json(e), super::json(t));
                let (e, t) = e.zip(t).ok_or(ModelError::Invalid)?;
                // The templates of the classes, not the options, pick the
                // powertrain: a wrapper may build one class for every type.
                let shafts = (
                    template(&e)? == "EngineShafts",
                    template(&t)?.ends_with("TransmissionShafts"),
                );
                if shafts != (true, true) {
                    return Err(ModelError::Unsupported("simple-map powertrain"));
                }
                Some(ShaftPowertrainSpec::from_json(&e, &t).ok_or(ModelError::Invalid)?)
            }
            _ => None,
        };
        let tires = [
            self.tire_model(parts.tire)?,
            self.tire_model(super::car_wrappers::rear_tire(parts.tire))?,
        ];
        // Its Initialize adds bodies that the description does not hold:
        // [super::trucks::install_duro].
        if parts.vehicle == "Duro_Vehicle" {
            return Err(ModelError::Unsupported("roll stabilizer of Duro_Vehicle"));
        }
        let text = super::json(parts.vehicle).ok_or(ModelError::Invalid)?;
        let files = super::input_files(parts.vehicle).ok_or(ModelError::Invalid)?;
        let catalog = files.iter().map(|(k, v)| (*k, v.as_str())).collect();
        // The trucks keep their refusals until a replay of the compiled wrapper
        // covers them: the wheeled vehicle installs two axles on one chassis,
        // and no truck with shaft brakes is compared with C++ yet.
        if TRUCK_VEHICLES.contains(&parts.vehicle)
            && VehicleSpec::from_json(&text, &catalog).is_none()
        {
            return Err(
                match crate::wheeled::ShaftVehicleSpec::from_json(&text, &catalog) {
                    Some(_) => ModelError::Unsupported("shaft brakes on the wheels of a vehicle"),
                    None => ModelError::Unsupported("more than two axles or a jointed chassis"),
                },
            );
        }
        let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
        let systems = (&mut w, &mut t, &mut l);
        let (frame, speed, power) = (o.init_position, o.init_fwd_vel, power.as_ref());
        let car = match VehicleSpec::from_json(&text, &catalog) {
            Some(spec) => WheeledVehicle::install(&spec, power, systems, frame, speed),
            None => ModelVehicleSpec::from_json(&text, &catalog).and_then(|spec| {
                WheeledVehicle::install_model(&spec, power, systems, frame, speed, [0.; 4], false)
            }),
        };
        let mut car = car.ok_or(ModelError::Invalid)?;
        let wheels = car.car.wheels.iter().enumerate();
        let twins = car.car.outer_wheels.iter().enumerate();
        let twins = twins.flat_map(|(axle, pair)| {
            let pair = pair.iter().flatten().enumerate();
            pair.map(move |(side, wheel)| (2 * axle + side, wheel))
        });
        for (i, &wheel) in wheels.chain(twins) {
            let side = if i % 2 == 0 { Side::Left } else { Side::Right };
            let tire = &tires[i / 2];
            let fitted = match tire {
                Tire::TMeasy(m) => w.fit_tmeasy(wheel, m.clone()),
                Tire::Handling(m) => w.fit_handling(wheel, m.clone(), side),
            };
            fitted.ok_or(ModelError::Invalid)?;
            // ChWheel::Synchronize applies the tire force of the previous
            // Advance.
            if !w.set_tire_force_lag(wheel, true) {
                return Err(ModelError::Invalid);
            }
        }
        if let Some([cd, area, rho]) = o.aerodynamic_drag {
            car.set_aerodynamic_drag(&mut w, cd, area, rho)
                .ok_or(ModelError::Invalid)?;
        }
        if o.chassis_fixed {
            w.body_mut(car.car.chassis.body)
                .ok_or(ModelError::Invalid)?
                .fixed = true;
        }
        *world = w;
        *train = t;
        *links = l;
        Ok(car)
    }

    fn tire_model(&self, class: &str) -> Result<Tire, ModelError> {
        let text = if class == "FEDA_Pac02Tire" {
            super::feda::pac02_json(self.options.tire_pressure)
        } else if self.name() == "ARTcar" {
            super::car_wrappers::ArtcarOptions::default().json(class)
        } else {
            super::json(class)
        }
        .ok_or(ModelError::Invalid)?;
        // The template of the class, not the option, picks the model: a
        // wrapper that falls back to another tire class for an option (as
        // `jeep::Cherokee` builds TMeasy tires for every non-rigid type) is
        // built as C++ builds it.
        match template(&text)?.as_str() {
            "TMeasyTire" => Ok(Tire::TMeasy(
                TMeasyModel::from_json(&text).ok_or(ModelError::Invalid)?,
            )),
            "TMsimpleTire" | "Pac89Tire" | "Pac02Tire" => {
                let tir = |file: &str| super::tir(file).map(str::to_owned);
                Ok(Tire::Handling(
                    HandlingModel::from_json_with(&text, false, tir).ok_or(ModelError::Invalid)?,
                ))
            }
            _ => Err(ModelError::Unsupported(
                "rigid, Fiala and deformable tires on a vehicle",
            )),
        }
    }
}

/// The `Template` of a class description.
fn template(text: &str) -> Result<String, ModelError> {
    let json = crate::json::Value::parse(text).ok_or(ModelError::Invalid)?;
    let template = json.get("Template").and_then(|t| t.as_str());
    template.map(str::to_owned).ok_or(ModelError::Invalid)
}

enum Tire {
    TMeasy(TMeasyModel),
    Handling(HandlingModel),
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

    /// `LockCentralDifferential(0, lock)`, see
    /// [WheeledVehicle::lock_central_differential].
    pub fn lock_central_differential(&mut self, lock: bool) -> Option<()> {
        self.vehicle
            .lock_central_differential(&mut self.train, lock)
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
        // The default rigid tire is not built on a vehicle yet.
        assert_eq!(m.parts().unwrap().tire, "HMMWV_RigidTire");
        assert!(matches!(m.initialize(), Err(ModelError::Unsupported(_))));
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
            for name in names.chain(model.tires.iter().map(|t| t.1)) {
                assert!(super::super::json(name).is_some(), "{name}");
            }
        }
    }
}
