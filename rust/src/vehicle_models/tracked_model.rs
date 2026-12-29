//! The tracked wrapper classes of chrono_models/vehicle, `m113::M113` and
//! `marder::Marder`: one type, [TrackedModel], that takes the name of the
//! model and holds the options of the C++ setters (`SetTrackShoeType`,
//! `SetDrivelineType`, `SetBrakeType`, `SetEngineType`, `SetInitPosition`,
//! ...) with the defaults of the C++ constructors. [TrackedModel::parts]
//! names the classes that `Initialize` builds for the options, and
//! [TrackedModel::initialize] builds the vehicle as `Initialize` does, in a new
//! [System] configured as `ChVehicle` configures its own, or in a given one
//! ([TrackedModel::initialize_in], the constructor that takes a `ChSystem`):
//! the chassis at the initial pose with the initial forward speed, and both
//! track assemblies ([TrackAssembly::install]) at the offsets of the vehicle
//! description, with or without their shoes (`CreateTrack`). The driveline,
//! the brakes and the powertrain are the descriptions of the classes that the
//! options select ([TrackedModel::parts], [TrackedVehicle::powertrain]).
//!
//! As in C++, an engine or transmission type that a model does not provide
//! leaves the vehicle without powertrain, and `EngineModelType::SIMPLE` takes
//! the one-gear `AutomaticTransmissionSimple` whatever the transmission type.
//! The Marder wrapper has no setters for the shoe type, the driveline and the
//! M113 options: [TrackedModel] refuses them for it.
//!
//! The M113 and Marder track assemblies take a `BrakeType` and ignore it:
//! every M113 assembly builds `M113_BrakeSimple` and the Marder assembly
//! `Marder_BrakeShafts` ([super::tracked_json]). By default the brake follows
//! `SetBrakeType`, as the wrappers document it; with
//! [TrackedModel::set_compiled_quirks] the brake of the compiled classes.
//!
//! `SetCollisionSystemType` chooses a collision back-end and has no
//! counterpart: the caller gives the contacts of the vehicle
//! ([System::set_custom_contacts]). What the port does not build,
//! [TrackedModel::initialize] refuses with [TrackedModelError] and leaves the
//! system unchanged: the ANCF band track
//! (`TrackShoeType::BAND_ANCF`), whose bodies and belts
//! [TrackedModel::vehicle_parts] and [TrackedModel::ancf_belt] give without
//! a system that steps them, and two double-pin connectors without track
//! bushings, which `ChTrackShoeDoublePin` asserts. `Synchronize` and `Advance`
//! are those of [TrackedDrive](super::tracked_sync::TrackedDrive). Units are SI.
use super::{
    tracked::{part_visuals, ModelShape},
    tracked_json,
    wrapper::{ChassisCollision, EngineKind, TransmissionKind},
    BrakeType,
};
pub use crate::driveline::track::{AncfElementType, MAX_ANCF_ELEMENTS};
use crate::{
    chassis::Chassis,
    collision::{CollisionModel, ModelDefaults, ShapeGeometry},
    coupled::Couplings,
    driveline::track::{
        set_body_material, AncfBelt, AncfContact, BandWeb, ChainKind, DoublePinTopology,
        TrackAssembly, TrackAssemblyDescription, TrackDriveline, TrackMaterials, TrackShoe,
        TrackedVehicleDescription, TrackedVehicleParts, VisualSelection, VisualShape,
        VEHICLE_BB_ITERATIONS,
    },
    joints::Solver,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::{
        contact_material::{ContactMaterialData, ContactMethod},
        BbContactSettings, Nsc, Smc, System,
    },
    shaft::{checkpoint::Train, Shaft},
    surface::HullPoints,
    utils::body_geometry::{BodyGeometry, BoxShape, ConvexHullsShape},
};

/// `TrackShoeType` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackShoeType {
    SinglePin,
    DoublePin,
    BandBushing,
    BandAncf,
}

/// `DrivelineTypeTV` of ChSubsysDefs.h.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrivelineTypeTv {
    /// Braked differential steering (`TrackDrivelineBDS`).
    Bds,
    /// The kinematic `SimpleTrackDriveline`.
    Simple,
}

/// The options of a tracked wrapper, with the defaults of its C++
/// constructor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackedOptions {
    /// `SetContactMethod`.
    pub contact_method: ContactMethod,
    /// `SetChassisFixed`.
    pub chassis_fixed: bool,
    /// `SetChassisCollisionType`.
    pub chassis_collision: ChassisCollision,
    /// `SetBrakeType`.
    pub brake: BrakeType,
    /// `SetTrackShoeType` (M113).
    pub shoe: TrackShoeType,
    /// `SetDoublePinTrackShoeType` (M113).
    pub topology: DoublePinTopology,
    /// `SetANCFTrackShoeElementType` (M113).
    pub ancf_element: AncfElementType,
    /// `SetANCFTrackShoeNumElements`: elements along the length and across
    /// the width of a web (M113).
    pub ancf_elements: [usize; 2],
    /// `SetANCFTrackShoeCurvatureConstraints` (M113).
    pub ancf_curvature: bool,
    /// `SetDrivelineType` (M113).
    pub driveline: DrivelineTypeTv,
    /// `SetEngineType`.
    pub engine: EngineKind,
    /// `SetTransmissionType`.
    pub transmission: TransmissionKind,
    /// `SetTrackBushings` (M113).
    pub track_bushings: bool,
    /// `SetSuspensionBushings` (M113).
    pub suspension_bushings: bool,
    /// `SetTrackStiffness`: the bending RSDA between shoes (M113).
    pub track_rsda: bool,
    /// `SetInitPosition`: the chassis reference frame in the world.
    pub init_position: Frame,
    /// `SetInitFwdVel` in m/s.
    pub init_fwd_vel: f64,
    /// `SetGyrationMode` of the driveline (M113).
    pub gyration: bool,
    /// `SetAerodynamicDrag`: drag coefficient, frontal area in m² and air
    /// density in kg/m³, or None.
    pub aerodynamic_drag: Option<[f64; 3]>,
    /// `CreateTrack`.
    pub create_track: bool,
}

/// The defaults of `M113()` and `Marder()`.
pub const TRACKED_DEFAULTS: TrackedOptions = TrackedOptions {
    contact_method: ContactMethod::Nsc,
    chassis_fixed: false,
    chassis_collision: ChassisCollision::None,
    brake: BrakeType::Simple,
    shoe: TrackShoeType::SinglePin,
    topology: DoublePinTopology::OneConnector,
    ancf_element: AncfElementType::Ancf4,
    ancf_elements: [3, 4],
    ancf_curvature: false,
    driveline: DrivelineTypeTv::Simple,
    engine: EngineKind::Shafts,
    transmission: TransmissionKind::AutomaticShafts,
    track_bushings: false,
    suspension_bushings: false,
    track_rsda: false,
    init_position: Frame {
        position: Vec3::new(0., 0., 1.),
        rotation: Quat::IDENTITY,
    },
    init_fwd_vel: 0.,
    gyration: false,
    aerodynamic_drag: None,
    create_track: true,
};

/// The classes of a tracked model family.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackedClasses {
    /// The wrapper class, `"M113"` or `"Marder"`.
    pub name: &'static str,
    /// The class prefix of the parts, `"M113"` or `"Marder"`.
    prefix: &'static str,
    /// The vehicle class and its description for each shoe type.
    vehicles: &'static [(TrackShoeType, &'static str)],
    /// The model has the M113 setters (shoe type, driveline, bushings, ...).
    m113_setters: bool,
}

const M113: TrackedClasses = TrackedClasses {
    name: "M113",
    prefix: "M113",
    vehicles: &[
        (TrackShoeType::SinglePin, "M113_Vehicle_SinglePin"),
        (TrackShoeType::DoublePin, "M113_Vehicle_DoublePin"),
        (TrackShoeType::BandBushing, "M113_Vehicle_BandBushing"),
        (TrackShoeType::BandAncf, "M113_Vehicle_BandANCF"),
    ],
    m113_setters: true,
};

const MARDER: TrackedClasses = TrackedClasses {
    name: "Marder",
    prefix: "Marder",
    vehicles: &[(TrackShoeType::SinglePin, "Marder_Vehicle")],
    m113_setters: false,
};

/// The names that [TrackedModel::new] takes.
pub fn tracked_model_names() -> [&'static str; 2] {
    [M113.name, MARDER.name]
}

/// Why [TrackedModel::initialize] refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackedModelError {
    /// The port does not build this option (see the module documentation).
    Unsupported(&'static str),
    /// A description or a part was refused by its reader or installer.
    Invalid,
}

/// Largest text of [TrackedModel::set_chassis_hulls] in bytes.
pub const MAX_HULLS_TEXT: usize = 1 << 18;

/// A tracked wrapper class and its options, before `Initialize`.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackedModel {
    classes: &'static TrackedClasses,
    options: TrackedOptions,
    compiled_quirks: bool,
    hulls: Option<ConvexHullsShape>,
}

/// The classes that [TrackedModel::initialize] builds.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TrackedParts {
    /// The vehicle class, e.g. `"M113_Vehicle_DoublePin"`.
    pub vehicle: &'static str,
    /// The track assembly descriptions of the table that hold the shoes,
    /// left then right.
    pub assemblies: [&'static str; 2],
    /// The shoe description.
    pub shoe: &'static str,
    /// The brake class of both assemblies.
    pub brake: &'static str,
    /// The driveline class.
    pub driveline: &'static str,
    /// The engine and transmission classes, None where the model provides
    /// none for the type (the vehicle then has no powertrain).
    pub engine: Option<&'static str>,
    pub transmission: Option<&'static str>,
}

impl TrackedModel {
    /// The wrapper `name` (`"M113"` or `"Marder"`) with the defaults of its
    /// constructor, or None.
    pub fn new(name: &str) -> Option<Self> {
        let classes = [&M113, &MARDER].into_iter().find(|c| c.name == name)?;
        Some(Self {
            classes,
            options: TRACKED_DEFAULTS,
            compiled_quirks: false,
            hulls: None,
        })
    }

    /// The name of the wrapper class.
    pub fn name(&self) -> &'static str {
        self.classes.name
    }

    /// The options as set.
    pub fn options(&self) -> &TrackedOptions {
        &self.options
    }

    /// Build the brake of the compiled assembly classes in place of the brake
    /// of `SetBrakeType` (see the module documentation).
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// The switch of [Self::set_compiled_quirks].
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    // Apply an M113 option: false, with the options unchanged, for the Marder.
    fn m113(&mut self, set: impl FnOnce(&mut TrackedOptions)) -> bool {
        if self.classes.m113_setters {
            set(&mut self.options);
        }
        self.classes.m113_setters
    }

    /// `SetContactMethod`: the kind of system that [TrackedModel::initialize]
    /// makes, `ChSystemNSC` or `ChSystemSMC`. [TrackedModel::initialize_in]
    /// takes the method of its system.
    pub fn set_contact_method(&mut self, method: ContactMethod) {
        self.options.contact_method = method;
    }

    /// `SetChassisFixed`.
    pub fn set_chassis_fixed(&mut self, fixed: bool) {
        self.options.chassis_fixed = fixed;
    }

    /// `SetChassisCollisionType`: the shapes of
    /// [TrackedModel::chassis_collision_model]. `Hulls` needs
    /// [TrackedModel::set_chassis_hulls].
    pub fn set_chassis_collision_type(&mut self, collision: ChassisCollision) {
        self.options.chassis_collision = collision;
    }

    /// The text of the Wavefront file with the convex hulls of the chassis,
    /// which the compiled class reads itself: `M113/meshes/Chassis_Hulls.obj`
    /// or `Marder/Hull.obj` of the vehicle data. False, with the model
    /// unchanged, for more than [MAX_HULLS_TEXT] bytes, an invalid file or one
    /// without faces.
    pub fn set_chassis_hulls(&mut self, obj: &str) -> bool {
        let hulls = (obj.len() <= MAX_HULLS_TEXT)
            .then(|| ConvexHullsShape::from_wavefront(obj, 0))
            .flatten()
            .filter(|h| !h.hulls.is_empty());
        let ok = hulls.is_some();
        if ok {
            self.hulls = hulls;
        }
        ok
    }

    /// The collision model that `Initialize` gives the chassis body in a system
    /// of `method`, in the chassis reference frame: two boxes (`PRIMITIVES`) or
    /// the convex hulls of the file (`HULLS`) with the default
    /// `ChContactMaterialData`, in the chassis family 0, which does not collide
    /// with the idlers, the track wheels and the rollers
    /// (`ChTrackedVehicle::Initialize`). `None` for `NONE` and for `MESH`, which
    /// the chassis classes ignore. `Invalid` for hulls without their file.
    pub fn chassis_collision_model(
        &self,
        method: ContactMethod,
    ) -> Result<Option<CollisionModel>, TrackedModelError> {
        /// `VehicleCollisionFamily`: idlers, track wheels and rollers.
        const EXCLUDED: [i32; 3] = [3, 4, 5];
        let invalid = TrackedModelError::Invalid;
        let mut geometry = BodyGeometry {
            materials: vec![ContactMaterialData::default()],
            ..BodyGeometry::default()
        };
        match self.options.chassis_collision {
            ChassisCollision::None | ChassisCollision::Mesh => return Ok(None),
            ChassisCollision::Hulls => geometry.coll_hulls.push(self.hulls.clone().ok_or(invalid)?),
            ChassisCollision::Primitives => {
                let class = match self.classes.m113_setters {
                    true => "M113_Chassis",
                    false => "Marder_Chassis",
                };
                let shapes = part_visuals(class, VisualizationType::Primitives).ok_or(invalid)?;
                for shape in shapes.iter().flatten() {
                    if let ModelShape::Primitive {
                        shape: VisualShape::Box { frame, size },
                        ..
                    } = shape
                    {
                        let (p, q) = (frame.position, frame.rotation);
                        geometry.coll_boxes.push(BoxShape::new(p, q, *size, 0));
                    }
                }
            }
        }
        let mut model = ModelDefaults::for_system(method).model();
        geometry
            .create_collision_shapes(&mut model, Frame::IDENTITY, 0, method)
            .ok_or(invalid)?;
        for family in EXCLUDED {
            if !model.disallow_collisions_with(family) {
                return Err(invalid);
            }
        }
        Ok(Some(model))
    }

    /// The contact materials of the parts of `side` (0 left, 1 right), with
    /// the values of a smooth-contact system.
    pub fn contact_materials(&self, side: usize) -> Option<TrackMaterials> {
        let name = self.parts().ok()?.assemblies.get(side).copied()?;
        let text = tracked_json(name, self.options.brake, self.compiled_quirks)?;
        TrackAssemblyDescription::from_json(&text)?.contact_materials(super::json)
    }

    /// `SetBrakeType`.
    pub fn set_brake_type(&mut self, brake: BrakeType) {
        self.options.brake = brake;
    }

    /// `SetTrackShoeType` of the M113; false for the Marder.
    pub fn set_track_shoe_type(&mut self, shoe: TrackShoeType) -> bool {
        self.m113(|o| o.shoe = shoe)
    }

    /// `SetDoublePinTrackShoeType` of the M113; false for the Marder.
    pub fn set_double_pin_track_shoe_type(&mut self, topology: DoublePinTopology) -> bool {
        self.m113(|o| o.topology = topology)
    }

    /// `SetANCFTrackShoeElementType` of the M113; false for the Marder.
    pub fn set_ancf_element_type(&mut self, element: AncfElementType) -> bool {
        self.m113(|o| o.ancf_element = element)
    }

    /// `SetANCFTrackShoeNumElements` of the M113: elements along the length
    /// and across the width of a web, each 1 to [MAX_ANCF_ELEMENTS]; false,
    /// with the options unchanged, for other counts and for the Marder.
    pub fn set_ancf_num_elements(&mut self, length: usize, width: usize) -> bool {
        let valid = |n: usize| (1..=MAX_ANCF_ELEMENTS).contains(&n);
        valid(length) && valid(width) && self.m113(|o| o.ancf_elements = [length, width])
    }

    /// `SetANCFTrackShoeCurvatureConstraints` of the M113; false for the Marder.
    pub fn set_ancf_curvature_constraints(&mut self, constrain: bool) -> bool {
        self.m113(|o| o.ancf_curvature = constrain)
    }

    /// `SetDrivelineType` of the M113; false for the Marder.
    pub fn set_driveline_type(&mut self, driveline: DrivelineTypeTv) -> bool {
        self.m113(|o| o.driveline = driveline)
    }

    /// `SetEngineType`.
    pub fn set_engine_type(&mut self, engine: EngineKind) {
        self.options.engine = engine;
    }

    /// `SetTransmissionType`.
    pub fn set_transmission_type(&mut self, transmission: TransmissionKind) {
        self.options.transmission = transmission;
    }

    /// `SetTrackBushings` of the M113; false for the Marder.
    pub fn set_track_bushings(&mut self, on: bool) -> bool {
        self.m113(|o| o.track_bushings = on)
    }

    /// `SetSuspensionBushings` of the M113; false for the Marder.
    pub fn set_suspension_bushings(&mut self, on: bool) -> bool {
        self.m113(|o| o.suspension_bushings = on)
    }

    /// `SetTrackStiffness` of the M113; false for the Marder.
    pub fn set_track_stiffness(&mut self, on: bool) -> bool {
        self.m113(|o| o.track_rsda = on)
    }

    /// `SetGyrationMode` of the M113; false for the Marder.
    pub fn set_gyration_mode(&mut self, on: bool) -> bool {
        self.m113(|o| o.gyration = on)
    }

    /// `SetInitPosition`: false, with the options unchanged, for a frame that
    /// is not finite or a rotation that is not a unit quaternion.
    pub fn set_init_position(&mut self, frame: Frame) -> bool {
        let valid = frame.position.is_finite()
            && frame.rotation.is_finite()
            && (frame.rotation.norm() - 1.).abs() <= 1e-10;
        if valid {
            self.options.init_position = frame;
        }
        valid
    }

    /// `SetInitFwdVel` in m/s: false for a speed that is not finite.
    pub fn set_init_fwd_vel(&mut self, speed: f64) -> bool {
        if speed.is_finite() {
            self.options.init_fwd_vel = speed;
        }
        speed.is_finite()
    }

    /// `SetAerodynamicDrag`: false, with the options unchanged, for values
    /// whose product `½ cd area air_density` is not finite.
    pub fn set_aerodynamic_drag(&mut self, cd: f64, area: f64, air_density: f64) -> bool {
        let valid = [cd, area, air_density].iter().all(|x| x.is_finite())
            && (0.5 * cd * area * air_density).is_finite();
        if valid {
            self.options.aerodynamic_drag = Some([cd, area, air_density]);
        }
        valid
    }

    /// `CreateTrack`.
    pub fn create_track(&mut self, on: bool) {
        self.options.create_track = on;
    }

    /// The classes that `Initialize` builds with these options.
    pub fn parts(&self) -> Result<TrackedParts, TrackedModelError> {
        let o = &self.options;
        let c = self.classes;
        let shoe_type = if c.m113_setters {
            o.shoe
        } else {
            TrackShoeType::SinglePin
        };
        let vehicle = c
            .vehicles
            .iter()
            .find(|(k, _)| *k == shoe_type)
            .map(|v| v.1)
            .ok_or(TrackedModelError::Invalid)?;
        let two =
            shoe_type == TrackShoeType::DoublePin && o.topology == DoublePinTopology::TwoConnectors;
        let (assemblies, shoe) = match (c.m113_setters, shoe_type, two) {
            (false, _, _) => (
                [
                    "Marder_TrackAssemblySinglePinLeft",
                    "Marder_TrackAssemblySinglePinRight",
                ],
                "Marder_TrackShoeSinglePin",
            ),
            (true, TrackShoeType::SinglePin, _) => (
                [
                    "M113_TrackAssemblySinglePinLeft",
                    "M113_TrackAssemblySinglePinRight",
                ],
                "M113_TrackShoeSinglePin",
            ),
            (true, TrackShoeType::DoublePin, false) => (
                [
                    "M113_TrackAssemblyDoublePinLeft",
                    "M113_TrackAssemblyDoublePinRight",
                ],
                "M113_TrackShoeDoublePin",
            ),
            (true, TrackShoeType::DoublePin, true) => (
                [
                    "M113_TrackAssemblyDoublePinTwoConnectorsBushingsRSDALeft",
                    "M113_TrackAssemblyDoublePinTwoConnectorsBushingsRSDARight",
                ],
                "M113_TrackShoeDoublePinTwoConnectors",
            ),
            (true, TrackShoeType::BandAncf, _) => (
                [
                    "M113_TrackAssemblyBandANCFLeft",
                    "M113_TrackAssemblyBandANCFRight",
                ],
                "M113_TrackShoeBandANCF",
            ),
            (true, TrackShoeType::BandBushing, _) => (
                [
                    "M113_TrackAssemblyBandBushingLeft",
                    "M113_TrackAssemblyBandBushingRight",
                ],
                "M113_TrackShoeBandBushing",
            ),
        };
        // The brake that the assembly description names for the options.
        let assembly = tracked_json(assemblies[0], o.brake, self.compiled_quirks)
            .and_then(|t| TrackAssemblyDescription::from_json(&t))
            .ok_or(TrackedModelError::Invalid)?;
        let brake = super::classes()
            .into_iter()
            .map(|(_, class)| class)
            .find(|class| *class == assembly.brake)
            .ok_or(TrackedModelError::Invalid)?;
        let driveline = match (c.m113_setters, o.driveline) {
            (false, _) => "Marder_SimpleDriveline",
            (true, DrivelineTypeTv::Simple) => "M113_SimpleDriveline",
            (true, DrivelineTypeTv::Bds) => "M113_DrivelineBDS",
        };
        let class = |kind: &str| -> &'static str {
            match (c.prefix, kind) {
                ("M113", "EngineShafts") => "M113_EngineShafts",
                ("M113", "EngineSimpleMap") => "M113_EngineSimpleMap",
                ("M113", "EngineSimple") => "M113_EngineSimple",
                ("M113", "AutomaticTransmissionShafts") => "M113_AutomaticTransmissionShafts",
                ("M113", "AutomaticTransmissionSimpleMap") => "M113_AutomaticTransmissionSimpleMap",
                ("M113", _) => "M113_AutomaticTransmissionSimple",
                (_, "EngineShafts") => "Marder_EngineShafts",
                (_, "EngineSimpleMap") => "Marder_EngineSimpleMap",
                (_, "EngineSimple") => "Marder_EngineSimple",
                (_, "AutomaticTransmissionShafts") => "Marder_AutomaticTransmissionShafts",
                (_, "AutomaticTransmissionSimpleMap") => "Marder_AutomaticTransmissionSimpleMap",
                _ => "Marder_AutomaticTransmissionSimple",
            }
        };
        let engine = Some(class(match o.engine {
            EngineKind::Shafts => "EngineShafts",
            EngineKind::SimpleMap => "EngineSimpleMap",
            EngineKind::Simple => "EngineSimple",
        }));
        let transmission = match (o.engine, o.transmission) {
            (EngineKind::Simple, _) => Some(class("AutomaticTransmissionSimple")),
            (_, TransmissionKind::AutomaticShafts) => Some(class("AutomaticTransmissionShafts")),
            (_, TransmissionKind::AutomaticSimpleMap) => {
                Some(class("AutomaticTransmissionSimpleMap"))
            }
            _ => None,
        };
        // ChVehicle::InitializePowertrain is called only with both.
        let (engine, transmission) = match transmission {
            Some(t) => (engine, Some(t)),
            None => (None, None),
        };
        Ok(TrackedParts {
            vehicle,
            assemblies,
            shoe,
            brake,
            driveline,
            engine,
            transmission,
        })
    }

    /// The vehicle parts that `Initialize` builds: the vehicle description of
    /// the shoe type, with the brake, the driveline and the track bushings and
    /// bending RSDA of the options, and the elements of `SetANCFTrackShoe*` in
    /// the webs of an ANCF band track.
    pub fn vehicle_parts(&self) -> Result<TrackedVehicleParts, TrackedModelError> {
        let o = &self.options;
        let p = self.parts()?;
        let read = super::json;
        let invalid = TrackedModelError::Invalid;
        let mut description =
            TrackedVehicleDescription::from_json(&read(p.vehicle).ok_or(invalid)?)
                .ok_or(invalid)?;
        description.tracks = p.assemblies.map(str::to_owned);
        description.driveline = p.driveline.to_owned();
        let band = matches!(o.shoe, TrackShoeType::BandBushing | TrackShoeType::BandAncf);
        let segmented = self.classes.m113_setters && !band;
        let two = p.shoe == "M113_TrackShoeDoublePinTwoConnectors";
        if two && !(o.track_bushings && segmented) {
            return Err(TrackedModelError::Unsupported(
                "two double-pin connectors without track bushings",
            ));
        }
        let mut tracks = Vec::new();
        for name in p.assemblies {
            let text = tracked_json(name, o.brake, self.compiled_quirks).ok_or(invalid)?;
            let mut d = TrackAssemblyDescription::from_json(&text).ok_or(invalid)?;
            // The descriptions with bushings and RSDA hold their data; each
            // option keeps or drops its part.
            let variant = match o.shoe {
                TrackShoeType::DoublePin => {
                    name.replace("DoublePin", "DoublePinTwoConnectorsBushingsRSDA")
                }
                _ => name.replace("SinglePin", "SinglePinBushingsRSDA"),
            };
            let variant = if two { name.to_owned() } else { variant };
            let with = if segmented {
                read(&variant).and_then(|t| TrackAssemblyDescription::from_json(&t))
            } else {
                None
            };
            d.shoes.bushing = match (&with, o.track_bushings && segmented) {
                (Some(w), true) => Some(w.shoes.bushing.ok_or(invalid)?),
                (None, true) => return Err(invalid),
                _ => None,
            };
            d.shoes.rsda = match (&with, o.track_rsda && segmented) {
                (Some(w), true) => Some(w.shoes.rsda.ok_or(invalid)?),
                (None, true) => return Err(invalid),
                _ => None,
            };
            let mut track = d.load(read).ok_or(invalid)?;
            if let TrackShoe::Band(shoe) = &mut track.shoe {
                if let BandWeb::Ancf(web) = &mut shoe.web {
                    web.element = o.ancf_element;
                    web.elements = o.ancf_elements;
                    web.constrain_curvature = o.ancf_curvature;
                }
            }
            if o.suspension_bushings && self.classes.m113_setters {
                let data = super::tracked::arm_bushing_data("M113_Suspension_Left", true)
                    .flatten()
                    .ok_or(invalid)?;
                for s in &mut track.suspensions {
                    s.suspension.arm_bushing = Some(data);
                }
            }
            tracks.push(track);
        }
        let [left, right]: [_; 2] = tracks.try_into().map_err(|_| invalid)?;
        let chassis =
            crate::chassis::ChassisSpec::from_json(&read(&description.chassis).ok_or(invalid)?)
                .ok_or(invalid)?;
        let driveline =
            TrackDriveline::from_json(&read(p.driveline).ok_or(invalid)?).ok_or(invalid)?;
        Ok(TrackedVehicleParts {
            description,
            chassis,
            tracks: [left, right],
            driveline,
        })
    }

    /// The belt of `side` (0 left, 1 right) that `Initialize` builds for
    /// `TrackShoeType::BAND_ANCF` (`ChTrackAssemblyBandANCF::Initialize` of
    /// `M113_Vehicle_BandANCF`) with the elements of the `SetANCFTrackShoe*`
    /// options, around the wheels of the vehicle at the initial position. As in
    /// C++, only an SMC system gives the belt a contact surface, the triangles
    /// of its shells. [TrackedVehicleParts::bodies] of
    /// [TrackedModel::vehicle_parts] places the other bodies. `Invalid` for
    /// another side or shoe type, without tracks (`CreateTrack`) and for a mesh
    /// that [AncfBelt::assemble] refuses.
    pub fn ancf_belt(&self, side: usize) -> Result<AncfBelt, TrackedModelError> {
        let o = &self.options;
        let invalid = TrackedModelError::Invalid;
        if o.shoe != TrackShoeType::BandAncf || !o.create_track {
            return Err(invalid);
        }
        let vehicle = self.vehicle_parts()?;
        let track = vehicle.tracks.get(side).ok_or(invalid)?;
        let location = vehicle.origin(side).ok_or(invalid)?;
        let (frame, quirks) = (o.init_position, self.compiled_quirks);
        AncfBelt::assemble(track, frame, location, self.ancf_contact(), quirks).ok_or(invalid)
    }

    /// The contact surface of [TrackedModel::ancf_belt].
    pub fn ancf_contact(&self) -> AncfContact {
        match self.options.contact_method {
            ContactMethod::Smc => AncfContact::TriangleMesh,
            ContactMethod::Nsc => AncfContact::None,
        }
    }

    /// `Initialize` of a wrapper constructed without a system: a new [System]
    /// with gravity -9.81 m/s² along Z, the contact method of the options (NSC
    /// contact with full position correction or the SMC defaults), the Barzilai-Borwein solver with 150 iterations and a
    /// contact recovery speed of 0.6 m/s, as `ChVehicle` sets them.
    pub fn initialize(&self) -> Result<TrackedVehicle, TrackedModelError> {
        let mut world = System::new(Vec3::new(0., 0., -9.81));
        match self.options.contact_method {
            ContactMethod::Nsc => world.set_nsc(Some(Nsc {
                recovery: 1.,
                ..Nsc::default()
            })),
            ContactMethod::Smc => world.set_smc(Some(Smc::default())),
        };
        world.joint_solver = Solver::ChronoBb;
        let settings = BbContactSettings {
            max_iterations: VEHICLE_BB_ITERATIONS,
            record_violation: false,
        };
        if !world.set_bb_contact_settings(settings)
            || !world.set_max_penetration_recovery_speed(Some(0.6))
        {
            return Err(TrackedModelError::Invalid);
        }
        let mut train = Train::default();
        let mut links = Couplings::default();
        let installed = self.initialize_in(&mut world, &mut train, &mut links)?;
        Ok(TrackedVehicle {
            world,
            train,
            links,
            installed,
        })
    }

    /// `Initialize` of a wrapper constructed with a system: the vehicle in
    /// `world`, its two axle shafts in `train` and their couplings in
    /// `links`, which stay unchanged when the call fails.
    pub fn initialize_in(
        &self,
        world: &mut System,
        train: &mut Train,
        links: &mut Couplings,
    ) -> Result<InstalledTracked, TrackedModelError> {
        let (parts, vehicle, placement) = self.selection(world)?;
        InstalledTracked::install(parts, vehicle, placement, (world, train, links))
    }

    /// The classes, the parts and the placement of the options for a vehicle in
    /// `world`.
    pub(super) fn selection(
        &self,
        world: &System,
    ) -> Result<(TrackedParts, TrackedVehicleParts, TrackedPlacement), TrackedModelError> {
        let o = &self.options;
        if o.shoe == TrackShoeType::BandAncf {
            return Err(TrackedModelError::Unsupported(
                "ANCF band track in a system",
            ));
        }
        let method = method_of(world);
        let chassis_collision = self.chassis_collision_model(method)?;
        let parts = self.parts()?;
        let vehicle = self.vehicle_parts()?;
        let side = |side| {
            self.contact_materials(side)
                .ok_or(TrackedModelError::Invalid)
        };
        let materials = match method {
            ContactMethod::Nsc => None,
            ContactMethod::Smc => Some([side(0)?, side(1)?]),
        };
        let placement = TrackedPlacement {
            position: o.init_position,
            speed: o.init_fwd_vel,
            chassis_fixed: o.chassis_fixed,
            create_track: o.create_track,
            chassis_collision,
            materials,
            gyration: o.gyration,
            aerodynamic_drag: o.aerodynamic_drag,
            compiled_quirks: self.compiled_quirks,
        };
        Ok((parts, vehicle, placement))
    }
}

fn method_of(world: &System) -> ContactMethod {
    match world.smc() {
        Some(_) => ContactMethod::Smc,
        None => ContactMethod::Nsc,
    }
}

impl TrackedParts {
    /// The classes of a vehicle that is built from files (`TrackedVehicle`): those
    /// of the templates of its parts. The files name no powertrain.
    pub fn of_files(vehicle: &TrackedVehicleParts) -> Self {
        let [left, right] = &vehicle.tracks;
        Self {
            vehicle: "TrackedVehicle",
            assemblies: [left, right].map(|t| t.description.chain.template_name()),
            shoe: left.shoe.template_name(),
            brake: left.brake.template_name(),
            driveline: vehicle.driveline.template_name(),
            engine: None,
            transmission: None,
        }
    }
}

/// Where and how [InstalledTracked::install] places the parts of a vehicle.
#[derive(Clone, Debug)]
pub struct TrackedPlacement {
    /// The chassis reference frame in the world (`Initialize`).
    pub position: Frame,
    /// The initial forward speed in m/s.
    pub speed: f64,
    pub chassis_fixed: bool,
    /// `CreateTrack`.
    pub create_track: bool,
    /// The collision model of the chassis body in its reference frame.
    pub chassis_collision: Option<CollisionModel>,
    /// The contact materials of the left and the right parts, which a system
    /// with smooth contacts needs.
    pub materials: Option<[TrackMaterials; 2]>,
    /// `SetGyrationMode` of the driveline.
    pub gyration: bool,
    /// Drag coefficient, frontal area in m² and air density in kg/m³.
    pub aerodynamic_drag: Option<[f64; 3]>,
    /// [TrackedModel::set_compiled_quirks].
    pub compiled_quirks: bool,
}

impl Default for TrackedPlacement {
    /// A free vehicle with tracks, at rest at the origin, without chassis
    /// collision and drag.
    fn default() -> Self {
        Self {
            position: Frame::IDENTITY,
            speed: 0.,
            chassis_fixed: false,
            create_track: true,
            chassis_collision: None,
            materials: None,
            gyration: false,
            aerodynamic_drag: None,
            compiled_quirks: false,
        }
    }
}

/// An initialized tracked vehicle in a system.
#[derive(Clone, Debug)]
pub struct InstalledTracked {
    /// The classes built.
    pub parts: TrackedParts,
    /// The parts of the vehicle.
    pub vehicle: TrackedVehicleParts,
    /// The chassis (`GetChassis`, `GetChassisBody`).
    pub chassis: Chassis,
    /// The collision model of the chassis body in its reference frame
    /// ([TrackedModel::chassis_collision_model]). As for the shoes and the
    /// wheels, the body itself has no shapes: the caller gives the contacts.
    pub chassis_collision: Option<CollisionModel>,
    /// [TrackedModel::set_compiled_quirks].
    pub compiled_quirks: bool,
    /// The left and right track assemblies.
    pub tracks: [TrackAssembly; 2],
    /// `SetGyrationMode` of the driveline.
    pub gyration: bool,
    /// The drag of `SetAerodynamicDrag`.
    pub aerodynamic_drag: Option<[f64; 3]>,
    /// The visualization types of the subsystems ([Self::visual_shapes]).
    pub visualization: TrackedVisualization,
}

/// The visualization type of each subsystem of a tracked wrapper
/// (`SetChassisVisualizationType` and its siblings); all `NONE` after
/// `Initialize`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TrackedVisualization {
    pub chassis: VisualizationType,
    pub sprocket: VisualizationType,
    pub idler: VisualizationType,
    pub suspension: VisualizationType,
    pub idler_wheel: VisualizationType,
    pub road_wheel: VisualizationType,
    pub roller: VisualizationType,
    pub track_shoe: VisualizationType,
}

impl Default for TrackedVisualization {
    fn default() -> Self {
        let none = VisualizationType::None;
        Self {
            chassis: none,
            sprocket: none,
            idler: none,
            suspension: none,
            idler_wheel: none,
            road_wheel: none,
            roller: none,
            track_shoe: none,
        }
    }
}

impl InstalledTracked {
    /// `Initialize` of the tracked vehicle of `vehicle`, whose classes are
    /// `parts`: the bodies and joints in the system, the two axle shafts and
    /// their couplings, which all stay unchanged when the call fails.
    /// ANCF belts require NSC, a direct solve, zero initial speed and up to four
    /// ANCF4 shells per web with at most two across. These meshes have no collision surface.
    pub fn install(
        parts: TrackedParts,
        vehicle: TrackedVehicleParts,
        placement: TrackedPlacement,
        systems: (&mut System, &mut Train, &mut Couplings),
    ) -> Result<Self, TrackedModelError> {
        for track in &vehicle.tracks {
            if track.description.chain != ChainKind::BandAncf {
                continue;
            }
            let TrackShoe::Band(shoe) = &track.shoe else {
                return Err(TrackedModelError::Invalid);
            };
            let web = shoe.ancf().ok_or(TrackedModelError::Invalid)?;
            if !placement.create_track
                || placement.speed != 0.
                || systems.0.nsc().is_none()
                || systems.0.joint_solver != Solver::Psor
                || web.element != AncfElementType::Ancf4
                || !matches!(web.elements, [1..=4, 1] | [1..=2, 2])
            {
                return Err(TrackedModelError::Unsupported(
                    "ANCF band tracks require ANCF4 webs with up to four elements and at most two across, zero initial speed, NSC and a direct solver",
                ));
            }
        }
        if !placement.speed.is_finite() || !placement.position.position.is_finite() {
            return Err(TrackedModelError::Invalid);
        }
        let invalid = TrackedModelError::Invalid;
        let (world, train, links) = systems;
        let method = method_of(world);
        let (mut w, mut t, mut l) = (world.clone(), train.clone(), links.clone());
        let p = placement;
        // ChChassis::Initialize: a fixed chassis keeps the velocity that it is given.
        let speed = if p.chassis_fixed { 0. } else { p.speed };
        let chassis = vehicle
            .chassis
            .install_without_contact(&mut w, p.position, speed, p.chassis_fixed)
            .ok_or(invalid)?;
        let body = w.body_mut(chassis.body).ok_or(invalid)?;
        body.velocity = p.position.rotation.rotate(p.speed * Vec3::X);
        if p.chassis_collision.is_some() {
            set_body_material(body, &ContactMaterialData::default(), method);
        }
        // TrackAssembly::install places the parts in the frame of the chassis
        // body, its centre of mass: shift the locations of the reference frame
        // by the centre of mass, whose axes are those of the reference frame.
        let com = chassis.reference;
        if com.rotation != Quat::IDENTITY {
            return Err(invalid);
        }
        let mut tracks = Vec::new();
        for (side, track) in vehicle.tracks.iter().enumerate() {
            let shaft = t.shafts.len();
            t.shafts.push(Shaft {
                inertia: track.sprocket.axle_inertia,
                ..Shaft::default()
            });
            let location = Vec3::new(0., vehicle.description.offsets[side], 0.);
            let ancf = track.description.chain == ChainKind::BandAncf;
            let mut installed = TrackAssembly::install(
                &mut w,
                track,
                chassis.body,
                com.transform_point(location),
                p.create_track && !ancf,
                shaft,
            )
            .ok_or(invalid)?;
            if ancf {
                let belt = AncfBelt::assemble(
                    track,
                    p.position,
                    location,
                    AncfContact::None,
                    p.compiled_quirks,
                )
                .ok_or(invalid)?;
                installed
                    .attach_belt(&mut w, belt, p.compiled_quirks)
                    .ok_or(invalid)?;
            }
            match method {
                ContactMethod::Nsc => installed.set_materials(&mut w, track),
                ContactMethod::Smc => {
                    let materials = &p.materials.as_ref().ok_or(invalid)?[side];
                    installed.set_smooth_materials(&mut w, materials, &track.shoe)
                }
            }
            .ok_or(invalid)?;
            l.add(installed.coupling, &w, &t).ok_or(invalid)?;
            tracks.push(installed);
        }
        let [left, right]: [_; 2] = tracks.try_into().map_err(|_| invalid)?;
        *world = w;
        *train = t;
        *links = l;
        Ok(Self {
            parts,
            vehicle,
            chassis,
            chassis_collision: p.chassis_collision,
            compiled_quirks: p.compiled_quirks,
            tracks: [left, right],
            gyration: p.gyration,
            aerodynamic_drag: p.aerodynamic_drag,
            visualization: TrackedVisualization::default(),
        })
    }

    /// `SetChassisVisualizationType`.
    pub fn set_chassis_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.chassis = vis;
    }

    /// `SetSprocketVisualizationType`.
    pub fn set_sprocket_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.sprocket = vis;
    }

    /// `SetIdlerVisualizationType`: the idler carrier and tensioner; any
    /// type but `NONE` shows the primitives, as `ChTranslationalIdler` does.
    pub fn set_idler_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.idler = vis;
    }

    /// `SetSuspensionVisualizationType`: the suspension arms; any type but
    /// `NONE` shows the primitives, as `ChTranslationalDamperSuspension` does.
    pub fn set_suspension_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.suspension = vis;
    }

    /// `SetIdlerWheelVisualizationType`.
    pub fn set_idler_wheel_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.idler_wheel = vis;
    }

    /// `SetRoadWheelVisualizationType`.
    pub fn set_road_wheel_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.road_wheel = vis;
    }

    /// `SetRollerVisualizationType` (the Marder rollers; the M113 has none).
    pub fn set_roller_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.roller = vis;
    }

    /// `SetTrackShoeVisualizationType`. `MESH` gives a shape with the file that
    /// the class names, which `data/vehicle` lacks for the double-pin shoe and
    /// the Marder shoe ([super::tracked::part_visuals]).
    pub fn set_track_shoe_visualization_type(&mut self, vis: VisualizationType) {
        self.visualization.track_shoe = vis;
    }

    /// The visualization shapes of the subsystems after their
    /// `Set*VisualizationType` calls, as `(body ID, shape)` pairs: the
    /// chassis, the sprocket gears, the track wheels and the shoes with their web
    /// segments or connectors take the shapes of [super::tracked::part_visuals]
    /// of their classes, the idler carriers and the suspension arms those of
    /// [TrackAssembly::visuals]. A shape is in the frame of its body, that of the
    /// chassis in its reference frame ([Chassis::reference_frame]). Bodies in the
    /// order of the chassis, the left track then
    /// the right: sprocket, idler carrier, idler wheel, suspension arms, road
    /// wheels, rollers, shoes. `None` when a part class has no shapes in the
    /// tables.
    ///
    /// `COLLISION` shows the collision shapes of the chassis if it has any and
    /// otherwise its mesh file, as ChBodyGeometry.h:164-168 documents. The
    /// compiled class shows no convex hull, and nothing for a chassis without
    /// collision shapes (ChBodyGeometry.cpp:164-228);
    /// [TrackedModel::set_compiled_quirks] does the same.
    pub fn visual_shapes(&self) -> Option<Vec<(usize, ModelShape)>> {
        use VisualizationType as V;
        let v = self.visualization;
        let mut out = Vec::new();
        // The class that a description key of `class` names.
        let named = |class: &str, key: &str| {
            super::rows()
                .find(|r| r.class == class && r.path == key)
                .map(|r| r.value)
        };
        let add = |out: &mut Vec<(usize, ModelShape)>, bodies: &[usize], class: &str, vis| {
            let shapes = part_visuals(class, vis)?;
            for (body, list) in bodies.iter().zip(shapes) {
                out.extend(list.into_iter().map(|shape| (*body, shape)));
            }
            Some(())
        };
        let chassis = &self.vehicle.description.chassis;
        let body = self.chassis.body;
        match (v.chassis, &self.chassis_collision) {
            (V::Collision, Some(model)) => {
                for s in model.shape_instances() {
                    let shape = match s.shape.geometry() {
                        ShapeGeometry::Box(Some(b)) => VisualShape::Box {
                            frame: s.frame,
                            size: b.lengths(),
                        },
                        ShapeGeometry::ConvexHull(_) if self.compiled_quirks => continue,
                        ShapeGeometry::ConvexHull(points) => {
                            let hull = HullPoints::new(points.clone())?.triangulate()?;
                            VisualShape::Mesh {
                                vertices: hull.mesh().vertices().to_vec(),
                                faces: hull.mesh().faces().to_vec(),
                            }
                        }
                        _ => return None,
                    };
                    let name = String::new();
                    out.push((body, ModelShape::Primitive { shape, name }));
                }
            }
            (V::Collision, None) if self.compiled_quirks => {}
            (V::Collision, None) => add(&mut out, &[body], chassis, V::Mesh)?,
            (vis, _) => add(&mut out, &[body], chassis, vis)?,
        }
        for (a, p) in self.tracks.iter().zip(&self.vehicle.tracks) {
            let d = &p.description;
            add(&mut out, &[a.sprocket], &d.sprocket.file, v.sprocket)?;
            let select = VisualSelection {
                idler: v.idler != V::None,
                suspension: v.suspension != V::None,
                ..VisualSelection::default()
            };
            let primitives = a.visuals(p, select)?.parts;
            let shapes = |body: usize| {
                primitives
                    .iter()
                    .filter(move |s| s.body == body)
                    .map(move |s| {
                        let shape = ModelShape::Primitive {
                            shape: s.shape.clone(),
                            name: String::new(),
                        };
                        (body, shape)
                    })
            };
            out.extend(shapes(a.carrier));
            let wheel = named(&d.idler.file, "Idler Wheel Input File")?;
            add(&mut out, &[a.idler_wheel], wheel, v.idler_wheel)?;
            for &arm in &a.arms {
                out.extend(shapes(arm));
            }
            for (&body, s) in a.road_wheels.iter().zip(&d.suspensions) {
                let wheel = named(&s.file, "Road Wheel Input File")?;
                add(&mut out, &[body], wheel, v.road_wheel)?;
            }
            for (&body, r) in a.rollers.iter().zip(&d.rollers) {
                add(&mut out, &[body], &r.file, v.roller)?;
            }
            if v.track_shoe != V::None {
                for (&shoe, links) in a.shoes.iter().zip(&a.connectors) {
                    let bodies: Vec<usize> =
                        std::iter::once(shoe).chain(links.iter().copied()).collect();
                    add(&mut out, &bodies, &d.shoes.file, v.track_shoe)?;
                }
            }
        }
        Some(out)
    }
}

/// An initialized wrapper with its own system: `GetSystem`, `GetVehicle`,
/// `GetChassis`, `GetChassisBody` and `GetDriveline`.
#[derive(Clone, Debug)]
pub struct TrackedVehicle {
    pub world: System,
    pub train: Train,
    pub links: Couplings,
    pub installed: InstalledTracked,
}

impl TrackedVehicle {
    /// `GetChassisBody`: the body ID of the chassis in [Self::world].
    pub fn chassis_body(&self) -> usize {
        self.installed.chassis.body
    }

    /// `GetDriveline`: the driveline description, `SimpleTrackDriveline` or
    /// `TrackDrivelineBDS`, and its gyration mode.
    pub fn driveline(&self) -> (&TrackDriveline, bool) {
        (&self.installed.vehicle.driveline, self.installed.gyration)
    }

    /// The force in N of the drag load of `SetAerodynamicDrag` at the current
    /// chassis velocity, in the axes of the chassis centre of mass; None
    /// without drag.
    pub fn drag_force(&self) -> Option<Vec3> {
        let [cd, area, rho] = self.installed.aerodynamic_drag?;
        self.installed
            .chassis
            .kinematics(&self.world)?
            .drag_force(cd, area, rho)
    }

    /// The powertrain classes, engine then transmission, or None for a vehicle
    /// without powertrain.
    pub fn powertrain(&self) -> Option<(&'static str, &'static str)> {
        self.installed
            .parts
            .engine
            .zip(self.installed.parts.transmission)
    }
}
