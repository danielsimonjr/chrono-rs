//! Typed descriptions of the Chrono::Vehicle YAML files: `ChParserVehicleYAML` and
//! `ChParserWheelRigYAML`. Both build on the multibody wrapper, so the simulation,
//! output, visualization and solver settings come from [`MbsDescription`]. The caller
//! reads files: `read` answers a name that a file mentions and `exists` answers for the
//! data files. A description builds no world.
use super::description::{string_key, MbsDescription};
use super::sph::{
    self, box_side, Domain, GeometryType, Problem, ReadOptions, SoilProperties, SphDescription,
    SphParameters, SphVisual,
};
use super::syntax::{tree, At, Context, YamlError};
use super::utils::{read_function, read_vec3, FileHandler, FunctionSpec, Res, Rows};
use crate::json::Value;
use crate::math::Vec3;

const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.;

fn missing(path: &str, what: &str) -> YamlError {
    YamlError {
        path: path.into(),
        message: format!("{what} not found"),
    }
}

/// `ChYamlFileHandler::GetFilename`: the resolved name of a data file, which must exist.
fn data_file(
    files: &FileHandler,
    reference: &str,
    a: &At,
    exists: &dyn Fn(&str) -> bool,
) -> Res<String> {
    let full = files.filename(reference, &a.string()?);
    if exists(&full) {
        Ok(full)
    } else {
        Err(a.error(format!("file '{full}' not found")))
    }
}

/// A name that is relative to the folder of the file `of`.
fn sibling(of: &str, name: &str) -> String {
    match of.rsplit_once('/') {
        Some((folder, _)) => format!("{folder}/{name}"),
        None => name.to_owned(),
    }
}

fn parent(reference: &str, of: &str) -> String {
    match of.rsplit_once('/') {
        Some((folder, _)) => format!("{reference}/{folder}"),
        None => reference.to_owned(),
    }
}

/// `ChParserVehicleYAML::VehicleType`, from the `Template` of the vehicle JSON file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VehicleKind {
    Wheeled,
    Tracked,
}

impl VehicleKind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Wheeled => "Wheeled",
            Self::Tracked => "Tracked",
        }
    }
}

/// The model file of a vehicle: JSON specification files, initial pose and chase camera.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleModel {
    pub name: String,
    pub use_degrees: bool,
    pub files: FileHandler,
    pub kind: VehicleKind,
    pub vehicle_json: String,
    pub engine_json: String,
    pub transmission_json: String,
    /// Read for wheeled vehicles only.
    pub tire_json: Option<String>,
    pub terrain_json: Option<String>,
    pub init_position: Vec3,
    /// Radians. The angle is always in degrees in the file.
    pub init_yaw: f64,
    pub chassis_point: Vec3,
    pub chase_distance: f64,
    pub chase_height: f64,
}

/// `ChParserVehicleYAML` after `LoadFile`.
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleDescription {
    /// Simulation, output, visualization and solver settings.
    pub mbs: MbsDescription,
    pub model: VehicleModel,
}

impl VehicleDescription {
    pub fn load(
        wrapper: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<Self> {
        let mut mbs = MbsDescription::default();
        let (model_name, solver_name) =
            mbs.read_wrapper("vehicle", wrapper, "VEHICLE", |_, a| {
                Ok((string_key(a, "model")?, string_key(a, "solver")?))
            })?;
        let text = read(&model_name).ok_or_else(|| missing(&model_name, "file"))?;
        let model = mbs.document(&model_name, &text, |_, a| {
            Self::read_model(a, reference, read, exists)
        })?;
        let text = read(&solver_name).ok_or_else(|| missing(&solver_name, "file"))?;
        mbs.read_solver(&solver_name, &text)?;
        Ok(Self { mbs, model })
    }

    /// `ChParserVehicleYAML::LoadModelData`.
    fn read_model(
        yaml: &At,
        reference: &str,
        read: &dyn Fn(&str) -> Option<String>,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<VehicleModel> {
        let a = yaml.must("model")?;
        let name = match a.opt("name") {
            Some(n) => n.string()?,
            None => "model".into(),
        };
        let use_degrees = match a.opt("angle_degrees") {
            Some(v) => v.bool()?,
            None => true,
        };
        let files = FileHandler::read(&a)?;
        let vehicle = a.must("vehicle_json")?;
        let engine = a.must("engine_json")?;
        let transmission = a.must("transmission_json")?;
        let vehicle_json = data_file(&files, reference, &vehicle, exists)?;
        let engine_json = data_file(&files, reference, &engine, exists)?;
        let transmission_json = data_file(&files, reference, &transmission, exists)?;
        let json = read(&vehicle_json).ok_or_else(|| missing(&vehicle_json, "file"))?;
        let kind = Self::vehicle_kind(&vehicle, &json)?;
        let tire_json = if kind == VehicleKind::Wheeled {
            Some(data_file(&files, reference, &a.must("tire_json")?, exists)?)
        } else {
            None
        };
        let terrain_json = match yaml.opt("terrain_json") {
            Some(t) => Some(data_file(&files, reference, &t, exists)?),
            None => None,
        };
        let init_position = match yaml.opt("initial_position") {
            Some(v) => read_vec3(&v)?,
            None => Vec3::ZERO,
        };
        let init_yaw = match yaml.opt("initial_yaw") {
            Some(v) => DEG_TO_RAD * v.f64()?,
            None => 0.,
        };
        let (mut chassis_point, mut chase_distance, mut chase_height) = (Vec3::ZERO, 5., 0.5);
        if let Some(c) = yaml.opt("chase_camera") {
            let point = c.must("chassis_point")?;
            let distance = c.must("chase_distance")?;
            let height = c.must("chase_height")?;
            chassis_point = read_vec3(&point)?;
            chase_distance = distance.f64()?;
            chase_height = height.f64()?;
        }
        Ok(VehicleModel {
            name,
            use_degrees,
            files,
            kind,
            vehicle_json,
            engine_json,
            transmission_json,
            tire_json,
            terrain_json,
            init_position,
            init_yaw,
            chassis_point,
            chase_distance,
            chase_height,
        })
    }

    /// `ChParserVehicleYAML::ReadVehicleType`.
    fn vehicle_kind(at: &At, json: &str) -> Res<VehicleKind> {
        let value = Value::parse_with_comments(json)
            .ok_or_else(|| at.error("the vehicle file is not JSON"))?;
        let text = |key: &str| {
            value
                .get(key)
                .and_then(Value::as_str)
                .ok_or_else(|| at.error(format!("the vehicle file has no string '{key}'")))
        };
        if text("Type")? != "Vehicle" {
            return Err(at.error("the JSON file is not of type Vehicle"));
        }
        Ok(if text("Template")? == "WheeledVehicle" {
            VehicleKind::Wheeled
        } else {
            VehicleKind::Tracked
        })
    }

    /// Flat listing of the members of the parser, `vehicle.` first, then the settings.
    pub fn rows(&self) -> Rows {
        let mut out = self.mbs.rows();
        out.0.retain(|(p, _)| is_setting(p));
        let m = &self.model;
        out.text("vehicle.name", &m.name);
        out.flag("vehicle.use_degrees", m.use_degrees);
        m.files.rows("vehicle.files", &mut out);
        out.text("vehicle.type", m.kind.name());
        out.text("vehicle.vehicle_json", &m.vehicle_json);
        out.text("vehicle.engine_json", &m.engine_json);
        out.text("vehicle.transmission_json", &m.transmission_json);
        out.text("vehicle.tire_json", m.tire_json.as_deref().unwrap_or(""));
        out.text(
            "vehicle.terrain_json",
            m.terrain_json.as_deref().unwrap_or(""),
        );
        out.vec3("vehicle.init_position", m.init_position);
        out.num("vehicle.init_yaw", m.init_yaw);
        out.vec3("vehicle.chassis_point", m.chassis_point);
        out.num("vehicle.chase_distance", m.chase_distance);
        out.num("vehicle.chase_height", m.chase_height);
        out
    }
}

/// Rows of the multibody description that belong to the wrapper and the solver.
fn is_setting(path: &str) -> bool {
    path.starts_with("sim.")
        || path.starts_with("vis_type")
        || path.starts_with("visual.")
        || path.starts_with("output.")
}

/// `vehicle::ChTire::CollisionType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TireCollision {
    SinglePoint,
    FourPoints,
    Envelope,
}

/// `vehicle::ChWheelTestRig::TerrainType` of a terrain file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TerrainType {
    Scm,
    Rigid,
    Granular,
    Crm,
}

impl TerrainType {
    fn name(self) -> &'static str {
        match self {
            Self::Scm => "SCM",
            Self::Rigid => "RIGID",
            Self::Granular => "GRANULAR",
            Self::Crm => "CRM",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatchSize {
    pub length: f64,
    pub width: f64,
    pub depth: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidTerrain {
    pub friction: f32,
    pub restitution: f32,
    pub young_modulus: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScmTerrain {
    pub bekker_kphi: f64,
    pub bekker_kc: f64,
    pub bekker_n: f64,
    pub mohr_cohesion: f64,
    pub mohr_friction: f64,
    pub janosi_shear: f64,
    pub grid_spacing: f64,
    pub visualize_mesh: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GranularTerrain {
    pub radius: f64,
    pub density: f64,
    pub friction: f64,
    pub cohesion: f64,
    pub young_modulus: f64,
}

/// `ChWheelTestRig::TerrainParamsCRM` as `LoadTerrainSPH` fills it from an SPH simulation file.
#[derive(Clone, Debug, PartialEq)]
pub struct CrmPatch {
    pub sph: SphParameters,
    pub soil: SoilProperties,
    /// Step of the SPH solver (s).
    pub step: f64,
    /// [`box_side`] bits of the walls; `BoxSide::ALL` without the top for a file without walls.
    pub sides: i32,
    /// Hydrostatic initial pressure, zero at the surface of the patch.
    pub depth_based_pressure: bool,
    /// The settings of the VSG plugin.
    pub visual: SphVisual,
    /// What the parser prints for the keys of the SPH file that a rig does not use.
    pub notes: Vec<&'static str>,
}

/// `BoxSide::ALL & ~BoxSide::Z_POS`, the default walls of a CRM patch.
const CRM_SIDES: i32 = 0xffff & !box_side::Z_POS;

/// Reading options of a wheel rig file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RigOptions {
    /// Whether a CRM terrain is read, as by the C++ built with `CHRONO_CRM`. Without it an SPH terrain file is an error.
    pub crm: bool,
    /// [`ReadOptions::compiled_quirks`] of the SPH files of a CRM terrain.
    pub compiled_quirks: bool,
}

impl Default for RigOptions {
    fn default() -> Self {
        Self {
            crm: true,
            compiled_quirks: false,
        }
    }
}

/// `vehicle::ChWheelTestRig::Mode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigMode {
    Suspend,
    Drop,
    Test,
}

impl RigMode {
    fn name(self) -> &'static str {
        match self {
            Self::Suspend => "SUSPEND",
            Self::Drop => "DROP",
            Self::Test => "TEST",
        }
    }
}

/// A function of the test: `ReadFunction`, or `ReadAngleFunction` when `scaled` (the
/// original multiplies it by the degrees-to-radians constant).
#[derive(Clone, Debug, PartialEq)]
pub struct RigFunction {
    pub function: FunctionSpec,
    pub scaled: bool,
}

impl RigFunction {
    fn rows(&self, path: &str, out: &mut Rows) {
        self.function.rows(path, out);
        out.num(
            &format!("{path}.scale"),
            if self.scaled { DEG_TO_RAD } else { 1. },
        );
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SteeringInput {
    None,
    Angle,
    Actuator,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Steering {
    pub input: SteeringInput,
    pub function: Option<RigFunction>,
    pub feedback: bool,
    pub time_constant: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActiveDomain {
    None,
    Auto,
    Box,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlotOutput {
    Window,
    Png,
    Pdf,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Figure {
    pub x: String,
    pub y: Vec<String>,
    pub title: String,
    pub y_range: Option<[f64; 2]>,
}

/// The test scenario of a rig (`LoadTestData`).
#[derive(Clone, Debug, PartialEq)]
pub struct RigTest {
    pub degrees: bool,
    pub mode: RigMode,
    pub drop_speed: f64,
    pub time_delay: f64,
    pub settling_time: f64,
    pub long_speed: Option<RigFunction>,
    pub ang_speed: Option<RigFunction>,
    pub slip_angle: Option<RigFunction>,
    pub steering: Steering,
    /// Constant longitudinal slip: value and base speed.
    pub long_slip: Option<(f64, f64)>,
}

/// `ChParserWheelRigYAML` after `LoadFile`.
#[derive(Clone, Debug, PartialEq)]
pub struct WheelRigDescription {
    pub mbs: MbsDescription,
    pub name: String,
    pub files: FileHandler,
    pub custom: bool,
    pub assembly: String,
    /// The parameters of a custom assembly, passed on unchanged: leaf paths and text.
    pub parameters: Vec<(String, String)>,
    pub wheel_json: String,
    pub tire_json: String,
    pub suspension_json: Option<String>,
    pub collision_type: Option<TireCollision>,
    pub normal_load: f64,
    /// Radians.
    pub camber_angle: f64,
    pub terrain: TerrainType,
    pub patch: PatchSize,
    pub rigid: RigidTerrain,
    pub scm: ScmTerrain,
    pub granular: GranularTerrain,
    /// Present for [`TerrainType::Crm`].
    pub crm: Option<Box<CrmPatch>>,
    pub test: RigTest,
    pub active_domain: ActiveDomain,
    pub active_domain_size: Vec3,
    /// Negative when the step of the multibody solver applies.
    pub rig_step: f64,
    pub stop_at_patch_end: bool,
    pub camera_offset: Vec3,
    pub camera_target_offset: Vec3,
    pub plot_output: PlotOutput,
    pub plot_measuring_only: bool,
    pub figures: Vec<Figure>,
}

fn flatten(a: &At, prefix: &str, out: &mut Vec<(String, String)>, depth: usize) -> Res<()> {
    if depth > 8 {
        return Err(a.error("the parameters are nested too deeply"));
    }
    for (key, child) in a.entries() {
        let path = format!("{prefix}{key}");
        if child.is_scalar() {
            out.push((path, child.string()?));
        } else {
            flatten(&child, &format!("{path}."), out, depth + 1)?;
        }
    }
    Ok(())
}

impl WheelRigDescription {
    fn defaults() -> Self {
        Self {
            mbs: MbsDescription::default(),
            name: "model".into(),
            files: FileHandler::default(),
            custom: false,
            assembly: String::new(),
            parameters: Vec::new(),
            wheel_json: String::new(),
            tire_json: String::new(),
            suspension_json: None,
            collision_type: None,
            normal_load: 1000.,
            camber_angle: 0.,
            terrain: TerrainType::Rigid,
            patch: PatchSize {
                length: 0.,
                width: 0.,
                depth: 0.,
            },
            rigid: RigidTerrain {
                friction: 0.8,
                restitution: 0.,
                young_modulus: 2e7,
            },
            scm: ScmTerrain {
                bekker_kphi: 2e6,
                bekker_kc: 0.,
                bekker_n: 1.1,
                mohr_cohesion: 50.,
                mohr_friction: 20.,
                janosi_shear: 0.01,
                grid_spacing: 0.125,
                visualize_mesh: true,
            },
            granular: GranularTerrain {
                radius: 0.02,
                density: 2000.,
                friction: 0.9,
                cohesion: 0.,
                young_modulus: 1e7,
            },
            crm: None,
            test: RigTest {
                degrees: true,
                mode: RigMode::Test,
                drop_speed: 0.1,
                time_delay: 0.,
                settling_time: -1.,
                long_speed: None,
                ang_speed: None,
                slip_angle: None,
                steering: Steering {
                    input: SteeringInput::None,
                    function: None,
                    feedback: false,
                    time_constant: 0.05,
                },
                long_slip: None,
            },
            active_domain: ActiveDomain::None,
            active_domain_size: Vec3::ZERO,
            rig_step: -1.,
            stop_at_patch_end: false,
            camera_offset: Vec3::new(2., 2.5, 1.),
            camera_target_offset: Vec3::new(0., 0.25, -0.25),
            plot_output: PlotOutput::Png,
            plot_measuring_only: true,
            figures: Vec::new(),
        }
    }

    /// `ChParserWheelRigYAML::LoadFile`. `read` answers the names of the rig and terrain
    /// files and of the solver file, relative to the folder of the wrapper.
    pub fn load(
        wrapper: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<Self> {
        Self::load_with(wrapper, read, reference, exists, RigOptions::default())
    }

    /// [`WheelRigDescription::load`] with options. The model and solver files of a CRM terrain are named relative to the
    /// SPH simulation file.
    pub fn load_with(
        wrapper: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
        options: RigOptions,
    ) -> Res<Self> {
        let mut d = Self::defaults();
        let mut mbs = MbsDescription::default();
        let mut test_normal_load = None;
        let (rig_name, terrain_name) =
            mbs.read_wrapper("wheel rig", wrapper, "WHEEL_RIG", |mbs, a| {
                let sim = a.must("simulation")?;
                if let Some(v) = sim.opt("time_step") {
                    d.rig_step = v.f64()?;
                }
                if let Some(v) = sim.opt("stop_at_patch_end") {
                    d.stop_at_patch_end = v.bool()?;
                }
                if let Some(c) = a.opt("visualization").and_then(|v| v.opt("camera")) {
                    if let Some(v) = c.opt("offset") {
                        d.camera_offset = read_vec3(&v)?;
                    }
                    if let Some(v) = c.opt("target_offset") {
                        d.camera_target_offset = read_vec3(&v)?;
                    }
                }
                // The test rig assumes a vertical Z axis.
                let g = mbs.sim.gravity;
                if g.x.abs() > 1e-12 || g.y.abs() > 1e-12 || g.z > 0. {
                    return Err(
                        a.error("the gravitational acceleration must be of the form [0, 0, -g]")
                    );
                }
                let rig = string_key(a, "rig")?;
                let terrain = string_key(a, "terrain")?;
                test_normal_load = d.read_test(&a.must("test")?)?;
                if let Some(c) = a.opt("coupling") {
                    d.read_coupling(&c)?;
                }
                if let Some(p) = a.opt("plots") {
                    d.read_plots(&p)?;
                }
                Ok((rig, terrain))
            })?;
        let rig = read(&rig_name).ok_or_else(|| missing(&rig_name, "file"))?;
        d.read_rig(&mut mbs, &rig_name, &rig, reference, read, exists)?;
        let terrain = read(&terrain_name).ok_or_else(|| missing(&terrain_name, "file"))?;
        // The keys of an SPH simulation file are checked by its own reader.
        let is_sph = tree(&terrain)
            .and_then(|root| {
                let ctx = Context::new();
                let kind = At::root(&root, &terrain_name, &ctx).opt("type")?;
                kind.upper().ok()
            })
            .is_some_and(|kind| kind == "SPH");
        if is_sph {
            let (ignored, notes) = d.read_crm(&terrain_name, &terrain, read, options)?;
            mbs.ignored.extend(ignored);
            mbs.notes.extend(notes);
        } else {
            mbs.document(&terrain_name, &terrain, |_, a| d.read_terrain(a))?;
        }
        // The normal load of the test overrides the one of the rig model file.
        if let Some(load) = test_normal_load {
            d.normal_load = load;
        }
        d.mbs = mbs;
        Ok(d)
    }

    /// `LoadRigFile`.
    fn read_rig(
        &mut self,
        mbs: &mut MbsDescription,
        rig_name: &str,
        text: &str,
        reference: &str,
        read: &dyn Fn(&str) -> Option<String>,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<()> {
        mbs.document(rig_name, text, |m, a| {
            let model = a.must("model")?;
            if let Some(n) = model.opt("name") {
                self.name = n.string()?;
            }
            let use_degrees = match model.opt("angle_degrees") {
                Some(v) => v.bool()?,
                None => true,
            };
            self.files = FileHandler::read(&model)?;
            let folder = parent(reference, rig_name);
            if let Some(t) = model.opt("type") {
                match t.upper()?.as_str() {
                    "CUSTOM" => self.custom = true,
                    "VEHICLE" => {}
                    _ => return Err(t.error("unknown rig model type")),
                }
            }
            if self.custom {
                self.assembly = model.must("assembly")?.string()?;
                if let Some(p) = model.opt("parameters") {
                    flatten(&p, "", &mut self.parameters, 0)?;
                }
            } else {
                let wheel = model.must("wheel_json")?;
                let tire = model.must("tire_json")?;
                self.wheel_json = data_file(&self.files, &folder, &wheel, exists)?;
                self.tire_json = data_file(&self.files, &folder, &tire, exists)?;
                if let Some(s) = model.opt("suspension_json") {
                    self.suspension_json = Some(data_file(&self.files, &folder, &s, exists)?);
                }
                if let Some(c) = model.opt("tire").and_then(|t| t.opt("collision_type")) {
                    self.collision_type = Some(match c.upper()?.as_str() {
                        "SINGLE_POINT" => TireCollision::SinglePoint,
                        "FOUR_POINTS" => TireCollision::FourPoints,
                        "ENVELOPE" => TireCollision::Envelope,
                        _ => return Err(c.error("unknown tire collision type")),
                    });
                }
            }
            if let Some(r) = a.opt("rig") {
                if let Some(v) = r.opt("normal_load") {
                    self.normal_load = v.f64()?;
                }
                if let Some(v) = r.opt("camber_angle") {
                    self.camber_angle = v.f64()? * if use_degrees { DEG_TO_RAD } else { 1. };
                }
            }
            let solver = sibling(rig_name, &a.must("solver")?.string()?);
            let solver_text = read(&solver).ok_or_else(|| missing(&solver, "file"))?;
            m.read_solver(&solver, &solver_text)
        })
    }

    /// `LoadTerrainSPH`: a CRM terrain from an SPH simulation file with its model and solver files. The fluid domain gives
    /// the size of the patch. Returns the ignored keys and the notes of the SPH reader.
    fn read_crm(
        &mut self,
        name: &str,
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        options: RigOptions,
    ) -> Res<(Vec<String>, Vec<String>)> {
        let error = |message: &str| YamlError {
            path: name.into(),
            message: message.into(),
        };
        if !options.crm {
            return Err(error("CRM terrain not supported"));
        }
        let read = |file: &str| read(&sph::sibling(name, file));
        let quirks = ReadOptions {
            compiled_quirks: options.compiled_quirks,
        };
        let d = SphDescription::load(name, text, &read, quirks)?;
        if d.physics_problem != Problem::Crm {
            return Err(error("Invalid CRM terrain specification: the SPH model of a wheel test rig terrain must use CRM physics"));
        }
        let domain = match d.fluid_domain {
            Some(Domain::Box(b))
                if d.geometry_type == GeometryType::Cartesian && d.wave_tank.is_none() =>
            {
                b
            }
            _ => return Err(error("Invalid CRM terrain specification: the SPH model of a wheel test rig terrain must specify a CARTESIAN box fluid domain (no wave tank)")),
        };
        let size = domain.dimensions;
        if ![size.x, size.y, size.z]
            .iter()
            .all(|v| *v > 0. && v.is_finite())
        {
            return Err(error("the size of the CRM patch is not positive"));
        }
        self.terrain = TerrainType::Crm;
        self.patch = PatchSize {
            length: size.x,
            width: size.y,
            depth: size.z,
        };
        let notes = [
            (
                domain.origin != Vec3::ZERO,
                "the fluid domain 'box_origin' is ignored; the test rig places the terrain patch.",
            ),
            (
                d.container.is_some(),
                "the SPH 'container' is ignored for a wheel test rig terrain.",
            ),
            (
                d.computational_domain.is_some(),
                "the SPH 'computational_domain' is ignored for a wheel test rig terrain.",
            ),
            (
                d.initial_velocity.is_some(),
                "the SPH 'initial_velocity' is ignored for a wheel test rig terrain.",
            ),
        ];
        self.crm = Some(Box::new(CrmPatch {
            sph: d.sph,
            soil: d.soil_props,
            step: d.time_step,
            sides: match domain.wall_code {
                0 => CRM_SIDES,
                code => code,
            },
            depth_based_pressure: d.depth_based_pressure,
            visual: d.sph_visual,
            notes: notes
                .into_iter()
                .filter_map(|(on, n)| on.then_some(n))
                .collect(),
        }));
        Ok((d.ignored, d.notes))
    }

    /// `LoadTerrainFile` for a terrain that is not an SPH simulation.
    fn read_terrain(&mut self, a: &At) -> Res<()> {
        let kind = a.must("type")?;
        let name = kind.upper()?;
        self.terrain = match name.as_str() {
            "RIGID" => TerrainType::Rigid,
            "SCM" => TerrainType::Scm,
            "GRANULAR" => TerrainType::Granular,
            "CRM" => {
                return Err(kind.error(
                    "Invalid CRM terrain specification: CRM terrain must be specified through an SPH simulation file (type: SPH)",
                ))
            }
            _ => return Err(kind.error("unknown terrain type")),
        };
        let patch = a.must("patch")?;
        let length = patch.must("length")?;
        let width = patch.must("width")?;
        self.patch.length = length.f64()?;
        self.patch.width = width.f64()?;
        if let Some(v) = patch.opt("depth") {
            self.patch.depth = v.f64()?;
        }
        match self.terrain {
            TerrainType::Rigid => {
                if let Some(r) = a.opt("rigid") {
                    if let Some(v) = r.opt("friction") {
                        self.rigid.friction = v.f32()?;
                    }
                    if let Some(v) = r.opt("restitution") {
                        self.rigid.restitution = v.f32()?;
                    }
                    if let Some(v) = r.opt("Young_modulus") {
                        self.rigid.young_modulus = v.f32()?;
                    }
                }
            }
            TerrainType::Scm => {
                if let Some(s) = a.opt("scm") {
                    let p = &mut self.scm;
                    for (key, slot) in [
                        ("Bekker_Kphi", &mut p.bekker_kphi),
                        ("Bekker_Kc", &mut p.bekker_kc),
                        ("Bekker_n", &mut p.bekker_n),
                        ("Mohr_cohesion", &mut p.mohr_cohesion),
                        ("Mohr_friction", &mut p.mohr_friction),
                        ("Janosi_shear", &mut p.janosi_shear),
                        ("grid_spacing", &mut p.grid_spacing),
                    ] {
                        if let Some(v) = s.opt(key) {
                            *slot = v.f64()?;
                        }
                    }
                    if let Some(v) = s.opt("visualize_mesh") {
                        p.visualize_mesh = v.bool()?;
                    }
                }
            }
            TerrainType::Granular => {
                if let Some(g) = a.opt("granular") {
                    let p = &mut self.granular;
                    for (key, slot) in [
                        ("radius", &mut p.radius),
                        ("density", &mut p.density),
                        ("friction", &mut p.friction),
                        ("cohesion", &mut p.cohesion),
                        ("Young_modulus", &mut p.young_modulus),
                    ] {
                        if let Some(v) = g.opt(key) {
                            *slot = v.f64()?;
                        }
                    }
                }
            }
            TerrainType::Crm => {}
        }
        Ok(())
    }

    /// `LoadTestData`. Returns the normal load of the test, which overrides the rig's.
    fn read_test(&mut self, a: &At) -> Res<Option<f64>> {
        let t = &mut self.test;
        if let Some(v) = a.opt("angle_degrees") {
            t.degrees = v.bool()?;
        }
        let mode = a.must("mode")?;
        t.mode = match mode.upper()?.as_str() {
            "SUSPEND" => RigMode::Suspend,
            "DROP" => RigMode::Drop,
            "TEST" => RigMode::Test,
            _ => return Err(mode.error("unknown test rig mode")),
        };
        for (key, slot) in [
            ("drop_speed", &mut t.drop_speed),
            ("time_delay", &mut t.time_delay),
            ("settling_time", &mut t.settling_time),
        ] {
            if let Some(v) = a.opt(key) {
                *slot = v.f64()?;
            }
        }
        let normal_load = a.opt("normal_load").map(|v| v.f64()).transpose()?;
        let degrees = t.degrees;
        let read = |key: &str, scaled: bool| -> Res<Option<RigFunction>> {
            a.opt(key)
                .map(|v| {
                    Ok(RigFunction {
                        function: read_function(&v, degrees)?,
                        scaled: scaled && degrees,
                    })
                })
                .transpose()
        };
        t.long_speed = read("longitudinal_speed", false)?;
        t.ang_speed = read("angular_speed", false)?;
        t.slip_angle = read("slip_angle", true)?;
        if let Some(s) = a.opt("steering") {
            let input = s.must("input")?;
            let function = s.must("function")?;
            let (kind, scaled) = match input.upper()?.as_str() {
                "ANGLE" => (SteeringInput::Angle, true),
                "ACTUATOR" => (SteeringInput::Actuator, false),
                _ => return Err(input.error("unknown steering input")),
            };
            t.steering.input = kind;
            t.steering.function = Some(RigFunction {
                function: read_function(&function, degrees)?,
                scaled: scaled && degrees,
            });
            if let Some(f) = s.opt("feedback") {
                if let Some(v) = f.opt("enabled") {
                    t.steering.feedback = v.bool()?;
                }
                if let Some(v) = f.opt("time_constant") {
                    t.steering.time_constant = v.f64()?;
                }
            }
        }
        if let Some(s) = a.opt("longitudinal_slip") {
            let value = s.must("value")?.f64()?;
            let base = match s.opt("base_speed") {
                Some(v) => v.f64()?,
                None => 1.,
            };
            t.long_slip = Some((value, base));
        }
        Ok(normal_load)
    }

    /// `LoadCouplingData`.
    fn read_coupling(&mut self, a: &At) -> Res<()> {
        if let Some(d) = a.opt("crm").and_then(|c| c.opt("active_domain")) {
            let kind = d.must("type")?;
            match kind.upper()?.as_str() {
                "AUTO" => self.active_domain = ActiveDomain::Auto,
                "BOX" => {
                    self.active_domain = ActiveDomain::Box;
                    self.active_domain_size = read_vec3(&d.must("size")?)?;
                }
                _ => self.active_domain = ActiveDomain::None,
            }
        }
        Ok(())
    }

    /// `LoadPlotData`.
    fn read_plots(&mut self, a: &At) -> Res<()> {
        if let Some(o) = a.opt("output") {
            self.plot_output = match o.upper()?.as_str() {
                "WINDOW" => PlotOutput::Window,
                "PNG" => PlotOutput::Png,
                "PDF" => PlotOutput::Pdf,
                _ => return Err(o.error("unknown plot output")),
            };
        }
        if let Some(v) = a.opt("measuring_only") {
            self.plot_measuring_only = v.bool()?;
        }
        let Some(figures) = a.opt("figures") else {
            return Ok(());
        };
        for f in figures.items()? {
            let mut figure = Figure {
                x: String::new(),
                y: Vec::new(),
                title: String::new(),
                y_range: None,
            };
            if f.is_scalar() {
                figure.y.push(f.string()?);
            } else {
                let y = f.must("y")?;
                if y.is_seq() {
                    for item in y.items()? {
                        figure.y.push(item.string()?);
                    }
                } else {
                    figure.y.push(y.string()?);
                }
                if let Some(v) = f.opt("x") {
                    figure.x = v.string()?;
                }
                if let Some(v) = f.opt("title") {
                    figure.title = v.string()?;
                }
                if let Some(r) = f.opt("y_range") {
                    if !r.is_seq() || r.len() != 2 {
                        return Err(r.error("expected a sequence of 2 numbers"));
                    }
                    let n = |i| r.at(i).ok_or_else(|| r.error("missing item"))?.f64();
                    figure.y_range = Some([n(0)?, n(1)?]);
                }
            }
            self.figures.push(figure);
        }
        Ok(())
    }

    /// Flat listing of the members of the parser, `rig.` first, then the settings.
    pub fn rows(&self) -> Rows {
        let mut out = self.mbs.rows();
        out.0.retain(|(p, _)| is_setting(p));
        out.text("rig.name", &self.name);
        self.files.rows("rig.files", &mut out);
        out.flag("rig.custom", self.custom);
        out.text("rig.assembly", &self.assembly);
        out.num("rig.parameters.n", self.parameters.len() as f64);
        for (key, value) in &self.parameters {
            out.text(&format!("rig.parameters.{key}"), value);
        }
        out.text("rig.wheel_json", &self.wheel_json);
        out.text("rig.tire_json", &self.tire_json);
        out.text(
            "rig.suspension_json",
            self.suspension_json.as_deref().unwrap_or(""),
        );
        out.flag("rig.set_collision_type", self.collision_type.is_some());
        out.num(
            "rig.collision_type",
            self.collision_type.map_or(0, |c| c as usize) as f64,
        );
        out.num("rig.normal_load", self.normal_load);
        out.num("rig.camber_angle", self.camber_angle);
        out.text("rig.terrain", self.terrain.name());
        out.num("rig.patch.length", self.patch.length);
        out.num("rig.patch.width", self.patch.width);
        out.num("rig.patch.depth", self.patch.depth);
        let r = &self.rigid;
        out.num("rig.rigid.friction", f64::from(r.friction));
        out.num("rig.rigid.restitution", f64::from(r.restitution));
        out.num("rig.rigid.young_modulus", f64::from(r.young_modulus));
        let s = &self.scm;
        for (key, v) in [
            ("bekker_kphi", s.bekker_kphi),
            ("bekker_kc", s.bekker_kc),
            ("bekker_n", s.bekker_n),
            ("mohr_cohesion", s.mohr_cohesion),
            ("mohr_friction", s.mohr_friction),
            ("janosi_shear", s.janosi_shear),
            ("grid_spacing", s.grid_spacing),
        ] {
            out.num(&format!("rig.scm.{key}"), v);
        }
        out.flag("rig.scm.visualize_mesh", s.visualize_mesh);
        let g = &self.granular;
        for (key, v) in [
            ("radius", g.radius),
            ("density", g.density),
            ("friction", g.friction),
            ("cohesion", g.cohesion),
            ("young_modulus", g.young_modulus),
        ] {
            out.num(&format!("rig.granular.{key}"), v);
        }
        if let Some(c) = &self.crm {
            c.sph.rows("rig.crm.sph", &mut out);
            c.soil.rows("rig.crm.soil", &mut out);
            out.num("rig.crm.step", c.step);
            out.num("rig.crm.sides", f64::from(c.sides));
            out.flag("rig.crm.depth_based_pressure", c.depth_based_pressure);
            c.visual.rows("rig.crm.sph_visual", &mut out);
            for (i, note) in c.notes.iter().enumerate() {
                out.text(&format!("rig.crm.note.{i}"), note);
            }
        }
        let t = &self.test;
        out.flag("rig.test.degrees", t.degrees);
        out.text("rig.test.mode", t.mode.name());
        out.num("rig.test.drop_speed", t.drop_speed);
        out.num("rig.test.time_delay", t.time_delay);
        out.num("rig.test.settling_time", t.settling_time);
        for (key, f) in [
            ("long_speed", &t.long_speed),
            ("ang_speed", &t.ang_speed),
            ("slip_angle", &t.slip_angle),
        ] {
            let path = format!("rig.test.{key}");
            out.flag(&format!("{path}.present"), f.is_some());
            if let Some(f) = f {
                f.rows(&path, &mut out);
            }
        }
        out.text(
            "rig.test.steering.input",
            match t.steering.input {
                SteeringInput::None => "NONE",
                SteeringInput::Angle => "ANGLE",
                SteeringInput::Actuator => "ACTUATOR",
            },
        );
        out.flag("rig.test.steering.present", t.steering.function.is_some());
        if let Some(f) = &t.steering.function {
            f.rows("rig.test.steering.function", &mut out);
        }
        out.flag("rig.test.steering.feedback", t.steering.feedback);
        out.num("rig.test.steering.time_constant", t.steering.time_constant);
        out.flag("rig.test.long_slip.present", t.long_slip.is_some());
        let (value, base) = t.long_slip.unwrap_or((0., 1.));
        out.num("rig.test.long_slip.value", value);
        out.num("rig.test.long_slip.base_speed", base);
        out.text(
            "rig.active_domain",
            match self.active_domain {
                ActiveDomain::None => "NONE",
                ActiveDomain::Auto => "AUTO",
                ActiveDomain::Box => "BOX",
            },
        );
        out.vec3("rig.active_domain_size", self.active_domain_size);
        out.num("rig.step", self.rig_step);
        out.flag("rig.stop_at_patch_end", self.stop_at_patch_end);
        out.vec3("rig.camera_offset", self.camera_offset);
        out.vec3("rig.camera_target_offset", self.camera_target_offset);
        out.text(
            "rig.plots.output",
            match self.plot_output {
                PlotOutput::Window => "WINDOW",
                PlotOutput::Png => "PNG",
                PlotOutput::Pdf => "PDF",
            },
        );
        out.flag("rig.plots.measuring_only", self.plot_measuring_only);
        out.num("rig.plots.n", self.figures.len() as f64);
        for (i, f) in self.figures.iter().enumerate() {
            let p = format!("rig.plots.{i}");
            out.text(&format!("{p}.x"), &f.x);
            out.text(&format!("{p}.title"), &f.title);
            out.flag(&format!("{p}.set_range"), f.y_range.is_some());
            let [lo, hi] = f.y_range.unwrap_or([0., 0.]);
            out.num(&format!("{p}.y_min"), lo);
            out.num(&format!("{p}.y_max"), hi);
            out.num(&format!("{p}.y.n"), f.y.len() as f64);
            for (j, name) in f.y.iter().enumerate() {
                out.text(&format!("{p}.y.{j}"), name);
            }
        }
        out
    }
}
