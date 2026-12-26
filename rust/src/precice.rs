//! ChPreciceAdapter: a Chrono participant of a preCICE coupled simulation.
//!
//! The coupling library is a caller-supplied [Participant] with the calls of
//! `precice::Participant` that the C++ adapter makes. The concrete Chrono
//! participant (the virtual functions of the C++ class) is a [Solver]. The
//! [Adapter] owns the meshes, the data blocks, the time step rules, the
//! checkpoints of an implicit window and the dynamic added-mass exchange.
//! [ScriptedPartner] is an in-memory coupling partner for tests and for the
//! browser, and [Probe] is the recording participant of
//! `src/tests/rust/precice-adapter.sh`.
//!
//! Times are in seconds. Positions, data and added-mass blocks keep the
//! units the coupled solvers agree on.
use crate::functions::ScalarFunction;
use crate::math::Vec3;
use crate::mbs_yaml::syntax::{tree, At, Context};
use std::collections::BTreeMap;

mod fea;
mod hydro_load;
mod mbs;
mod mbs_yaml;
mod partner;
mod report;
mod sph;
mod sph_fluid;
mod sph_script;
mod sph_yaml;
mod tdpf;
mod tdpf_yaml;
pub use crate::chrono_io::output::{OutputFormat, OutputMode};
pub use crate::chrono_io::output_database::OutputDatabase as OutputDb;
pub use crate::mbs_yaml::utils::{FileHandler, OutputSettings, VisualSettings};
pub use crate::tdpf::added_mass::{AddedMass, AddedMassFrame};
pub use mbs::{Clock, Mbs, StepCallback};
pub use mbs_yaml::YamlFiles;
pub use partner::{OutputProbe, Probe, ProbeOptions, Script, ScriptedPartner, Trace};
pub use report::{
    reset_compiled_frame_counters, RenderFrame, MAX_MESSAGES, MAX_PATH, MAX_RENDER_BYTES,
    MAX_RENDER_FRAMES, OUTPUT_STEM,
};
pub use sph::{BodyMarkers, BodyMotion, CableMesh, NodeMotion, Sph, SphFluid};
pub use sph_fluid::SphProblem;
pub use sph_script::ScriptedFluid;
pub use tdpf::Tdpf;

/// Longest mesh, data or participant name in bytes.
pub const MAX_NAME: usize = 256;
/// Most coupling meshes, and most data blocks on one mesh.
pub const MAX_ENTRIES: usize = 64;
/// Most values in one registered mesh or one data block.
pub const MAX_VALUES: usize = 3 << 20;
/// Most FSI bodies of a dynamic added-mass exchange.
pub const MAX_BODIES: usize = 4096;

/// Receiving and sending added-mass mesh name prefixes.
const AM_READ: &str = "SolidAddedMass";
const AM_WRITE: &str = "FluidAddedMass";

fn added_mass_mesh(name: &str) -> bool {
    name.starts_with(AM_READ) || name.starts_with(AM_WRITE)
}

/// Rejections. Every rejected call leaves the adapter unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The preCICE XML is malformed or lacks `<precice-configuration>`.
    Configuration,
    /// The adapter YAML is malformed or names an unknown type.
    Yaml,
    /// The participant is not declared in the preCICE configuration.
    UnknownParticipant,
    /// A mesh the participant provides has no coupling interface.
    MissingMesh,
    /// A participant both receives and sends added mass, or writes more
    /// than one added-mass block.
    AddedMass,
    /// WINDOW_END on a participant that is not second in all its serial schemes.
    ReadTime,
    /// A frame acceleration needs [Solver::gravity] and [Solver::set_gravity].
    Gravity,
    /// A name, size, step or state outside the accepted range.
    InvalidInput,
    /// The call needs an initialized adapter, or must precede initialization.
    State,
    /// A mesh type, data type or data dimension the solver cannot exchange.
    Interface,
    /// The solver failed inside a coupling pass (a failed step or a
    /// checkpoint of another time); the adapter accepts no further pass.
    Solver,
    /// A YAML model that cannot be read or built, or one that lacks a file or
    /// a coupling body.
    Model,
}

/// CouplingMeshType: vertex semantics of a coupling mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshType {
    Generic,
    RigidBodyRefs,
    RigidBodyPoints,
    FeaMeshNodes,
    FeaMeshPoints,
}

/// CouplingDataType of a data block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataType {
    Generic,
    Positions,
    Rotations,
    Displacements,
    LinearVelocities,
    AngularVelocities,
    LinearAccelerations,
    AngularAccelerations,
    Forces,
    Torques,
}

const MESH_TYPES: [(MeshType, &str); 5] = [
    (MeshType::Generic, "GENERIC"),
    (MeshType::RigidBodyRefs, "RIGID_BODY_REFS"),
    (MeshType::RigidBodyPoints, "RIGID_BODY_POINTS"),
    (MeshType::FeaMeshNodes, "FEA_MESH_NODES"),
    (MeshType::FeaMeshPoints, "FEA_MESH_POINTS"),
];

const DATA_TYPES: [(DataType, &str); 10] = [
    (DataType::Generic, "GENERIC"),
    (DataType::Positions, "POSITIONS"),
    (DataType::Rotations, "ROTATIONS"),
    (DataType::Displacements, "DISPLACEMENTS"),
    (DataType::LinearVelocities, "LINEAR_VELOCITIES"),
    (DataType::AngularVelocities, "ANGULAR_VELOCITIES"),
    (DataType::LinearAccelerations, "LINEAR_ACCELERATIONS"),
    (DataType::AngularAccelerations, "ANGULAR_ACCELERATIONS"),
    (DataType::Forces, "FORCES"),
    (DataType::Torques, "TORQUES"),
];

impl MeshType {
    /// GetCouplingMeshTypeAsString.
    pub fn as_str(self) -> &'static str {
        MESH_TYPES[self as usize].1
    }
    /// The YAML reader: case-insensitive names of the enumerators.
    pub fn parse(name: &str) -> Option<Self> {
        let upper = name.to_ascii_uppercase();
        MESH_TYPES
            .iter()
            .find(|(_, n)| *n == upper)
            .map(|(t, _)| *t)
    }
}

impl DataType {
    /// GetCouplingDataTypeAsString.
    pub fn as_str(self) -> &'static str {
        DATA_TYPES[self as usize].1
    }
    /// The YAML reader: case-insensitive names of the enumerators.
    pub fn parse(name: &str) -> Option<Self> {
        let upper = name.to_ascii_uppercase();
        DATA_TYPES
            .iter()
            .find(|(_, n)| *n == upper)
            .map(|(t, _)| *t)
    }
}

/// CouplingReadTime: where in the window data of other participants is sampled.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ReadTime {
    /// Data valid at the window start: one window of lag (default).
    #[default]
    WindowStart,
    /// Data valid at the window end; only for the `second` participant of
    /// every serial scheme it belongs to.
    WindowEnd,
}

/// A coupling scheme of the preCICE configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Scheme {
    /// Text after `coupling-scheme:`, such as `serial-implicit` or `multi`.
    pub kind: String,
    /// The kind starts with `serial`.
    pub serial: bool,
    /// Bi-coupling roles, empty for `multi`.
    pub first: String,
    pub second: String,
    pub participants: Vec<String>,
}

/// ParseXML: meshes, participants and coupling schemes of a preCICE file.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Configuration {
    /// Mesh name to the data it uses.
    pub meshes: BTreeMap<String, Vec<String>>,
    /// Participant to mesh to the data it reads or writes there.
    pub participants: BTreeMap<String, BTreeMap<String, Vec<String>>>,
    pub schemes: Vec<Scheme>,
    /// Some mesh is an added-mass mesh.
    pub added_mass: bool,
    /// Some participant provides an added-mass mesh.
    pub dynamic_added_mass: bool,
    /// The lines ParseXML prints in verbose mode after its first line, in
    /// document order: meshes and data, participants and their provided
    /// meshes, coupling schemes and the added-mass use.
    pub summary: Vec<String>,
}

fn name(value: Option<&str>) -> Result<String, Error> {
    match value {
        Some(v) if !v.is_empty() && v.len() <= MAX_NAME => Ok(v.to_owned()),
        _ => Err(Error::Configuration),
    }
}

impl Configuration {
    /// Read a preCICE XML text. Every `name` and `mesh` attribute the C++
    /// dereferences must be present (the C++ follows a null pointer).
    pub fn parse(xml: &str) -> Result<Self, Error> {
        let root = crate::xml::parse(xml).map_err(|_| Error::Configuration)?;
        if root.name != "precice-configuration" {
            return Err(Error::Configuration);
        }
        let mut config = Self::default();
        let mut summary = vec!["  Meshes and data".to_owned()];
        for node in root.children.iter().filter(|n| n.name == "mesh") {
            let mesh = name(node.attr("name"))?;
            let mut line = format!("    mesh: '{mesh}' | data: ");
            let data = config.meshes.entry(mesh.clone()).or_default();
            for d in node.children.iter().filter(|n| n.name == "use-data") {
                let d = name(d.attr("name"))?;
                line += &format!("'{d}' ");
                data.push(d);
            }
            summary.push(line);
            config.added_mass |= added_mass_mesh(&mesh);
        }
        summary.push("  Participants".to_owned());
        for node in root.children.iter().filter(|n| n.name == "participant") {
            let participant = name(node.attr("name"))?;
            let mut line = format!("    participant: '{participant}' | provides meshes: ");
            for m in node.children.iter().filter(|n| n.name == "provide-mesh") {
                let mesh = name(m.attr("name"))?;
                line += &format!("'{mesh}' ");
                config.dynamic_added_mass |= config.added_mass && added_mass_mesh(&mesh);
            }
            summary.push(line);
            let mut provided = BTreeMap::<String, Vec<String>>::new();
            for d in node
                .children
                .iter()
                .filter(|n| n.name == "write-data" || n.name == "read-data")
            {
                let data = name(d.attr("name"))?;
                provided
                    .entry(name(d.attr("mesh"))?)
                    .or_default()
                    .push(data);
            }
            config.participants.insert(participant, provided);
        }
        for node in &root.children {
            let Some(kind) = node.name.strip_prefix("coupling-scheme:") else {
                continue;
            };
            let mut scheme = Scheme {
                kind: kind.to_owned(),
                serial: kind.starts_with("serial"),
                first: String::new(),
                second: String::new(),
                participants: Vec::new(),
            };
            if let Some(p) = node.children.iter().find(|n| n.name == "participants") {
                if let (Some(first), Some(second)) = (p.attr("first"), p.attr("second")) {
                    scheme.first = first.to_owned();
                    scheme.second = second.to_owned();
                    scheme.participants = vec![first.to_owned(), second.to_owned()];
                }
            }
            for p in node.children.iter().filter(|n| n.name == "participant") {
                if let Some(n) = p.attr("name") {
                    scheme.participants.push(n.to_owned());
                }
            }
            config.schemes.push(scheme);
        }
        summary.push("  Coupling schemes".to_owned());
        if config.schemes.is_empty() {
            summary.push("    none declared".to_owned());
        }
        for scheme in &config.schemes {
            let mut line = format!("    {} | ", scheme.kind);
            if scheme.first.is_empty() {
                line += "participants: ";
                for p in &scheme.participants {
                    line += &format!("'{p}' ");
                }
            } else {
                line += &format!("first: '{}' | second: '{}'", scheme.first, scheme.second);
            }
            summary.push(line);
        }
        summary.push(match (config.added_mass, config.dynamic_added_mass) {
            (false, _) => "  Use added mass: NO".to_owned(),
            (true, true) => "  Use added mass: YES (dynamic)".to_owned(),
            (true, false) => "  Use added mass: YES (static)".to_owned(),
        });
        config.summary = summary;
        Ok(config)
    }

    /// ValidateCouplingReadTime. `Ok(true)` when WINDOW_START was chosen
    /// although the participant is second in all its serial schemes, so its
    /// data lag the others by one window (the C++ prints a warning).
    pub fn validate_read_time(&self, participant: &str, read: ReadTime) -> Result<bool, Error> {
        let mut schemes = 0;
        let mut second = 0;
        for s in &self.schemes {
            if !s.participants.iter().any(|p| p == participant) {
                continue;
            }
            schemes += 1;
            if s.serial && s.second == participant {
                second += 1;
            }
        }
        let second_in_all = schemes > 0 && second == schemes;
        match read {
            ReadTime::WindowEnd if !second_in_all => Err(Error::ReadTime),
            ReadTime::WindowEnd => Ok(false),
            ReadTime::WindowStart => Ok(second_in_all),
        }
    }
}

/// The calls of `precice::Participant` that the adapter makes.
pub trait Participant {
    fn mesh_dimensions(&self, mesh: &str) -> usize;
    fn data_dimensions(&self, mesh: &str, data: &str) -> usize;
    /// Fill `ids` with one vertex ID per position of `positions`.
    fn set_mesh_vertices(&mut self, mesh: &str, positions: &[f64], ids: &mut [i32]);
    /// `requiresMeshConnectivityFor`: whether a mapping of `mesh` needs its
    /// edges.
    fn requires_mesh_connectivity(&self, _mesh: &str) -> bool {
        false
    }
    /// `setMeshEdges`: the two vertex IDs of each edge, one after the other.
    fn set_mesh_edges(&mut self, _mesh: &str, _ids: &[i32]) {}
    fn requires_initial_data(&mut self) -> bool;
    fn initialize(&mut self);
    fn max_time_step_size(&self) -> f64;
    fn is_coupling_ongoing(&self) -> bool;
    fn is_time_window_complete(&self) -> bool;
    fn requires_writing_checkpoint(&mut self) -> bool;
    fn requires_reading_checkpoint(&mut self) -> bool;
    fn advance(&mut self, dt: f64);
    fn write_data(&mut self, mesh: &str, data: &str, ids: &[i32], values: &[f64]);
    fn read_data(
        &mut self,
        mesh: &str,
        data: &str,
        ids: &[i32],
        relative_time: f64,
        values: &mut [f64],
    );
    fn finalize(&mut self);
}

/// A 6 x 6 added-mass block of one FSI body, row-major.
pub type Block = [[f64; 6]; 6];

/// The participant-specific virtual functions of ChPreciceAdapter.
pub trait Solver<P: Participant> {
    /// InitializeParticipant: register the coupling meshes.
    fn initialize(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error>;
    /// OnReadData: consume the read blocks.
    fn on_read_data(&mut self, adapter: &Adapter<P>);
    /// OnWriteData: fill the write blocks with [Adapter::set_data_block].
    fn on_write_data(&mut self, adapter: &mut Adapter<P>) -> Result<(), Error>;
    /// OnReadCheckpoint: restore the state saved at `time`. An error ends
    /// the run, as an exception thrown here ends the C++ RunSimulation.
    fn on_read_checkpoint(&mut self, time: f64) -> Result<(), Error>;
    /// OnWriteCheckpoint. An error ends the run.
    fn on_write_checkpoint(&mut self, time: f64) -> Result<(), Error>;
    /// GetSolverTimeStep; the adapter takes the smaller of this and `max`.
    fn time_step(&self, max: f64) -> f64 {
        max
    }
    /// AdvanceParticipant from `time` by `dt`. An error ends the run.
    fn advance(&mut self, time: f64, dt: f64) -> Result<(), Error>;
    /// FinalizeParticipant.
    fn finalize(&mut self) {}
    /// Whether [Solver::gravity] and [Solver::set_gravity] are implemented.
    fn supports_gravity(&self) -> bool {
        false
    }
    /// GetSolverGravity (m/s²), needed only with a frame acceleration.
    fn gravity(&mut self) -> Vec3 {
        Vec3::ZERO
    }
    /// SetSolverGravity.
    fn set_gravity(&mut self, _gravity: Vec3) {}
    /// GetNumFsiBodies of a dynamic added-mass exchange, read once at
    /// initialization.
    fn fsi_bodies(&self) -> usize {
        0
    }
    /// OnReadDataAM: increments summed over all sending participants.
    fn on_read_added_mass(&mut self, _blocks: &[Block]) {}
    /// OnWriteDataAM: `blocks` arrive zeroed.
    fn on_write_added_mass(&mut self, _blocks: &mut [Block]) {}
    /// OnWriteOutput: write the frame `frame` at `time` (s) to the output
    /// database of the adapter. An error ends the run.
    fn on_write_output(
        &mut self,
        _frame: usize,
        _time: f64,
        _db: &mut OutputDb,
    ) -> Result<(), Error> {
        Ok(())
    }
}

/// CouplingDataInfo.
#[derive(Debug, Clone, PartialEq)]
pub struct DataBlock {
    /// Referenced by this participant in the preCICE configuration.
    pub used: bool,
    pub kind: DataType,
    pub values: Vec<f64>,
}

/// CouplingMeshInfo.
#[derive(Debug, Clone, PartialEq)]
pub struct Mesh {
    pub kind: MeshType,
    pub vertex_ids: Vec<i32>,
    pub data: BTreeMap<String, DataBlock>,
}

#[derive(Debug, Clone, PartialEq)]
struct Channel {
    mesh: usize,
    data: String,
    values: Vec<f64>,
}

/// One interface of [Adapter::add_interface]: data names with their types.
#[derive(Debug, Clone, PartialEq)]
pub struct Interface {
    pub mesh: String,
    pub kind: MeshType,
    pub write: Vec<(String, DataType)>,
    pub read: Vec<(String, DataType)>,
}

/// A frame acceleration a(t) along a unit direction.
pub struct FrameAcceleration {
    pub direction: Vec3,
    pub magnitude: Box<dyn ScalarFunction>,
}

/// ChPreciceAdapter.
pub struct Adapter<P> {
    config: Configuration,
    model_name: String,
    participant_name: String,
    meshes: BTreeMap<String, Mesh>,
    read: BTreeMap<String, Vec<String>>,
    write: BTreeMap<String, Vec<String>>,
    read_time: ReadTime,
    lagging: bool,
    frame: Option<FrameAcceleration>,
    gravity: Option<Vec3>,
    participant: Option<P>,
    initialized: bool,
    finalized: bool,
    /// A pass failed inside the solver.
    failed: bool,
    time: f64,
    checkpoint_time: f64,
    compiled_quirks: bool,
    am_meshes: Vec<(String, Vec<i32>)>,
    /// GetNumFsiBodies at initialization; the added-mass pseudo-meshes
    /// hold 36 vertices per body.
    am_bodies: usize,
    am_read: Vec<Channel>,
    am_write: Vec<Channel>,
    /// Messages, output database and render schedule.
    report: report::Reporting,
    /// `m_use_degrees`: angles of the YAML file are in degrees.
    use_degrees: bool,
    /// `m_file_handler`: the data paths of the YAML file.
    files: FileHandler,
    config_file: String,
}

fn check_name(name: &str) -> Result<(), Error> {
    if name.is_empty() || name.len() > MAX_NAME {
        return Err(Error::InvalidInput);
    }
    Ok(())
}

impl<P: Participant> Adapter<P> {
    /// Construct from the preCICE configuration text (ParseXML).
    pub fn new(precice_xml: &str, model_name: &str) -> Result<Self, Error> {
        let config = Configuration::parse(precice_xml)?;
        Ok(Self {
            config,
            model_name: model_name.to_owned(),
            participant_name: String::new(),
            meshes: BTreeMap::new(),
            read: BTreeMap::new(),
            write: BTreeMap::new(),
            read_time: ReadTime::WindowStart,
            lagging: false,
            frame: None,
            gravity: None,
            participant: None,
            initialized: false,
            finalized: false,
            failed: false,
            time: 0.,
            checkpoint_time: 0.,
            compiled_quirks: false,
            am_meshes: Vec::new(),
            am_bodies: 0,
            am_read: Vec::new(),
            am_write: Vec::new(),
            report: report::Reporting::default(),
            use_degrees: true,
            files: FileHandler::default(),
            config_file: String::new(),
        })
    }

    /// The constructor of ChPreciceAdapter with `verbose = true`: as
    /// [Adapter::new], and the messages of ParseXML, which name the
    /// configuration file `file_name` (at most [MAX_PATH] bytes).
    pub fn new_verbose(
        precice_xml: &str,
        model_name: &str,
        file_name: &str,
    ) -> Result<Self, Error> {
        if file_name.len() > MAX_PATH {
            return Err(Error::InvalidInput);
        }
        let mut adapter = Self::new(precice_xml, model_name)?;
        adapter.report.verbose = true;
        adapter.config_file = file_name.to_owned();
        adapter.report.say(
            true,
            &format!("Parse preCICE XML configuration file `{file_name}'"),
        );
        for line in adapter.config.summary.clone() {
            adapter.report.say(true, &line);
        }
        Ok(adapter)
    }

    /// The name of the configuration file that [Adapter::new_verbose] was
    /// given (m_precice_config_filename), empty for [Adapter::new].
    pub fn config_file(&self) -> &str {
        &self.config_file
    }
    pub fn configuration(&self) -> &Configuration {
        &self.config
    }
    pub fn model_name(&self) -> &str {
        &self.model_name
    }
    pub fn set_model_name(&mut self, name: &str) {
        self.model_name = name.to_owned();
    }
    pub fn participant_name(&self) -> &str {
        &self.participant_name
    }

    /// SetParticipantName, before initialization.
    pub fn set_participant_name(&mut self, name: &str) -> Result<(), Error> {
        check_name(name)?;
        if self.initialized {
            return Err(Error::State);
        }
        self.participant_name = name.to_owned();
        Ok(())
    }

    /// Reproduce the compiled RunSimulation: after a checkpoint is read the
    /// solver gets the start time of the last step and the loop time stays
    /// there. By default both return to the checkpoint time, as the
    /// documentation of OnReadCheckpoint and RunSimulation describes; the
    /// two agree when every window takes a single step.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// AddCouplingMeshInterface. The C++ leaves the data types
    /// uninitialized; here they are GENERIC. Names must be distinct.
    pub fn add_coupling_mesh_interface(
        &mut self,
        mesh: &str,
        kind: MeshType,
        write: &[&str],
        read: &[&str],
    ) -> Result<(), Error> {
        let typed = |names: &[&str]| {
            names
                .iter()
                .map(|n| (n.to_string(), DataType::Generic))
                .collect()
        };
        self.add_interface(Interface {
            mesh: mesh.to_owned(),
            kind,
            write: typed(write),
            read: typed(read),
        })
    }

    /// Add one mesh with typed data, before initialization.
    pub fn add_interface(&mut self, interface: Interface) -> Result<(), Error> {
        check_name(&interface.mesh)?;
        let count = interface.write.len() + interface.read.len();
        if self.initialized
            || self.meshes.contains_key(&interface.mesh)
            || self.meshes.len() >= MAX_ENTRIES
            || count > MAX_ENTRIES
        {
            return Err(Error::InvalidInput);
        }
        let mut data = BTreeMap::new();
        for (n, kind) in interface.write.iter().chain(&interface.read) {
            check_name(n)?;
            let block = DataBlock {
                used: false,
                kind: *kind,
                values: Vec::new(),
            };
            if data.insert(n.clone(), block).is_some() {
                return Err(Error::InvalidInput);
            }
        }
        let names =
            |list: &[(String, DataType)]| list.iter().map(|(n, _)| n.clone()).collect::<Vec<_>>();
        if !interface.write.is_empty() {
            self.write
                .insert(interface.mesh.clone(), names(&interface.write));
        }
        if !interface.read.is_empty() {
            self.read
                .insert(interface.mesh.clone(), names(&interface.read));
        }
        self.meshes.insert(
            interface.mesh,
            Mesh {
                kind: interface.kind,
                vertex_ids: Vec::new(),
                data,
            },
        );
        Ok(())
    }

    /// ReadParticipantConfigurationYAML: participant name, optional
    /// `read_data_time` and the interfaces with mesh and data types. The
    /// `data_path` and `angle_degrees` keys change no coupling number.
    pub fn read_configuration_yaml(&mut self, yaml: &str) -> Result<(), Error> {
        if self.initialized || !self.meshes.is_empty() {
            return Err(Error::State);
        }
        let (participant, read_time, interfaces, use_degrees, files) = parse_yaml(yaml)?;
        let mut next = Self {
            config: Configuration::default(),
            model_name: String::new(),
            participant_name: participant,
            meshes: BTreeMap::new(),
            read: BTreeMap::new(),
            write: BTreeMap::new(),
            read_time: read_time.unwrap_or(self.read_time),
            lagging: false,
            frame: None,
            gravity: None,
            participant: None,
            initialized: false,
            finalized: false,
            failed: false,
            time: 0.,
            checkpoint_time: 0.,
            compiled_quirks: false,
            am_meshes: Vec::new(),
            am_bodies: 0,
            am_read: Vec::new(),
            am_write: Vec::new(),
            report: report::Reporting::default(),
            use_degrees,
            files: files.clone(),
            config_file: String::new(),
        };
        for interface in interfaces {
            next.add_interface(interface).map_err(|_| Error::Yaml)?;
        }
        self.participant_name = next.participant_name;
        self.read_time = next.read_time;
        self.meshes = next.meshes;
        self.read = next.read;
        self.write = next.write;
        self.use_degrees = use_degrees;
        self.files = files;
        Ok(())
    }

    /// `m_use_degrees`: whether the angles of the YAML file are in degrees
    /// (`angle_degrees`, true by default).
    pub fn use_degrees(&self) -> bool {
        self.use_degrees
    }
    /// `m_file_handler`: the `data_path` of the YAML file.
    pub fn files(&self) -> &FileHandler {
        &self.files
    }

    /// SetVerbose: collect the terminal messages of the C++ ([Self::messages]).
    pub fn set_verbose(&mut self, verbose: bool) {
        self.report.verbose = verbose;
    }
    pub fn verbose(&self) -> bool {
        self.report.verbose
    }
    /// The terminal messages so far, one per line, at most [MAX_MESSAGES].
    pub fn messages(&self) -> &[String] {
        self.report.messages()
    }
    /// Message lines beyond [MAX_MESSAGES], counted and dropped.
    pub fn dropped_messages(&self) -> usize {
        self.report.dropped()
    }

    /// EnableOutput. Initialization turns output off again when the format
    /// is `NONE`.
    pub fn enable_output(&mut self, output: bool) {
        self.report.output = output;
    }
    pub fn output_enabled(&self) -> bool {
        self.report.output
    }
    /// SetOutputDir: the directory of the output file and of the images
    /// (`.` by default). The path is only a name: the database stays in
    /// memory. An empty name, one above [MAX_PATH] bytes or with a NUL byte
    /// is refused with the directory unchanged.
    pub fn set_output_dir(&mut self, dir: &str) -> Result<(), Error> {
        self.report.set_output_dir(dir)
    }
    pub fn output_dir(&self) -> &str {
        &self.report.output_dir
    }
    /// SetOutputSettings(settings): `NONE`, `ASCII` or `HDF5`, `FRAMES` or
    /// `SERIES`, a positive finite frequency (Hz); refused otherwise with the
    /// settings unchanged.
    pub fn set_output_settings(&mut self, settings: &OutputSettings) -> Result<(), Error> {
        self.report.set_output_settings(settings)
    }
    /// SetOutputSettings(format, mode, output_fps).
    pub fn set_output(
        &mut self,
        format: OutputFormat,
        mode: OutputMode,
        fps: f64,
    ) -> Result<(), Error> {
        self.report.set_output(format, mode, fps)
    }
    pub fn output_settings(&self) -> &OutputSettings {
        &self.report.output_settings
    }
    /// The name and the bytes of the output file (`<dir>/mbs_results.<MODE>.txt`
    /// or `.h5`), once the database exists.
    pub fn output_file(&self) -> Option<Result<(String, Vec<u8>), Error>> {
        let db = self.report.db.as_ref()?;
        let name = self.report.output_file_name()?;
        Some(
            db.finish()
                .map(|bytes| (name, bytes))
                .map_err(|_| Error::Solver),
        )
    }

    /// EnableVisualization. Initialization turns it off again when the
    /// settings do not render.
    pub fn enable_visualization(&mut self, visualize: bool) {
        self.report.visualize = visualize;
    }
    pub fn visualization_enabled(&self) -> bool {
        self.report.visualize
    }
    /// SetVisualizationSettings(settings): a positive finite render frequency
    /// (Hz), a vertical camera axis `Y` or `Z` and finite camera points.
    pub fn set_visualization_settings(&mut self, settings: &VisualSettings) -> Result<(), Error> {
        self.report.set_visualization_settings(settings)
    }
    /// SetVisualizationSettings(render_fps, camera_vertical, camera_location,
    /// camera_target, enable_shadows, write_images, image_dir, image_type):
    /// also turns rendering on.
    #[allow(clippy::too_many_arguments)]
    pub fn set_visualization(
        &mut self,
        render_fps: f64,
        camera_vertical: char,
        camera_location: Vec3,
        camera_target: Vec3,
        enable_shadows: bool,
        write_images: bool,
        image_dir: &str,
        image_type: &str,
    ) -> Result<(), Error> {
        self.report.set_visualization(
            render_fps,
            camera_vertical,
            camera_location,
            camera_target,
            enable_shadows,
            write_images,
            image_dir,
            image_type,
        )
    }
    pub fn visualization_settings(&self) -> &VisualSettings {
        &self.report.vis
    }
    /// The directory of the images (`<output dir>/images` after
    /// initialization when images are written).
    pub fn image_dir(&self) -> &str {
        &self.report.image_dir
    }
    /// The render schedule: the frames that the run-time visualization draws
    /// (at most [MAX_RENDER_FRAMES] frames and [MAX_RENDER_BYTES] bytes).
    pub fn render_frames(&self) -> &[RenderFrame] {
        &self.report.frames
    }

    /// WriteOutput: creates the output database on first use, then lets the
    /// solver write frame `frame` at `time` (s). Without a format nothing is
    /// written and [Error::State] is returned (the C++ derived adapters
    /// dereference the null database, ChPreciceAdapterMbs.cpp:1218).
    pub fn write_output<S: Solver<P>>(
        &mut self,
        solver: &mut S,
        frame: usize,
        time: f64,
    ) -> Result<(), Error> {
        if !time.is_finite() {
            return Err(Error::InvalidInput);
        }
        if !self.report.prepare_output() {
            return Err(Error::State);
        }
        let db = self.report.db.as_mut().ok_or(Error::State)?;
        solver.on_write_output(frame, time, db)
    }

    /// Output(time): writes the output frame due at `time` (s), when output is
    /// on and `time` ≥ frame / fps (WriteOutput); otherwise nothing. The
    /// frame counter belongs to the adapter, or with compiled quirks to the
    /// thread, as the function-static counter of the C++; a refused write
    /// leaves it unchanged.
    pub fn output<S: Solver<P>>(&mut self, solver: &mut S, time: f64) -> Result<(), Error> {
        if !time.is_finite() {
            return Err(Error::InvalidInput);
        }
        let Some(frame) = self.report.output_due(time, self.compiled_quirks) else {
            return Ok(());
        };
        self.write_output(solver, frame, time)?;
        self.report.commit_output(frame, self.compiled_quirks);
        Ok(())
    }

    /// Render(time): schedules the render frame due at `time` (s) in
    /// [Adapter::render_frames] when visualization renders; a non-finite
    /// time is ignored.
    pub fn render(&mut self, time: f64) {
        if time.is_finite() {
            self.report.render(time, self.compiled_quirks);
        }
    }

    /// SetCouplingReadTime, before initialization.
    pub fn set_read_time(&mut self, read: ReadTime) -> Result<(), Error> {
        if self.initialized {
            return Err(Error::State);
        }
        self.read_time = read;
        Ok(())
    }
    pub fn read_time(&self) -> ReadTime {
        self.read_time
    }
    /// The participant reads at the window start although it could read at
    /// the end of every window: its data lag by one window.
    pub fn read_time_lags(&self) -> bool {
        self.lagging
    }

    /// SetFrameAcceleration: the solver gets g - a(t) direction at every
    /// step, with g its gravity at the first step. The direction is normalized.
    pub fn set_frame_acceleration(
        &mut self,
        direction: Vec3,
        magnitude: Box<dyn ScalarFunction>,
    ) -> Result<(), Error> {
        let length = direction.norm();
        if length.is_nan() || length <= 0. || !length.is_finite() || self.initialized {
            return Err(Error::InvalidInput);
        }
        self.frame = Some(FrameAcceleration {
            direction: direction * (1. / length),
            magnitude,
        });
        Ok(())
    }

    /// InitializeSimulation with the coupling library `participant`.
    /// A frame acceleration with a solver that lacks gravity is rejected
    /// here; the C++ throws at the first step.
    pub fn initialize<S: Solver<P>>(
        &mut self,
        participant: P,
        solver: &mut S,
    ) -> Result<(), Error> {
        if self.initialized {
            return Err(Error::State);
        }
        if self.frame.is_some() && !solver.supports_gravity() {
            return Err(Error::Gravity);
        }
        // A refused initialization keeps its messages, as printed, and
        // restores the switches that it turned off.
        let (output, visualize, image_dir) = (
            self.report.output,
            self.report.visualize,
            self.report.image_dir.clone(),
        );
        let result = self.initialize_checked(participant, solver);
        if result.is_err() {
            self.report.output = output;
            self.report.visualize = visualize;
            self.report.image_dir = image_dir;
        }
        result
    }

    fn initialize_checked<S: Solver<P>>(
        &mut self,
        participant: P,
        solver: &mut S,
    ) -> Result<(), Error> {
        self.report.initialize(&self.participant_name.clone());
        self.report.say(true, "Initialization");
        // ProcessXML on copies, committed once every check passes.
        self.report
            .say(true, "Check consistency with preCICE XML file ... ");
        let Some(provided) = self.config.participants.get(&self.participant_name) else {
            self.report.append("FAILED");
            return Err(Error::UnknownParticipant);
        };
        let mut meshes = self.meshes.clone();
        let mut am_meshes = Vec::new();
        let (mut am_read, mut am_write) = (Vec::new(), Vec::new());
        for (mesh, names) in provided {
            if added_mass_mesh(mesh) {
                am_meshes.push((mesh.clone(), Vec::new()));
                let list = if mesh.starts_with(AM_READ) {
                    &mut am_read
                } else {
                    &mut am_write
                };
                for data in names {
                    list.push(Channel {
                        mesh: am_meshes.len() - 1,
                        data: data.clone(),
                        values: Vec::new(),
                    });
                }
                continue;
            }
            let Some(info) = meshes.get_mut(mesh) else {
                self.report.append("FAILED");
                return Err(Error::MissingMesh);
            };
            for data in names {
                if let Some(block) = info.data.get_mut(data) {
                    block.used = true;
                }
            }
        }
        if (!am_read.is_empty() && !am_write.is_empty()) || am_write.len() > 1 {
            self.report.append("FAILED");
            return Err(Error::AddedMass);
        }
        self.report.append("OK");
        if self.report.verbose {
            self.report.say(true, "Coupling meshes and data");
            for (name, info) in &meshes {
                self.report.say(false, &format!("mesh: '{name}'"));
                for (data, block) in &info.data {
                    self.report.say(false, &format!("  data: '{data}'"));
                    self.report
                        .say(false, &format!("    type: {}", block.kind.as_str()));
                    self.report
                        .say(false, &format!("    used: {}", u8::from(block.used)));
                }
            }
            if self.config.dynamic_added_mass {
                self.report.say(true, "Dynamic added mass");
                if am_read.is_empty() && am_write.is_empty() {
                    self.report
                        .say(false, "  not exchanged by this participant");
                }
                for (label, list) in [("read: ", &am_read), ("write:", &am_write)] {
                    for c in list {
                        let mesh = &am_meshes[c.mesh].0;
                        self.report
                            .say(false, &format!("  {label} '{}' on mesh '{mesh}'", c.data));
                    }
                }
            }
        }
        let lagging = self
            .config
            .validate_read_time(&self.participant_name, self.read_time)?;
        if lagging {
            self.report.say(
                true,
                "WARNING: this participant is 'second' in all its serial coupling schemes but reads \
                 data at the start of the time window, so the data it consumes lags the other \
                 participants by one window. Set 'read_data_time: WINDOW_END' to consume data \
                 produced in the current window instead.",
            );
        }
        let bodies = solver.fsi_bodies();
        if !am_meshes.is_empty() && !(1..=MAX_BODIES).contains(&bodies) {
            return Err(Error::InvalidInput);
        }
        let saved = std::mem::replace(&mut self.meshes, meshes);
        self.participant = Some(participant);
        self.am_meshes = am_meshes;
        self.am_bodies = bodies;
        self.am_read = am_read;
        self.am_write = am_write;
        let result = self
            .register_added_mass(bodies)
            .and_then(|_| solver.initialize(self))
            .and_then(|_| {
                if self.library().requires_initial_data() {
                    self.write_data(solver)?;
                }
                Ok(())
            });
        if let Err(error) = result {
            self.meshes = saved;
            self.participant = None;
            self.am_meshes.clear();
            self.am_bodies = 0;
            self.am_read.clear();
            self.am_write.clear();
            return Err(error);
        }
        self.lagging = lagging;
        self.library().initialize();
        self.initialized = true;
        Ok(())
    }

    fn library(&mut self) -> &mut P {
        self.participant
            .as_mut()
            .expect("participant exists after initialization")
    }

    /// RegisterMeshAM: 36 pseudo-vertices per body at (body, row, column).
    fn register_added_mass(&mut self, bodies: usize) -> Result<(), Error> {
        if self.am_meshes.is_empty() {
            return Ok(());
        }
        let n = 36 * bodies;
        let mut coords = Vec::with_capacity(3 * n);
        for body in 0..bodies {
            for row in 0..6 {
                for col in 0..6 {
                    coords.extend([body as f64, row as f64, col as f64]);
                }
            }
        }
        let Self {
            participant,
            am_meshes,
            am_read,
            am_write,
            ..
        } = self;
        let library = participant.as_mut().ok_or(Error::State)?;
        for channel in am_read.iter().chain(am_write.iter()) {
            if library.data_dimensions(&am_meshes[channel.mesh].0, &channel.data) != 1 {
                return Err(Error::AddedMass);
            }
        }
        for (mesh, ids) in am_meshes.iter_mut() {
            *ids = vec![0; n];
            library.set_mesh_vertices(mesh, &coords, ids);
        }
        for channel in am_read.iter_mut().chain(am_write.iter_mut()) {
            channel.values = vec![0.; n];
        }
        Ok(())
    }

    /// RegisterMesh with 3D points; a 2D mesh drops the z components.
    pub fn register_mesh(&mut self, mesh: &str, positions: &[Vec3]) -> Result<(), Error> {
        let dim = self.mesh_dimensions(mesh).ok_or(Error::State)?;
        if positions.len() > MAX_VALUES / 3 {
            return Err(Error::InvalidInput);
        }
        let flat: Vec<f64> = positions
            .iter()
            .flat_map(|p| [p.x, p.y, p.z].into_iter().take(dim))
            .collect();
        self.register_mesh_flat(mesh, &flat)
    }

    /// Hands the edges of a registered mesh to the library, if a mapping
    /// needs them: pairs of vertex numbers in the order of registration.
    /// Returns whether they were needed. An unknown vertex is rejected.
    pub fn register_edges(&mut self, mesh: &str, edges: &[[usize; 2]]) -> Result<bool, Error> {
        let library = self.participant.as_mut().ok_or(Error::State)?;
        let info = self.meshes.get(mesh).ok_or(Error::InvalidInput)?;
        let ids = edges
            .iter()
            .flatten()
            .map(|&v| info.vertex_ids.get(v).copied())
            .collect::<Option<Vec<_>>>()
            .ok_or(Error::InvalidInput)?;
        if !library.requires_mesh_connectivity(mesh) {
            return Ok(false);
        }
        library.set_mesh_edges(mesh, &ids);
        Ok(true)
    }

    /// RegisterMesh with flattened coordinates (x0, y0, z0 for a 3D mesh, x1, ...).
    /// Resizes every used data block to vertices times data dimension.
    pub fn register_mesh_flat(&mut self, mesh: &str, positions: &[f64]) -> Result<(), Error> {
        let dim = self.mesh_dimensions(mesh).ok_or(Error::State)?;
        if !(2..=3).contains(&dim)
            || !positions.len().is_multiple_of(dim)
            || positions.len() > MAX_VALUES
            || !positions.iter().all(|x| x.is_finite())
            || !self.meshes.contains_key(mesh)
        {
            return Err(Error::InvalidInput);
        }
        let n = positions.len() / dim;
        let library = self.participant.as_mut().ok_or(Error::State)?;
        let info = self.meshes.get_mut(mesh).ok_or(Error::InvalidInput)?;
        let mut sizes = Vec::new();
        for (data, block) in &info.data {
            if block.used {
                let size = n * library.data_dimensions(mesh, data);
                if size > MAX_VALUES {
                    return Err(Error::InvalidInput);
                }
                sizes.push((data.clone(), size));
            }
        }
        info.vertex_ids = vec![0; n];
        library.set_mesh_vertices(mesh, positions, &mut info.vertex_ids);
        for (data, size) in sizes {
            info.data.get_mut(&data).expect("listed").values = vec![0.; size];
        }
        if self.report.verbose {
            let kind = info.kind.as_str();
            let list = |names: &[String]| -> String {
                let mut text = String::new();
                for data in names {
                    let Some(block) = info.data.get(data).filter(|b| b.used) else {
                        continue;
                    };
                    let d = library.data_dimensions(mesh, data);
                    text += &format!("'{data}' ({d},{})  ", block.kind.as_str());
                }
                text
            };
            let reads = list(self.read.get(mesh).map_or(&[], Vec::as_slice));
            let writes = list(self.write.get(mesh).map_or(&[], Vec::as_slice));
            self.report.say(true, &format!("Register mesh '{mesh}'"));
            self.report.say(false, &format!("dimension:        {dim}"));
            self.report.say(false, &format!("num. vertices:    {n}"));
            self.report.say(false, &format!("mesh type:        {kind}"));
            self.report
                .say(false, &format!("read interfaces:  {reads}"));
            self.report
                .say(false, &format!("write interfaces: {writes}"));
        }
        Ok(())
    }

    /// GetCouplingMeshDimensions, once the participant exists.
    pub fn mesh_dimensions(&self, mesh: &str) -> Option<usize> {
        Some(self.participant.as_ref()?.mesh_dimensions(mesh))
    }
    /// GetCouplingDataDimensions.
    pub fn data_dimensions(&self, mesh: &str, data: &str) -> Option<usize> {
        Some(self.participant.as_ref()?.data_dimensions(mesh, data))
    }
    /// GetNumVertices.
    pub fn num_vertices(&self, mesh: &str) -> Option<usize> {
        Some(self.meshes.get(mesh)?.vertex_ids.len())
    }
    /// GetCouplingMeshType.
    pub fn mesh_type(&self, mesh: &str) -> Option<MeshType> {
        Some(self.meshes.get(mesh)?.kind)
    }
    /// GetCouplingDataType.
    pub fn data_type(&self, mesh: &str, data: &str) -> Option<DataType> {
        Some(self.meshes.get(mesh)?.data.get(data)?.kind)
    }
    /// GetCouplingDataUsed.
    pub fn data_used(&self, mesh: &str, data: &str) -> Option<bool> {
        Some(self.meshes.get(mesh)?.data.get(data)?.used)
    }
    /// GetCouplingMeshNames, in name order.
    pub fn mesh_names(&self) -> Vec<&str> {
        self.meshes.keys().map(String::as_str).collect()
    }
    /// GetReadDataNamesOnMesh.
    pub fn read_names(&self, mesh: &str) -> &[String] {
        self.read.get(mesh).map_or(&[], Vec::as_slice)
    }
    /// GetWriteDataNamesOnMesh.
    pub fn write_names(&self, mesh: &str) -> &[String] {
        self.write.get(mesh).map_or(&[], Vec::as_slice)
    }
    pub fn mesh(&self, mesh: &str) -> Option<&Mesh> {
        self.meshes.get(mesh)
    }
    /// GetMaxTimeStepSize.
    pub fn max_time_step(&self) -> Option<f64> {
        Some(self.participant.as_ref()?.max_time_step_size())
    }
    /// MustWriteInitialData.
    pub fn must_write_initial_data(&mut self) -> Option<bool> {
        Some(self.participant.as_mut()?.requires_initial_data())
    }
    /// IsCouplingOngoing.
    pub fn is_coupling_ongoing(&self) -> bool {
        self.participant
            .as_ref()
            .is_some_and(|p| p.is_coupling_ongoing())
    }
    /// IsTimeWindowComplete.
    pub fn is_time_window_complete(&self) -> bool {
        self.participant
            .as_ref()
            .is_some_and(|p| p.is_time_window_complete())
    }
    /// Loop time of RunSimulation in seconds.
    pub fn time(&self) -> f64 {
        self.time
    }

    /// SetDataBlock. Once the mesh is registered the length must match.
    pub fn set_data_block(&mut self, mesh: &str, data: &str, values: &[f64]) -> Result<(), Error> {
        let block = self
            .meshes
            .get_mut(mesh)
            .and_then(|m| m.data.get_mut(data))
            .ok_or(Error::InvalidInput)?;
        if values.len() > MAX_VALUES
            || (!block.values.is_empty() && values.len() != block.values.len())
        {
            return Err(Error::InvalidInput);
        }
        block.values.clear();
        block.values.extend_from_slice(values);
        Ok(())
    }

    /// GetDataBlock.
    pub fn data_block(&self, mesh: &str, data: &str) -> Option<&[f64]> {
        Some(&self.meshes.get(mesh)?.data.get(data)?.values)
    }

    /// WriteDataBlock: send the stored block.
    pub fn write_data_block(&mut self, mesh: &str, data: &str) -> Result<(), Error> {
        let library = self.participant.as_mut().ok_or(Error::State)?;
        let info = self.meshes.get(mesh).ok_or(Error::InvalidInput)?;
        let block = info.data.get(data).ok_or(Error::InvalidInput)?;
        library.write_data(mesh, data, &info.vertex_ids, &block.values);
        Ok(())
    }

    /// ReadDataBlock at `relative_time` after the start of the step.
    pub fn read_data_block(
        &mut self,
        mesh: &str,
        data: &str,
        relative_time: f64,
    ) -> Result<&[f64], Error> {
        if !relative_time.is_finite() || relative_time < 0. {
            return Err(Error::InvalidInput);
        }
        let library = self.participant.as_mut().ok_or(Error::State)?;
        let info = self.meshes.get_mut(mesh).ok_or(Error::InvalidInput)?;
        let block = info.data.get_mut(data).ok_or(Error::InvalidInput)?;
        library.read_data(
            mesh,
            data,
            &info.vertex_ids,
            relative_time,
            &mut block.values,
        );
        Ok(&block.values)
    }

    /// WriteData: OnWriteData, then send every used write block.
    pub fn write_data<S: Solver<P>>(&mut self, solver: &mut S) -> Result<(), Error> {
        self.report.say(true, "Prepare write data");
        solver.on_write_data(self)?;
        let Self {
            participant,
            meshes,
            write,
            report,
            compiled_quirks,
            ..
        } = self;
        let library = participant.as_mut().ok_or(Error::State)?;
        let mut lines = Vec::new();
        for (mesh, info) in meshes.iter() {
            for data in write.get(mesh).into_iter().flatten() {
                let block = &info.data[data];
                if block.used {
                    let d = library.data_dimensions(mesh, data);
                    lines.push(format!("{mesh}:{data} ({d},{})", block.kind.as_str()));
                    library.write_data(mesh, data, &info.vertex_ids, &block.values);
                }
            }
            if *compiled_quirks {
                report.say(true, "Write data");
                lines.iter().for_each(|l| report.say(false, l));
            }
        }
        if !*compiled_quirks && !meshes.is_empty() {
            report.say(true, "Write data");
            lines.iter().for_each(|l| report.say(false, l));
        }
        Ok(())
    }

    fn read_offset(&self) -> f64 {
        match self.read_time {
            ReadTime::WindowEnd => self
                .participant
                .as_ref()
                .map_or(0., |p| p.max_time_step_size()),
            ReadTime::WindowStart => 0.,
        }
    }

    /// ReadData: receive every used read block, then OnReadData.
    pub fn read_data<S: Solver<P>>(&mut self, solver: &mut S) -> Result<(), Error> {
        let offset = self.read_offset();
        let Self {
            participant,
            meshes,
            read,
            report,
            compiled_quirks,
            ..
        } = self;
        let library = participant.as_mut().ok_or(Error::State)?;
        let mut lines = Vec::new();
        for (mesh, info) in meshes.iter_mut() {
            for data in read.get(mesh).into_iter().flatten() {
                let block = info.data.get_mut(data).expect("interface data");
                if block.used {
                    let d = library.data_dimensions(mesh, data);
                    lines.push(format!("{mesh}:{data} ({d},{})", block.kind.as_str()));
                    library.read_data(mesh, data, &info.vertex_ids, offset, &mut block.values);
                }
            }
            if *compiled_quirks {
                report.say(true, "Read data");
                lines.iter().for_each(|l| report.say(false, l));
            }
        }
        if !*compiled_quirks && !meshes.is_empty() {
            report.say(true, "Read data");
            lines.iter().for_each(|l| report.say(false, l));
        }
        self.report.say(true, "Process read data");
        solver.on_read_data(self);
        Ok(())
    }

    /// ReadDataAM: sum all channels into one block per body. The body
    /// count is the one of initialization (the C++ asks GetNumFsiBodies
    /// again and indexes the registered channel with it).
    fn read_added_mass<S: Solver<P>>(&mut self, solver: &mut S) {
        self.report.say(true, "Read AM data");
        let offset = self.read_offset();
        let bodies = self.am_bodies;
        let mut blocks = vec![[[0.; 6]; 6]; bodies];
        let Self {
            participant,
            am_meshes,
            am_read,
            report,
            ..
        } = self;
        let library = participant.as_mut().expect("initialized");
        for channel in am_read.iter_mut() {
            let (mesh, ids) = &am_meshes[channel.mesh];
            library.read_data(mesh, &channel.data, ids, offset, &mut channel.values);
            report.say(false, &format!("data: '{}' on mesh '{mesh}'", channel.data));
            for (i, v) in channel.values.iter().enumerate().take(36 * bodies) {
                blocks[i / 36][(i / 6) % 6][i % 6] += v;
            }
        }
        solver.on_read_added_mass(&blocks);
    }

    /// WriteDataAM.
    fn write_added_mass<S: Solver<P>>(&mut self, solver: &mut S) {
        self.report.say(true, "Write AM data");
        let mut blocks = vec![[[0.; 6]; 6]; self.am_bodies];
        solver.on_write_added_mass(&mut blocks);
        let Self {
            participant,
            am_meshes,
            am_write,
            ..
        } = self;
        let channel = &mut am_write[0];
        for (i, v) in channel.values.iter_mut().enumerate() {
            *v = blocks[i / 36][(i / 6) % 6][i % 6];
        }
        let (mesh, ids) = &am_meshes[channel.mesh];
        participant.as_mut().expect("initialized").write_data(
            mesh,
            &channel.data,
            ids,
            &channel.values,
        );
    }

    /// WriteCheckpoint at `time` if the coupling asks for one. Ok(true) when
    /// the solver saved a checkpoint.
    pub fn write_checkpoint<S: Solver<P>>(
        &mut self,
        solver: &mut S,
        time: f64,
    ) -> Result<bool, Error> {
        let Some(library) = self.participant.as_mut() else {
            return Ok(false);
        };
        if !library.requires_writing_checkpoint() {
            return Ok(false);
        }
        let t = crate::cxx_text::stream(time);
        self.report
            .say(true, &format!("Write checkpoint at time = {t}"));
        solver.on_write_checkpoint(time)?;
        Ok(true)
    }

    /// ReadCheckpoint at `time` if the coupling asks for one. Ok(true) when
    /// the solver restored a checkpoint.
    pub fn read_checkpoint<S: Solver<P>>(
        &mut self,
        solver: &mut S,
        time: f64,
    ) -> Result<bool, Error> {
        let Some(library) = self.participant.as_mut() else {
            return Ok(false);
        };
        if !library.requires_reading_checkpoint() {
            return Ok(false);
        }
        let t = crate::cxx_text::stream(time);
        self.report
            .say(true, &format!("Read checkpoint for time = {t}"));
        solver.on_read_checkpoint(time)?;
        Ok(true)
    }

    /// One pass of the RunSimulation loop. Returns false once the coupling
    /// has ended. A solver step that is not a finite positive number is
    /// rejected before anything is exchanged (a zero step loops forever in C++).
    /// A failure of the solver inside the pass returns [Error::Solver] and
    /// ends the run: later passes return [Error::State].
    pub fn step<S: Solver<P>>(&mut self, solver: &mut S) -> Result<bool, Error> {
        if !self.initialized || self.finalized || self.failed {
            return Err(Error::State);
        }
        if !self.is_coupling_ongoing() {
            return Ok(false);
        }
        let max = self.library().max_time_step_size();
        let dt = max.min(solver.time_step(max));
        if dt.is_nan() || dt <= 0. || !dt.is_finite() || !(self.time + dt).is_finite() {
            return Err(Error::InvalidInput);
        }
        match self.write_checkpoint(solver, self.time) {
            Ok(true) => self.checkpoint_time = self.time,
            Ok(false) => {}
            Err(error) => {
                self.failed = true;
                return Err(error);
            }
        }
        if !self.am_read.is_empty() {
            self.read_added_mass(solver);
        }
        self.read_data(solver)?;
        if let Some(frame) = &self.frame {
            let g = *self.gravity.get_or_insert_with(|| solver.gravity());
            solver.set_gravity(g - frame.direction * frame.magnitude.value(self.time));
        }
        let (t, h) = (
            crate::cxx_text::stream(self.time),
            crate::cxx_text::stream(dt),
        );
        self.report.say(true, &format!("Advance from {t} by {h}"));
        // AdvanceParticipant of every C++ participant starts with Output(time)
        // and Render(time).
        if let Err(error) = self.output(solver, self.time) {
            self.failed = true;
            return Err(error);
        }
        self.render(self.time);
        if let Err(error) = solver.advance(self.time, dt) {
            self.failed = true;
            return Err(error);
        }
        if !self.am_write.is_empty() {
            self.write_added_mass(solver);
        }
        self.write_data(solver)?;
        self.library().advance(dt);
        let restore = if self.compiled_quirks {
            self.time
        } else {
            self.checkpoint_time
        };
        match self.read_checkpoint(solver, restore) {
            Ok(true) => self.time = restore,
            Ok(false) => self.time += dt,
            Err(error) => {
                self.failed = true;
                return Err(error);
            }
        }
        Ok(true)
    }

    /// RunSimulation with at most `max_steps` passes. Returns the passes run.
    pub fn run<S: Solver<P>>(&mut self, solver: &mut S, max_steps: usize) -> Result<usize, Error> {
        let mut steps = 0;
        while steps < max_steps && self.step(solver)? {
            steps += 1;
        }
        Ok(steps)
    }

    /// FinalizeSimulation.
    pub fn finalize<S: Solver<P>>(&mut self, solver: &mut S) -> Result<(), Error> {
        if !self.initialized || self.finalized {
            return Err(Error::State);
        }
        self.report.say(true, "Shutdown");
        solver.finalize();
        self.library().finalize();
        self.finalized = true;
        Ok(())
    }
}

type YamlConfig = (String, Option<ReadTime>, Vec<Interface>, bool, FileHandler);

fn parse_yaml(text: &str) -> Result<YamlConfig, Error> {
    let root = tree(text).ok_or(Error::Yaml)?;
    let ctx = Context::new();
    let top = At::root(&root, "precice", &ctx);
    let config = top
        .must("precice_adapter_config")
        .map_err(|_| Error::Yaml)?;
    let participant = participant_name(&config)?;
    let read_time = match config.opt("read_data_time") {
        None => None,
        Some(v) => Some(
            match v
                .string()
                .map_err(|_| Error::Yaml)?
                .to_ascii_uppercase()
                .as_str()
            {
                "WINDOW_START" => ReadTime::WindowStart,
                "WINDOW_END" => ReadTime::WindowEnd,
                _ => return Err(Error::Yaml),
            },
        ),
    };
    let list = config.must("interfaces").map_err(|_| Error::Yaml)?;
    if !list.is_seq() || list.len() > MAX_ENTRIES {
        return Err(Error::Yaml);
    }
    let mut interfaces = Vec::new();
    for i in 0..list.len() {
        let entry = list.at(i).ok_or(Error::Yaml)?;
        let mesh = entry
            .must("mesh_name")
            .and_then(|v| v.string())
            .map_err(|_| Error::Yaml)?;
        let kind = match entry.opt("mesh_type") {
            None => MeshType::Generic,
            Some(v) => MeshType::parse(&v.string().map_err(|_| Error::Yaml)?).ok_or(Error::Yaml)?,
        };
        let data = |key: &str| -> Result<Vec<(String, DataType)>, Error> {
            let Some(seq) = entry.opt(key) else {
                return Ok(Vec::new());
            };
            if !seq.is_seq() || seq.len() > MAX_ENTRIES {
                return Err(Error::Yaml);
            }
            (0..seq.len())
                .map(|j| {
                    let item = seq.at(j).ok_or(Error::Yaml)?;
                    let n = item
                        .must("name")
                        .and_then(|v| v.string())
                        .map_err(|_| Error::Yaml)?;
                    let t = match item.opt("type") {
                        None => DataType::Generic,
                        Some(v) => DataType::parse(&v.string().map_err(|_| Error::Yaml)?)
                            .ok_or(Error::Yaml)?,
                    };
                    Ok((n, t))
                })
                .collect()
        };
        interfaces.push(Interface {
            mesh,
            kind,
            write: data("write_data")?,
            read: data("read_data")?,
        });
    }
    // ChYamlFileHandler::Read, then angle_degrees (true by default).
    let files = FileHandler::read(&config).map_err(|_| Error::Yaml)?;
    let use_degrees = match config.opt("angle_degrees") {
        Some(v) => v.bool().map_err(|_| Error::Yaml)?,
        None => true,
    };
    Ok((participant, read_time, interfaces, use_degrees, files))
}

fn participant_name(config: &At<'_>) -> Result<String, Error> {
    let name = config
        .must("participant_name")
        .and_then(|v| v.string())
        .map_err(|_| Error::Yaml)?;
    check_name(&name).map_err(|_| Error::Yaml)?;
    Ok(name)
}

/// ReadParticipantNameYAML.
pub fn participant_name_yaml(yaml: &str) -> Result<String, Error> {
    let root = tree(yaml).ok_or(Error::Yaml)?;
    let ctx = Context::new();
    let top = At::root(&root, "precice", &ctx);
    participant_name(
        &top.must("precice_adapter_config")
            .map_err(|_| Error::Yaml)?,
    )
}

/// SetVerticesToData for 2D vertices: (x0, y0, x1, y1, ...).
pub fn vertices_to_data_2d(vertices: &[[f64; 2]]) -> Vec<f64> {
    vertices.iter().flatten().copied().collect()
}

/// SetVerticesToData for 3D vertices: (x0, y0, z0, x1, ...).
pub fn vertices_to_data(vertices: &[Vec3]) -> Vec<f64> {
    vertices.iter().flat_map(|v| [v.x, v.y, v.z]).collect()
}

/// ReadPoints: a count on the first line, then one point per line as three
/// space-separated finite numbers, each a whole word; text after the third
/// number is ignored. A line
/// with fewer than three numbers is rejected (the C++ then reads an
/// uninitialized value). With `compiled_quirks` a last line without a line
/// end, the count line of zero points included, is rejected as in C++, whose
/// stream throws at end of file.
pub fn read_points(text: &str, compiled_quirks: bool) -> Result<Vec<Vec3>, Error> {
    if text.len() > 64 << 20 {
        return Err(Error::InvalidInput);
    }
    let mut lines = text.split_inclusive('\n');
    let first = lines.next().ok_or(Error::InvalidInput)?;
    // With compiled quirks every getline, the count line included, throws at the end of
    // the file (ChPreciceAdapter.cpp:1112 and :1120).
    if compiled_quirks && !first.ends_with('\n') {
        return Err(Error::InvalidInput);
    }
    let count: usize = first
        .split_whitespace()
        .next()
        .and_then(|t| t.parse().ok())
        .ok_or(Error::InvalidInput)?;
    if count > MAX_VALUES / 3 {
        return Err(Error::InvalidInput);
    }
    let mut points = Vec::with_capacity(count);
    for _ in 0..count {
        let line = lines.next().ok_or(Error::InvalidInput)?;
        if compiled_quirks && !line.ends_with('\n') {
            return Err(Error::InvalidInput);
        }
        let mut words = line
            .split_whitespace()
            .map(|w| w.parse::<f64>().ok().filter(|x| x.is_finite()));
        let mut next = || words.next().flatten().ok_or(Error::InvalidInput);
        points.push(Vec3::new(next()?, next()?, next()?));
    }
    Ok(points)
}
