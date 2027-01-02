//! Typed description of a Chrono FSI YAML wrapper: `ChParserFsiYAML::LoadFile`,
//! `LoadFsiData` and `LoadSimData`, with the fluid type of `ChParserCfdYAML`.
//!
//! The wrapper names a multibody wrapper, read here into an [`MbsDescription`], and a
//! fluid file, read by its own reader into a [`FluidModel`] ([`SphDescription`] or
//! [`TdpfDescription`]), as `ChParserFsiYAML::LoadFile` constructs a `ChParserSphYAML` or
//! a `ChParserTdpfYAML`. FSI bodies keep their collision shapes, FSI meshes their BCE
//! settings. Times are in seconds, gravity in m/s².
use super::build::{BuildError, Model, Part};
use super::description::{read_frame_acceleration, FrameAcceleration, MbsDescription};
use super::description::{JointType, TsdaForce};
use super::sph::{ReadOptions, SphDescription};
use super::syntax::{tree, At, Context, YamlError};
use super::tdpf::{ExcitationInterpolation, ExcitationMethod, RadiationMethod, TdpfDescription};
use super::utils::{
    read_collision_geometry, read_vec3, BodyGeometry, FileHandler, GeometryContext, OutputSettings,
    Res, Rows, VisualSettings,
};
use crate::fsi::FrameAcceleration as CoupledFrame;
use crate::math::{Quat, Vec3};
use crate::tdpf::{Heave, HeaveConfig, HeaveModel};
use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::rc::Rc;
use std::sync::Arc;

/// `ChParserCfdYAML::FluidSystemType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FluidType {
    Sph,
    Tdpf,
}

impl FluidType {
    pub fn name(self) -> &'static str {
        match self {
            Self::Sph => "SPH",
            Self::Tdpf => "TDPF",
        }
    }
}

/// The fluid file of an FSI wrapper, read by the reader of its type.
#[derive(Clone, Debug, PartialEq)]
pub enum FluidModel {
    Sph(Box<SphDescription>),
    Tdpf(Box<TdpfDescription>),
}

impl FluidModel {
    /// `ReadFluidSystemType` of a fluid file, then the constructor of the parser of that type: `read` gives the files that
    /// the text names.
    pub fn load(
        label: &str,
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        options: ReadOptions,
    ) -> Res<Self> {
        Ok(match read_fluid_type(label, text)? {
            FluidType::Sph => {
                Self::Sph(Box::new(SphDescription::load(label, text, read, options)?))
            }
            FluidType::Tdpf => {
                Self::Tdpf(Box::new(TdpfDescription::load(label, text, read, options)?))
            }
        })
    }

    /// `GetType`: the type that the file names. The compiled member is never set (ChParserCfdYAML.h:63), so the compiled
    /// function gives an arbitrary value.
    pub fn kind(&self) -> FluidType {
        match self {
            Self::Sph(_) => FluidType::Sph,
            Self::Tdpf(_) => FluidType::Tdpf,
        }
    }
}

/// `fsi::NodeDirectionsMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeDirections {
    None,
    Average,
    Exact,
}

impl NodeDirections {
    pub fn name(self) -> &'static str {
        match self {
            Self::None => "NONE",
            Self::Average => "AVERAGE",
            Self::Exact => "EXACT",
        }
    }
}

/// `ChParserFsiYAML::FsiMesh`: BCE marker settings of an FEA mesh of the multibody model.
#[derive(Clone, Debug, PartialEq)]
pub struct FsiMesh {
    pub name: String,
    /// `FULL` or `STAR`.
    pub bce_pattern_1d: String,
    /// `CENTERED`, `OUTWARD` or `INWARD`.
    pub bce_pattern_2d: String,
    pub remove_center: bool,
    pub check_embedded: bool,
}

/// The description of one FSI wrapper file and the files that it names.
#[derive(Clone, Debug, PartialEq)]
pub struct FsiDescription {
    pub name: String,
    pub use_degrees: bool,
    pub files: FileHandler,
    /// Names of the multibody and fluid files, relative to the wrapper.
    pub mbs_file: String,
    pub fluid_file: String,
    pub fluid: FluidType,
    pub fluid_model: FluidModel,
    pub mbs: MbsDescription,
    /// FSI bodies by multibody body name, with their collision shapes (material -1).
    pub bodies: Vec<(String, BodyGeometry)>,
    /// Wavefront text of rigid SPH meshes by resolved filename, shared across cloned descriptions.
    pub rigid_mesh_files: BTreeMap<String, Arc<str>>,
    pub node_directions: NodeDirections,
    pub meshes: Vec<FsiMesh>,
    /// Co-simulation step (required), end time (-1 for none) and gravity.
    pub step: f64,
    pub end_time: f64,
    pub gravity: Vec3,
    pub frame_acceleration: Option<FrameAcceleration>,
    pub output: OutputSettings,
    pub visual: VisualSettings,
    /// Keys of the wrapper that the C++ parser never reads.
    pub ignored: Vec<String>,
    /// Replaced values and warnings for unmatched SPH mesh names in compiled mode.
    pub notes: Vec<String>,
}

pub(super) fn missing(path: &str) -> YamlError {
    YamlError {
        path: path.into(),
        message: "file not found".into(),
    }
}

// Join a name to the folder of another name, as `GetReferenceDirectory() + "/" + name`.
fn sibling(of: &str, name: &str) -> String {
    match of.rfind('/') {
        Some(i) => format!("{}/{name}", &of[..i]),
        None => name.to_owned(),
    }
}

/// `ChParserCfdYAML::ReadFluidSystemType`: the `type` of a fluid file, without a version check.
pub fn read_fluid_type(label: &str, text: &str) -> Res<FluidType> {
    let root = tree(text).ok_or_else(|| YamlError {
        path: label.into(),
        message: "malformed or unsupported YAML".into(),
    })?;
    let ctx = Context::new();
    let at = At::root(&root, label, &ctx);
    match at.opt("type").map(|t| t.upper()).transpose()?.as_deref() {
        Some("SPH") => Ok(FluidType::Sph),
        Some("TDPF") => Ok(FluidType::Tdpf),
        _ => Err(at.error("not a known fluid YAML specification")),
    }
}

impl FsiDescription {
    /// `ChParserFsiYAML(file)`: read the wrapper `text`, then the multibody wrapper with its
    /// model and solver files and the type of the fluid file through `read`, by names
    /// relative to the folder of the wrapper. `reference` is that folder and `exists`
    /// answers for mesh files. For rigid SPH meshes, `read` supplies the OBJ text by
    /// the same resolved name. Missing contents are diagnosed when building the system.
    pub fn load(
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<Self> {
        Self::load_with(text, read, reference, exists, ReadOptions::default())
    }

    /// [`FsiDescription::load`] with the options of the fluid readers.
    pub fn load_with(
        text: &str,
        read: &dyn Fn(&str) -> Option<String>,
        reference: &str,
        exists: &dyn Fn(&str) -> bool,
        options: ReadOptions,
    ) -> Res<Self> {
        let mut holder = MbsDescription::default();
        let mut out = None;
        holder.document("fsi", text, |_, a| {
            if a.must("type")?.upper()? != "FSI" {
                return Err(a.error("the file is not of type FSI"));
            }
            let mbs_file = a.must("mbs")?.string()?;
            let fluid_file = a.must("fluid")?.string()?;
            let mbs_text = read(&mbs_file).ok_or_else(|| missing(&mbs_file))?;
            let mbs = MbsDescription::load(
                &mbs_text,
                &|name| read(&sibling(&mbs_file, name)),
                sibling(&format!("{reference}/{mbs_file}"), "").trim_end_matches('/'),
                &|name| exists(name),
            )?;
            let fluid_text = read(&fluid_file).ok_or_else(|| missing(&fluid_file))?;
            let fluid_read = |name: &str| read(&sibling(&fluid_file, name));
            let fluid_model = FluidModel::load(&fluid_file, &fluid_text, &fluid_read, options)?;
            let fluid = fluid_model.kind();
            let mut d = Self {
                name: "model".into(),
                use_degrees: true,
                files: FileHandler::default(),
                mbs_file,
                fluid_file,
                fluid,
                fluid_model,
                mbs,
                bodies: Vec::new(),
                rigid_mesh_files: BTreeMap::new(),
                node_directions: NodeDirections::None,
                meshes: Vec::new(),
                step: 0.,
                end_time: -1.,
                gravity: Vec3::new(0., 0., -9.8),
                frame_acceleration: None,
                output: OutputSettings::default(),
                visual: VisualSettings::default(),
                ignored: Vec::new(),
                notes: Vec::new(),
            };
            d.read_fsi(&a.must("fsi")?, reference, exists)?;
            if d.fluid == FluidType::Sph {
                for (_, geometry) in &d.bodies {
                    for mesh in &geometry.coll_meshes {
                        if !d.rigid_mesh_files.contains_key(&mesh.filename) {
                            if let Some(obj) = read(&mesh.filename) {
                                d.rigid_mesh_files
                                    .insert(mesh.filename.clone(), Arc::from(obj));
                            }
                        }
                    }
                }
            }
            // ChParserYAML::LoadSimData, then the simulation block.
            if let Some(v) = a.opt("output") {
                d.output = OutputSettings::read(&v)?;
            }
            if let Some(v) = a.opt("visualization") {
                d.visual = VisualSettings::read(&v)?;
            }
            let sim = a.must("simulation")?;
            d.step = sim.must("time_step")?.f64()?;
            if let Some(v) = sim.opt("end_time") {
                d.end_time = v.f64()?;
            }
            if let Some(v) = sim.opt("gravity") {
                d.gravity = read_vec3(&v)?;
            }
            d.frame_acceleration = read_frame_acceleration(&sim)?;
            out = Some(d);
            Ok(())
        })?;
        let mut d = out.ok_or_else(|| missing("fsi"))?;
        d.ignored = holder.ignored;
        d.notes = holder.notes;
        // Preserve the declarations (including order) for inspection. Resolve names
        // against the actual model again when registering the surfaces.
        if options.compiled_quirks
            && d.fluid == FluidType::Sph
            && d.node_directions != NodeDirections::Exact
        {
            for mesh in &d.meshes {
                if !d.mbs.fea_beams.iter().any(|(name, _)| *name == mesh.name) {
                    d.notes.push(format!(
                        "No FEA mesh with name '{}' was found. Ignoring.",
                        mesh.name
                    ));
                }
            }
        }
        Ok(d)
    }

    // `LoadFsiData`.
    fn read_fsi(&mut self, a: &At, reference: &str, exists: &dyn Fn(&str) -> bool) -> Res<()> {
        if let Some(v) = a.opt("name") {
            self.name = v.string()?;
        }
        if let Some(v) = a.opt("angle_degrees") {
            self.use_degrees = v.bool()?;
        }
        self.files = FileHandler::read(a)?;
        if let Some(list) = a.opt("fsi_bodies") {
            if !list.is_seq() {
                return Err(list.error("fsi_bodies must be a sequence"));
            }
            let ctx = GeometryContext {
                degrees: self.use_degrees,
                files: &self.files,
                reference,
                exists,
            };
            for b in list.items()? {
                let name = b.must("name")?.string()?;
                let geometry = read_collision_geometry(&b.must("shapes")?, &ctx)?;
                self.bodies.push((name, geometry));
            }
        }
        if let Some(v) = a.opt("node_directions") {
            self.node_directions = match v.upper()?.as_str() {
                "NONE" => NodeDirections::None,
                "AVERAGE" => NodeDirections::Average,
                "EXACT" => NodeDirections::Exact,
                _ => return Err(v.error("unknown FEA node directions mode")),
            };
        }
        if let Some(list) = a.opt("fsi_meshes") {
            if !list.is_seq() {
                return Err(list.error("fsi_meshes must be a sequence"));
            }
            for m in list.items()? {
                let mut mesh = FsiMesh {
                    name: m.must("name")?.string()?,
                    bce_pattern_1d: "FULL".into(),
                    bce_pattern_2d: "CENTERED".into(),
                    remove_center: false,
                    check_embedded: true,
                };
                if let Some(v) = m.opt("bce_pattern_1D") {
                    mesh.bce_pattern_1d = v.upper()?;
                }
                if let Some(v) = m.opt("bce_pattern_2D") {
                    mesh.bce_pattern_2d = v.upper()?;
                }
                if let Some(v) = m.opt("remove_center") {
                    mesh.remove_center = v.bool()?;
                }
                if let Some(v) = m.opt("check_embedded") {
                    mesh.check_embedded = v.bool()?;
                }
                if !matches!(mesh.bce_pattern_1d.as_str(), "FULL" | "STAR") {
                    return Err(m.error("unknown 1-D BCE pattern"));
                }
                if !matches!(
                    mesh.bce_pattern_2d.as_str(),
                    "CENTERED" | "OUTWARD" | "INWARD"
                ) {
                    return Err(m.error("unknown 2-D BCE pattern"));
                }
                self.meshes.push(mesh);
            }
        }
        Ok(())
    }

    /// The values as `path,value` rows, in the layout of the C++ reference table.
    pub fn rows(&self) -> Rows {
        let mut out = Rows::default();
        out.text("fsi.name", &self.name);
        out.flag("fsi.use_degrees", self.use_degrees);
        self.files.rows("fsi.files", &mut out);
        out.text("fsi.mbs.name", &self.mbs.name);
        out.text("fsi.fluid_type", self.fluid.name());
        out.text("fsi.node_directions", self.node_directions.name());
        for (i, (name, g)) in self.bodies.iter().enumerate() {
            out.text(&format!("fsi.bodies[{i}].name"), name);
            g.rows(&format!("fsi.bodies[{i}].geometry"), &mut out);
        }
        for (i, m) in self.meshes.iter().enumerate() {
            let p = format!("fsi.meshes[{i}]");
            out.text(&format!("{p}.name"), &m.name);
            out.text(&format!("{p}.bce_pattern_1D"), &m.bce_pattern_1d);
            out.text(&format!("{p}.bce_pattern_2D"), &m.bce_pattern_2d);
            out.flag(&format!("{p}.remove_center"), m.remove_center);
            out.flag(&format!("{p}.check_embedded"), m.check_embedded);
        }
        out.num("fsi.sim.step", self.step);
        out.num("fsi.sim.end_time", self.end_time);
        out.vec3("fsi.sim.gravity", self.gravity);
        out.flag(
            "fsi.sim.has_frame_acceleration",
            self.frame_acceleration.is_some(),
        );
        if let Some(f) = &self.frame_acceleration {
            out.vec3("fsi.sim.frame_acceleration.direction", f.direction);
            f.function
                .rows("fsi.sim.frame_acceleration.function", &mut out);
        }
        self.visual.rows("fsi.visual", &mut out);
        self.output.rows("fsi.output", &mut out);
        out
    }
}

/// The `h5_file` of the hydrodynamic data that [`HeaveModel::sphere_5m`] embeds.
pub const SPHERE_5M_H5: &str = "fsi-tdpf/sphere_5.0/sphere.h5";

/// The gravity (m/s²) of `simulation_parameters/g` in [`SPHERE_5M_H5`], with which
/// [`HeaveModel::sphere_5m`] scales its hydrostatic and excitation coefficients.
pub const SPHERE_5M_GRAVITY: f64 = 9.81;

/// The coupled SPH system of an FSI wrapper ([`FsiDescription::sph_system`]).
#[derive(Clone, Debug)]
pub struct SphFsi {
    pub fsi: crate::fsi::FsiSystem,
    pub system: crate::physics::System,
    /// The fixed body of the boundary markers (`m_ground`).
    pub ground: usize,
    /// Name and multibody index of each FSI body, in the order of the fluid bodies.
    pub bodies: Vec<(String, usize)>,
    /// The particles removed for each FSI body.
    pub removed: Vec<usize>,
    /// The co-simulation step (s).
    pub step: f64,
}

impl SphFsi {
    /// Absolute rotation of the declared COM frame, by multibody index.
    /// The mechanical solver keeps principal axes internally for inertia products.
    pub fn com_rotation(&self, id: usize) -> Option<Quat> {
        let body = self.system.body(id)?;
        Some(match self.fsi.yaml_com.get(id) {
            Some(Some(rot)) => body.reference_moving_frame().frame.rotation * *rot,
            _ => body.orientation,
        })
    }

    /// Set a CONTROLLER motor by name at the current multibody time. Its setpoint and
    /// derivatives are held until the next call, including across fractional substeps.
    /// Unknown or prescribed motors and invalid commands return None without changing the state.
    pub fn set_actuation(&mut self, name: &str, value: f64) -> Option<()> {
        Rc::make_mut(&mut self.fsi.yaml_motors)
            .iter_mut()
            .find(|m| m.name == name)?
            .set_actuation(value, self.system.time())
    }

    /// Set a named force or torque on the installed model, in the frame specified by
    /// `local_load`. The value persists across exchanges until replaced.
    pub fn set_load(&mut self, name: &str, value: Vec3) -> Option<()> {
        if !value.is_finite() {
            return None;
        }
        let c = Rc::make_mut(&mut self.fsi.yaml_loads)
            .iter_mut()
            .find(|c| c.name == name)?;
        c.value = value;
        Some(())
    }
}

impl FsiDescription {
    /// `ChParserFsiYAML::CreateFsiSystem` for an SPH fluid with rigid bodies: the multibody
    /// model of [`super::build::Model`] under the gravity of the wrapper, the problem of
    /// [`crate::sph::problem::Problem::from_description`] with the configuration of
    /// [`crate::sph::run::Config::from_description`] (fluid gravity from the wrapper, as
    /// `problemSPH->SetGravitationalAcceleration`), each body of the multibody model whose name
    /// is an FSI body (`FindBodiesByName`) with its spheres, boxes, cylinders, closed OBJ meshes and
    /// the embedded check, and the coupling of [`crate::sph::problem::Problem::build_fsi`] with
    /// the fluid step of the SPH file. Disjoint ANCF cables support FULL or STAR with optional center removal,
    /// optional embedded checks and NONE or AVERAGE node directions. Beams left out of
    /// `fsi_meshes` participate only in the multibody solve. Refused: a TDPF fluid, other FSI meshes,
    /// and hull shapes of an FSI body. The untransformed mesh origin must lie inside the solid. Set external commands on the returned [`SphFsi`].
    /// Prescribed motors follow their functions at the beginning of every multibody substep.
    /// Unmatched mesh names are errors here. For C++ warning-and-skip
    /// behavior use [`super::fluid::FsiParser::new`] with `compiled_quirks`.
    pub fn sph_system(&self) -> Result<SphFsi, BuildError> {
        self.sph_system_with(ReadOptions::default())
    }

    /// As [`Self::sph_system`], with C++ missing-name handling when
    /// `compiled_quirks` is set. Use the same options in [`Self::load_with`]
    /// to collect the warnings in [`Self::notes`]. Duplicate bindings to an
    /// existing cable and overlapping nodes remain errors in both modes.
    pub(crate) fn sph_system_with(&self, options: ReadOptions) -> Result<SphFsi, BuildError> {
        self.sph_system_of(None, options)
    }

    fn cable_solver(&self) -> Option<crate::linear::IterativeLsOptions> {
        use super::description::{IntegratorType, SolverType};
        use crate::linear::{IterativeLsMethod, IterativeLsOptions};
        let mbs = &self.mbs;
        if self.fluid != FluidType::Sph
            || mbs.fea_beams.is_empty()
            || mbs.sim.integrator.kind != IntegratorType::EulerImplicitLinearized
        {
            return None;
        }
        let solver = &mbs.sim.solver;
        let method = match solver.kind {
            SolverType::Minres => IterativeLsMethod::Minres,
            SolverType::Gmres => IterativeLsMethod::Gmres,
            _ => return None,
        };
        Some(IterativeLsOptions {
            method,
            max_iterations: Some(solver.max_iterations as usize),
            tolerance: (solver.tolerance != 0.).then_some(solver.tolerance),
            precondition: solver.enable_diagonal_preconditioner,
            warm_start: solver.warm_start,
            ..Default::default()
        })
    }

    // ChParserFsiYAML applies only the outer frame to the coupled phases.
    // Keep the nested setting for inspection and standalone participant use.
    pub(super) fn coupled_mbs(&self) -> MbsDescription {
        let mut mbs = self.mbs.clone();
        mbs.sim.frame_acceleration = None;
        // Build the joined mesh layout without enabling the rigid Krylov
        // path. sph_system_of sets the requested solver before any step.
        if self.cable_solver().is_some() {
            mbs.sim.solver.kind = super::description::SolverType::SparseLu;
        }
        mbs
    }

    /// [`FsiDescription::sph_system`] on a built multibody model of the wrapper, or on a new one.
    pub(super) fn sph_system_of(
        &self,
        model: Option<&Model>,
        options: ReadOptions,
    ) -> Result<SphFsi, BuildError> {
        use crate::sph::problem::{BodyMesh, Problem, RigidBody, Shape};
        use crate::sph::run::Config;
        let f = &self.fluid_file;
        let FluidModel::Sph(d) = &self.fluid_model else {
            return fluid_refusal(f, "not an SPH fluid");
        };
        if !self.meshes.is_empty() && self.node_directions == NodeDirections::Exact {
            return fluid_refusal(f, "FSI meshes require NONE or AVERAGE node directions");
        }
        if !(self.step.is_finite() && self.step > 0.) {
            return fluid_refusal(f, "the co-simulation step must be positive");
        }
        let built;
        let model = match model {
            Some(model) => model,
            None => {
                built = Model::build(self.coupled_mbs(), crate::math::Frame::IDENTITY, "")?;
                &built
            }
        };
        for motor in &model.motors {
            if motor.function != super::utils::FunctionSpec::Controller
                && super::build::sample_function(&motor.function, 0.).is_none()
            {
                return super::build::refuse(
                    Part::Motor,
                    &motor.name,
                    "FSI needs a prescribed function with a finite value and rate at t=0",
                );
            }
        }
        let mut system = model.system().clone();
        if let Some(options) = self.cable_solver() {
            if options.warm_start
                || options
                    .max_iterations
                    .is_none_or(|n| !(1..=crate::linear::ITERATIVE_LS_MAX_ITERATIONS).contains(&n))
                || options.tolerance.is_some_and(|t| !t.is_finite() || t < 0.)
                || system.set_mesh_krylov(options).is_none()
            {
                return super::build::refuse(Part::Solver, self.mbs.sim.solver.kind.name(), "SPH cables require a cold start, 1..=100000 iterations and finite nonnegative tolerance");
            }
        }
        system.gravity = self.gravity;
        let problem_error = |e: crate::sph::problem::Error| BuildError {
            part: Part::Fluid,
            name: f.clone(),
            reason: format!("{e:?}"),
        };
        let (mut problem, mut props) =
            Problem::from_coupled_description(d).map_err(problem_error)?;
        // The fluid has the gravity of the wrapper before its particles get their pressure
        // (ChParserFsiYAML.cpp:230 comes before Initialize, line 264).
        props.gravity = self.gravity;
        let mut config = Config::from_description(d, &props).map_err(problem_error)?;
        config.gravity = self.gravity;
        let mut rigid = Vec::new();
        let mut names = Vec::new();
        if let Some((name, _)) = self.bodies.iter().find(|(_, g)| !g.coll_hulls.is_empty()) {
            return fluid_refusal(name, "hull shapes are not supported");
        }
        let mut assets = BTreeMap::new();
        for (name, g) in &self.bodies {
            let mut meshes = Vec::new();
            for m in &g.coll_meshes {
                let asset = match assets.entry(&m.filename) {
                    std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
                    std::collections::btree_map::Entry::Vacant(e) => {
                        let Some(text) = self.rigid_mesh_files.get(&m.filename) else {
                            return fluid_refusal(
                                name,
                                format!("missing rigid mesh {}", m.filename),
                            );
                        };
                        let Ok(obj) = crate::surface::ConnectedAsset::from_obj(text, true, true)
                        else {
                            return fluid_refusal(
                                name,
                                format!("invalid rigid mesh {}", m.filename),
                            );
                        };
                        if obj.mesh.faces().is_empty()
                            || crate::surface::edge_faces(obj.mesh.faces())
                                .values()
                                .any(|f| f.len() != 2)
                        {
                            return fluid_refusal(
                                name,
                                "rigid mesh must be a closed triangle surface",
                            );
                        }
                        e.insert(obj.mesh)
                    }
                };
                // TrimeshShape transforms the default interior point (the OBJ origin)
                // with the vertices. The sweep radius plays no part in BCE generation.
                let Some(mesh) = BodyMesh::new(
                    asset.vertices(),
                    asset.faces(),
                    Vec3::ZERO,
                    m.scale,
                    crate::math::Frame::new(m.pos, m.rot),
                ) else {
                    return fluid_refusal(name, "invalid rigid mesh transform");
                };
                meshes.push(mesh);
            }
            let mut shapes: Vec<Shape> = g
                .coll_spheres
                .iter()
                .map(|s| Shape::Sphere {
                    center: s.pos,
                    radius: s.radius,
                })
                .collect();
            shapes.extend(g.coll_boxes.iter().map(|b| Shape::Box {
                center: b.pos,
                rot: b.rot,
                dims: b.dims,
            }));
            shapes.extend(g.coll_cylinders.iter().map(|c| Shape::Cylinder {
                center: c.pos,
                rot: c.rot,
                radius: c.radius,
                length: c.length,
            }));
            for (id, _) in model
                .body_names
                .iter()
                .enumerate()
                .filter(|(_, n)| *n == name)
            {
                // ChParserMbsYAML sets COM rates even on a fixed body. It has
                // no active coordinates, but the fluid samples these rates at
                // every exchange, including the first marker initialization.
                let Some(body) = system.body_mut(id) else {
                    return fluid_refusal(name, "missing multibody system body");
                };
                if body.fixed {
                    let spec = &self.mbs.bodies[id].1;
                    body.velocity = spec.lin_vel;
                    body.angular_velocity = body.orientation.rotate(spec.ang_vel);
                    if !body.velocity.is_finite() || !body.angular_velocity.is_finite() {
                        return fluid_refusal(name, "invalid fixed body velocity");
                    }
                }
                // Problem indexes mesh ownership by FSI registration order, not the MBS body id.
                for mesh in &meshes {
                    problem.add_body_mesh(rigid.len(), mesh.clone());
                }
                rigid.push(RigidBody {
                    id,
                    shapes: shapes.clone(),
                    check_embedded: true,
                });
                names.push((name.clone(), id));
            }
        }
        // ChParserFsiYAML registers only the named meshes. Other beams remain
        // in the multibody solve without BCE markers or fluid accumulators.
        let mut bindings = Vec::new();
        let mut positions = std::collections::BTreeSet::new();
        for mesh in &self.meshes {
            use crate::bce::CablePattern;
            use crate::fsi::{FsiMesh1D, FsiSystem};
            use crate::sph::problem::FeaSurface;

            let Some((name, id)) = model.meshes.iter().find(|(name, _)| *name == mesh.name) else {
                if options.compiled_quirks {
                    continue;
                }
                return fluid_refusal(&mesh.name, "FSI meshes require a matching ANCF cable");
            };
            let Some(surface) = FsiSystem::cable_surface(&system, *id) else {
                return fluid_refusal(name, "FSI meshes require a matching ANCF cable");
            };
            if bindings.iter().any(|(_, used, _, _)| used == id) {
                return fluid_refusal(name, "FSI meshes require distinct ANCF cables");
            }
            for node in surface.nodes() {
                let bits = |x: f64| if x == 0. { 0 } else { x.to_bits() };
                if !positions.insert([node.pos.x, node.pos.y, node.pos.z].map(bits)) {
                    return fluid_refusal(name, "FSI meshes with overlapping cable nodes");
                }
            }
            let pattern = match mesh.bce_pattern_1d.as_str() {
                "FULL" => CablePattern::Full,
                "STAR" => CablePattern::Star,
                _ => return fluid_refusal(name, "unknown 1-D BCE pattern"),
            };
            // ProcessFeaMesh1D includes the central markers for pruning, even if
            // the live FSI surface omits them.
            if mesh.check_embedded {
                problem.checked_cables.push(FeaSurface::from_segments(
                    &FsiMesh1D::segments(&surface),
                    pattern,
                    self.node_directions == NodeDirections::Average,
                ));
            }
            bindings.push((mesh, *id, surface, pattern));
        }
        let mut s = problem
            .build_fsi(&mut system, &rigid, &props, config, d.time_step)
            .map_err(problem_error)?;
        for (mesh, id, surface, pattern) in bindings {
            // Match UseNodeDirections before AddFeaMesh so both the initial marker
            // layout and subsequent exchanges use the same segment interpolation.
            if self.node_directions == NodeDirections::Average && s.fsi.nodes().is_empty() {
                s.fsi
                    .use_node_directions(&system, self.node_directions)
                    .map_err(|_| BuildError {
                        part: Part::Fluid,
                        name: mesh.name.clone(),
                        reason: "invalid cable node directions".into(),
                    })?;
            }
            s.fsi
                .fluid_mut()
                .set_bce_pattern_1d(pattern, mesh.remove_center);
            if s.fsi.bind_cable(&mut system, id, &surface).is_none() {
                return fluid_refusal(
                    &mesh.name,
                    "FSI meshes require an ANCF cable within the SPH marker limits",
                );
            }
        }
        s.fsi.yaml_motors = Rc::from(model.motors.as_slice());
        s.fsi.yaml_loads = Rc::from(model.controllers.as_slice());
        if self
            .mbs
            .bodies
            .iter()
            .any(|(_, b)| b.inertia_products != Vec3::ZERO)
        {
            s.fsi.yaml_com = self
                .mbs
                .bodies
                .iter()
                .map(|(_, b)| (b.inertia_products != Vec3::ZERO).then_some(b.com.rotation))
                .collect();
        }
        // ChParserFsiYAML applies the frame after the initial fluid pressure is set.
        if let Some(frame) = &self.frame_acceleration {
            let spec = frame.function.clone();
            if super::build::sample_function(&spec, 0.).is_none() {
                return fluid_refusal(f, "invalid frame acceleration function");
            }
            let value = move |t: f64| {
                super::build::sample_function(&spec, t).map_or(f64::NAN, |sample| sample[0])
            };
            let Some(frame) = CoupledFrame::new(frame.direction, Rc::new(value)) else {
                return fluid_refusal(f, "invalid frame acceleration direction");
            };
            s.fsi.set_frame_acceleration(Some(frame));
        }
        Ok(SphFsi {
            fsi: s.fsi,
            system,
            ground: s.ground,
            bodies: names,
            removed: s.removed,
            step: self.step,
        })
    }
}

pub(super) fn fluid_refusal<T>(name: &str, reason: impl Into<String>) -> Result<T, BuildError> {
    Err(BuildError {
        part: Part::Fluid,
        name: name.into(),
        reason: reason.into(),
    })
}

impl FsiDescription {
    /// The settings of the one-axis heave model ([`Heave`]) that a TDPF wrapper describes:
    /// one FSI body of the multibody model, guided along Z by a prismatic joint to a fixed
    /// body, optionally with a linear TSDA damper along Z, in still water or a regular wave
    /// of heading 0 from the hydrodynamic file of [`SPHERE_5M_H5`]. Position (m) and
    /// velocity (m/s) are those of the center of mass, gravity (m/s²) that of the wrapper,
    /// which also scales the hydrostatic loads (see [`FsiDescription::heave_model`]). The
    /// body is stepped with the co-simulation step `step` of the wrapper, as
    /// `ChFsiSystem::DoStepDynamics` advances the multibody system by one step of that
    /// size; the integrator of the multibody solver file is not represented. These are
    /// refused: another hydrodynamic file, reference points, a water depth, irregular
    /// waves, radiation or excitation settings other than the unprocessed RIRF convolution
    /// and the Cartesian frequency-domain excitation, FSI meshes, a frame acceleration, a
    /// gravity that is not vertical and downward, a co-simulation step that is not positive,
    /// a rotated FSI body, an initial velocity across Z or an initial angular velocity, and
    /// every other multibody part.
    pub fn heave_config(&self) -> Result<HeaveConfig, BuildError> {
        let FluidModel::Tdpf(t) = &self.fluid_model else {
            return fluid_refusal(&self.fluid_file, "not a TDPF fluid");
        };
        let f = &self.fluid_file;
        if t.h5_file != SPHERE_5M_H5 {
            return fluid_refusal(f, format!("only {SPHERE_5M_H5} is embedded"));
        }
        if !t.h5_reference_points.is_empty() {
            return fluid_refusal(f, "reference points are not supported");
        }
        let s = &t.sea_state;
        if !matches!(s.kind.as_str(), "none" | "regular") || s.direction_deg != 0. || s.depth != 0.
        {
            return fluid_refusal(
                f,
                "only still water or a regular wave of heading 0 at the file depth",
            );
        }
        let r = &t.radiation;
        if r.method != RadiationMethod::RirfConvolution
            || r.truncation_time != 0.
            || r.smoothing_type != "none"
            || r.taper_enabled
        {
            return fluid_refusal(f, "only the unprocessed RIRF convolution is supported");
        }
        if t.excitation_method == ExcitationMethod::IrfConvolution
            || t.excitation_interpolation != ExcitationInterpolation::Cartesian
        {
            return fluid_refusal(
                f,
                "only the Cartesian frequency-domain excitation is supported",
            );
        }
        if !self.meshes.is_empty() || self.frame_acceleration.is_some() {
            return fluid_refusal(
                f,
                "FSI meshes and a frame acceleration are not supported with TDPF",
            );
        }
        let g = self.gravity;
        if g.x != 0. || g.y != 0. || g.z > 0. || !g.z.is_finite() {
            return fluid_refusal("gravity", "gravity must be vertical and downward");
        }
        if !(self.step > 0. && self.step.is_finite()) {
            return fluid_refusal("time_step", "the co-simulation step must be positive");
        }
        let m = &self.mbs;
        let [(name, _)] = self.bodies.as_slice() else {
            return fluid_refusal("fsi_bodies", "exactly one FSI body is needed");
        };
        let refuse = |part: Part, what: &str, reason: &str| -> Result<HeaveConfig, BuildError> {
            Err(BuildError {
                part,
                name: what.into(),
                reason: reason.into(),
            })
        };
        let Some((_, body)) = m.bodies.iter().find(|(n, _)| n == name) else {
            return refuse(Part::Body, name, "no multibody body of that name");
        };
        if body.rot.rotate(Vec3::X) != Vec3::X
            || body.rot.rotate(Vec3::Y) != Vec3::Y
            || body.lin_vel.x != 0.
            || body.lin_vel.y != 0.
            || body.ang_vel != Vec3::ZERO
        {
            return refuse(
                Part::Body,
                name,
                "the FSI body must start unrotated and move along Z only",
            );
        }
        let fixed = |n: &str| m.bodies.iter().any(|(b, d)| b == n && d.fixed);
        if body.fixed || m.bodies.iter().any(|(n, d)| n != name && !d.fixed) {
            return refuse(
                Part::Body,
                name,
                "the FSI body must be the only moving body",
            );
        }
        let other = |a: &str, b: &str| (a == name && fixed(b)) || (b == name && fixed(a));
        let guided = m.joints.iter().all(|(_, j)| {
            let z = j.frame.rotation.rotate(Vec3::Z);
            j.kind == JointType::Prismatic
                && j.bushing.is_none()
                && other(&j.body1, &j.body2)
                && z.x == 0.
                && z.y == 0.
        });
        if m.joints.len() != 1 || !guided {
            return refuse(
                Part::Joint,
                name,
                "one prismatic joint along Z to a fixed body is needed",
            );
        }
        if !(m.constraints.is_empty()
            && m.rsdas.is_empty()
            && m.body_loads.is_empty()
            && m.load_controllers.is_empty()
            && m.motors.is_empty()
            && m.fea_beams.is_empty())
            || m.tsdas.len() > 1
        {
            return refuse(
                Part::Body,
                name,
                "the heave model has no other multibody parts",
            );
        }
        let mut damping = 0.;
        if let Some((tname, tsda)) = m.tsdas.first() {
            let (k, c, preload) = match tsda.force {
                Some(TsdaForce::LinearSpringDamper { k, c, preload }) => (k, c, preload),
                Some(TsdaForce::LinearDamper { c }) => (0., c, 0.),
                _ => return refuse(Part::Tsda, tname, "only a linear damper is supported"),
            };
            let d = tsda.point2 - tsda.point1;
            if k != 0.
                || preload != 0.
                || tsda.stops.is_some()
                || !other(&tsda.body1, &tsda.body2)
                || d.x != 0.
                || d.y != 0.
                || d.z == 0.
            {
                return refuse(
                    Part::Tsda,
                    tname,
                    "only a vertical damper to a fixed body is supported",
                );
            }
            damping = c;
        }
        let com = body.pos + body.rot.rotate(body.com.position);
        let config = HeaveConfig {
            mass: body.mass,
            gravity: self.gravity.z,
            position: com.z,
            velocity: body.lin_vel.z,
            damping,
            amplitude: if s.kind == "regular" { s.amplitude } else { 0. },
            period: if s.kind == "regular" {
                TAU / s.omega
            } else {
                1.
            },
            phase: s.phase_rad,
            ramp_duration: t.ramp_duration,
        };
        Ok(config)
    }

    /// The hydrodynamic data of [`SPHERE_5M_H5`] under the gravity of the wrapper. The FSI
    /// parser passes its gravity to `ChFsiFluidSystemTDPF`, whose model builder gives it to
    /// the SEA-Stack `HydrostaticsComponent`: the buoyancy is `rho (-g) V` and the
    /// stiffness `rho |g| A`. The excitation keeps the `rho g` of the HDF5 file
    /// ([`SPHERE_5M_GRAVITY`]), which the HDF5 reader applies, and the wave keeps the
    /// gravity of the file. Both loads therefore scale by `-g_z / 9.81` here.
    pub fn heave_model(&self) -> Result<HeaveModel, BuildError> {
        let config = self.heave_config()?;
        let scale = -config.gravity / SPHERE_5M_GRAVITY;
        let mut model = HeaveModel::sphere_5m();
        model.buoyancy *= scale;
        model.stiffness *= scale;
        Ok(model)
    }

    /// The running heave model of [`FsiDescription::heave_config`] and
    /// [`FsiDescription::heave_model`]; step it with [`FsiDescription::step`] (s).
    pub fn heave(&self) -> Result<Heave, BuildError> {
        let config = self.heave_config()?;
        Heave::new(self.heave_model()?, config).ok_or_else(|| BuildError {
            part: Part::Fluid,
            name: self.fluid_file.clone(),
            reason: "invalid heave settings".into(),
        })
    }
}
