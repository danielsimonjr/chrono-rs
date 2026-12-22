//! Typed description of a Chrono FSI YAML wrapper: `ChParserFsiYAML::LoadFile`,
//! `LoadFsiData` and `LoadSimData`, with the fluid type of `ChParserCfdYAML`.
//!
//! The wrapper names a multibody wrapper, read here into an [`MbsDescription`], and a
//! fluid file, read by its own reader into a [`FluidModel`] ([`SphDescription`] or
//! [`TdpfDescription`]), as `ChParserFsiYAML::LoadFile` constructs a `ChParserSphYAML` or
//! a `ChParserTdpfYAML`. FSI bodies keep their collision shapes, FSI meshes their BCE
//! settings. Times are in seconds, gravity in m/s².
use super::description::{read_frame_acceleration, FrameAcceleration, MbsDescription};
use super::sph::{ReadOptions, SphDescription};
use super::syntax::{tree, At, Context, YamlError};
use super::tdpf::TdpfDescription;
use super::utils::{
    read_collision_geometry, read_vec3, BodyGeometry, FileHandler, GeometryContext, OutputSettings,
    Res, Rows, VisualSettings,
};
use crate::math::Vec3;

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
    /// Values that the C++ parser replaces without a message.
    pub notes: Vec<String>,
}

fn missing(path: &str) -> YamlError {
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
    /// answers for mesh files.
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
            let fluid = read_fluid_type(&fluid_file, &fluid_text)?;
            let fluid_read = |name: &str| read(&sibling(&fluid_file, name));
            let fluid_model = match fluid {
                FluidType::Sph => FluidModel::Sph(Box::new(SphDescription::load(
                    &fluid_file,
                    &fluid_text,
                    &fluid_read,
                    options,
                )?)),
                FluidType::Tdpf => FluidModel::Tdpf(Box::new(TdpfDescription::load(
                    &fluid_file,
                    &fluid_text,
                    &fluid_read,
                    options,
                )?)),
            };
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
