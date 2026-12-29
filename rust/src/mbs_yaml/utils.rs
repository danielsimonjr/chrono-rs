//! Shared readers of the YAML parsers: the port of `ChUtilsYAML`, the
//! visualization and output settings, and the flat listing that the tests compare.
//!
//! Every reader gives a plain description of the values in the file, in SI units.
//! Angles stay in degrees until the C++ converts them. Files that a description
//! names are only named here: the caller opens them.
use super::syntax::{At, YamlError};
use crate::basis::Basis3;
use crate::math::{Frame, Quat, Vec3};
use crate::mbd_matrix::Matrix33;

pub type Res<T> = Result<T, YamlError>;

const DEG_TO_RAD: f64 = std::f64::consts::PI / 180.;

/// Flat `path = value` listing of a description. Numbers keep every digit.
#[derive(Default, Debug, Clone, PartialEq)]
pub struct Rows(pub Vec<(String, String)>);

impl Rows {
    pub fn text(&mut self, path: &str, value: &str) {
        self.0.push((path.to_owned(), value.to_owned()));
    }
    pub fn num(&mut self, path: &str, value: f64) {
        self.text(path, &format!("{value:?}"));
    }
    pub fn flag(&mut self, path: &str, value: bool) {
        self.text(path, if value { "1" } else { "0" });
    }
    pub fn vec3(&mut self, path: &str, v: Vec3) {
        for (axis, x) in ["x", "y", "z"].iter().zip([v.x, v.y, v.z]) {
            self.num(&format!("{path}.{axis}"), x);
        }
    }
    pub fn quat(&mut self, path: &str, q: Quat) {
        for (axis, x) in ["w", "x", "y", "z"].iter().zip([q.w, q.x, q.y, q.z]) {
            self.num(&format!("{path}.{axis}"), x);
        }
    }
    pub fn frame(&mut self, path: &str, f: Frame) {
        self.vec3(&format!("{path}.pos"), f.position);
        self.quat(&format!("{path}.rot"), f.rotation);
    }
    pub fn pairs(&mut self, path: &str, data: &[[f64; 2]]) {
        self.num(&format!("{path}.n"), data.len() as f64);
        for (i, [x, y]) in data.iter().enumerate() {
            self.num(&format!("{path}.{i}.x"), *x);
            self.num(&format!("{path}.{i}.y"), *y);
        }
    }
    pub fn list(&mut self, path: &str, data: &[f64]) {
        self.num(&format!("{path}.n"), data.len() as f64);
        for (i, x) in data.iter().enumerate() {
            self.num(&format!("{path}.{i}"), *x);
        }
    }
}

/// `CheckVersion`: the major and minor number of the file must be those of this tree.
pub fn check_version(a: &At) -> Res<()> {
    let version = a.string()?;
    let (major, rest) = version
        .split_once('.')
        .filter(|(_, rest)| !rest.is_empty())
        .ok_or_else(|| a.error("malformed chrono-version"))?;
    let minor = rest.split('.').next().unwrap_or_default();
    if major != "11" || minor != "0" {
        return Err(a.error(format!("unsupported chrono-version {version}")));
    }
    Ok(())
}

/// `ChYamlFileHandler`: how the file names of a model resolve.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FileHandler {
    /// File names are relative to the folder of the YAML file plus `root`.
    pub relative: bool,
    pub root: String,
}

impl Default for FileHandler {
    fn default() -> Self {
        Self {
            relative: true,
            root: ".".into(),
        }
    }
}

impl FileHandler {
    /// `ChYamlFileHandler::Read` of a model node.
    pub fn read(model: &At) -> Res<Self> {
        let Some(path) = model.opt("data_path") else {
            return Ok(Self {
                relative: false,
                root: ".".into(),
            });
        };
        let relative = path.must("type")?.upper()? == "RELATIVE";
        let root = match path.opt("root") {
            Some(root) => root.string()?,
            None => ".".into(),
        };
        Ok(Self { relative, root })
    }

    /// `GetFilename`, with `reference` the folder of the YAML file. The caller checks that the file exists.
    pub fn filename(&self, reference: &str, name: &str) -> String {
        if self.relative {
            format!("{reference}/{}/{name}", self.root)
        } else {
            name.to_owned()
        }
    }

    pub fn rows(&self, path: &str, out: &mut Rows) {
        out.flag(&format!("{path}.relative"), self.relative);
        out.text(&format!("{path}.root"), &self.root);
    }
}

pub fn read_vec3(a: &At) -> Res<Vec3> {
    if !a.is_seq() || a.len() != 3 {
        return Err(a.error("expected a sequence of 3 numbers"));
    }
    let n = |i| a.at(i).ok_or_else(|| a.error("missing item"))?.f64();
    Ok(Vec3::new(n(0)?, n(1)?, n(2)?))
}

pub fn read_vec2(a: &At) -> Res<[f64; 2]> {
    if !a.is_seq() || a.len() != 2 {
        return Err(a.error("expected a sequence of 2 numbers"));
    }
    let n = |i| a.at(i).ok_or_else(|| a.error("missing item"))?.f64();
    Ok([n(0)?, n(1)?])
}

/// `ReadRotation`: Cardan angles (3 items) or a quaternion (4 items, not normalized).
pub fn read_rotation(a: &At, degrees: bool) -> Res<Quat> {
    if !a.is_seq() || !matches!(a.len(), 3 | 4) {
        return Err(a.error("expected 3 Cardan angles or 4 quaternion components"));
    }
    if a.len() == 4 {
        let n = |i| a.at(i).ok_or_else(|| a.error("missing item"))?.f64();
        return Ok(Quat::new(n(0)?, n(1)?, n(2)?, n(3)?));
    }
    let mut angles = read_vec3(a)?;
    if degrees {
        angles *= DEG_TO_RAD;
    }
    // Roll about Z, pitch about Y, yaw about X, in this order.
    Ok(Quat::from_axis_angle(Vec3::Z, angles.x)
        * Quat::from_axis_angle(Vec3::Y, angles.y)
        * Quat::from_axis_angle(Vec3::X, angles.z))
}

// `ChMatrix33::SetFromDirectionAxes` then `GetQuaternion`, with its square root and
// branches: a normalized quaternion of the same matrix can differ in the last digit.
fn quaternion_of(basis: Option<Basis3>) -> Res<Quat> {
    basis
        .and_then(|b| {
            let [x, y, z] = b.axes();
            Matrix33::from_columns(x, y, z).raw_quaternion()
        })
        .ok_or_else(|| YamlError {
            path: String::new(),
            message: "axis has no direction".into(),
        })
}

/// `ChMatrix33::SetFromAxisX` then `GetQuaternion`; a zero axis gives X.
pub fn quat_from_axis_x(axis: Vec3) -> Res<Quat> {
    quaternion_of(Basis3::from_axis_x(axis, None))
}

/// `ChMatrix33::SetFromAxisZ` then `GetQuaternion`.
pub fn quat_from_axis_z(axis: Vec3) -> Res<Quat> {
    quaternion_of(Basis3::from_axis_z(axis, None))
}

pub fn read_color(a: &At) -> Res<[f32; 3]> {
    if !a.is_seq() || a.len() != 3 {
        return Err(a.error("expected a color of 3 numbers"));
    }
    let n = |i| a.at(i).ok_or_else(|| a.error("missing item"))?.f32();
    Ok([n(0)?, n(1)?, n(2)?])
}

/// A function of time as the YAML file specifies it (`ReadFunction`).
#[derive(Clone, Debug, PartialEq)]
pub enum FunctionSpec {
    Constant(f64),
    /// Coefficients from the constant term upward.
    Polynomial(Vec<f64>),
    /// Frequency in Hz and phase in radians.
    Sine {
        amplitude: f64,
        frequency: f64,
        phase: f64,
        shift: f64,
    },
    Ramp {
        intercept: f64,
        slope: f64,
    },
    /// Points ordered by argument.
    Data(Vec<[f64; 2]>),
    /// An external controller sets the value.
    Controller,
    Repeat {
        base: Box<FunctionSpec>,
        start: f64,
        width: f64,
        shift: f64,
    },
}

/// A table of points, ordered by argument as a `std::map`. A repeated argument is an error.
pub fn read_points(a: &At, what: &str) -> Res<Vec<[f64; 2]>> {
    if !a.is_seq() || a.at(0).is_none_or(|row| row.len() != 2) {
        return Err(a.error(format!("{what} must be a sequence of [x, y] rows")));
    }
    let mut points = Vec::new();
    for row in a.items()? {
        let x = row.at(0).ok_or_else(|| row.error("missing x"))?.f64()?;
        let y = row.at(1).ok_or_else(|| row.error("missing y"))?.f64()?;
        if row.len() > 2 {
            row.note("items after the second are ignored");
        }
        points.push([x, y]);
    }
    points.sort_by(|p, q| p[0].total_cmp(&q[0]));
    if points.windows(2).any(|w| w[0][0] == w[1][0]) {
        return Err(a.error("point already exists"));
    }
    Ok(points)
}

pub fn read_function(a: &At, degrees: bool) -> Res<FunctionSpec> {
    let kind = a.must("type")?.upper()?;
    let repeat = match a.opt("repeat") {
        Some(r) => Some((
            r.must("start")?.f64()?,
            r.must("width")?.f64()?,
            r.must("shift")?.f64()?,
        )),
        None => None,
    };
    let number = |key: &str, default: Option<f64>| -> Res<f64> {
        match (a.opt(key), default) {
            (Some(v), _) => v.f64(),
            (None, Some(d)) => Ok(d),
            (None, None) => Err(a.error(format!("missing key '{key}'"))),
        }
    };
    let base = match kind.as_str() {
        "CONSTANT" => FunctionSpec::Constant(a.must("value")?.f64()?),
        "POLYNOMIAL" => FunctionSpec::Polynomial(
            a.must("coefficients")?
                .items()?
                .iter()
                .map(At::f64)
                .collect::<Res<_>>()?,
        ),
        "SINE" => {
            let phase = number("phase", Some(0.))?;
            FunctionSpec::Sine {
                amplitude: number("amplitude", None)?,
                frequency: number("frequency", None)?,
                phase: if degrees { phase * DEG_TO_RAD } else { phase },
                shift: number("shift", Some(0.))?,
            }
        }
        "RAMP" => FunctionSpec::Ramp {
            slope: number("slope", None)?,
            intercept: number("intercept", Some(0.))?,
        },
        "DATA" => FunctionSpec::Data(read_points(&a.must("data")?, "data")?),
        "CONTROLLER" => FunctionSpec::Controller,
        _ => return Err(a.error("incorrect function type")),
    };
    Ok(match (repeat, base) {
        (Some((start, width, shift)), base) if base != FunctionSpec::Controller => {
            FunctionSpec::Repeat {
                base: Box::new(base),
                start,
                width,
                shift,
            }
        }
        (_, base) => base,
    })
}

impl FunctionSpec {
    pub fn rows(&self, path: &str, out: &mut Rows) {
        match self {
            Self::Constant(v) => {
                out.text(&format!("{path}.type"), "CONSTANT");
                out.num(&format!("{path}.value"), *v);
            }
            Self::Polynomial(c) => {
                out.text(&format!("{path}.type"), "POLYNOMIAL");
                out.list(&format!("{path}.coefficients"), c);
            }
            Self::Sine {
                amplitude,
                frequency,
                phase,
                shift,
            } => {
                out.text(&format!("{path}.type"), "SINE");
                out.num(&format!("{path}.amplitude"), *amplitude);
                out.num(
                    &format!("{path}.angular_rate"),
                    std::f64::consts::TAU * frequency,
                );
                out.num(&format!("{path}.phase"), *phase);
                out.num(&format!("{path}.shift"), *shift);
            }
            Self::Ramp { intercept, slope } => {
                out.text(&format!("{path}.type"), "RAMP");
                out.num(&format!("{path}.intercept"), *intercept);
                out.num(&format!("{path}.slope"), *slope);
            }
            Self::Data(points) => {
                out.text(&format!("{path}.type"), "DATA");
                out.pairs(&format!("{path}.points"), points);
            }
            Self::Controller => out.text(&format!("{path}.type"), "SETPOINT"),
            Self::Repeat {
                base,
                start,
                width,
                shift,
            } => {
                out.text(&format!("{path}.type"), "REPEAT");
                out.num(&format!("{path}.start"), *start);
                out.num(&format!("{path}.width"), *width);
                out.num(&format!("{path}.shift"), *shift);
                base.rows(&format!("{path}.base"), out);
            }
        }
    }
}

/// `ChContactMaterialData`, in single precision as Chrono stores it.
pub use crate::physics::contact_material::ContactMaterialData as ContactMaterial;

pub fn read_contact_material(a: &At) -> Res<ContactMaterial> {
    let mut m = ContactMaterial::default();
    if let Some(v) = a.opt("coefficient_of_friction") {
        m.mu = v.f32()?;
    }
    if let Some(v) = a.opt("coefficient_of_restitution") {
        m.cr = v.f32()?;
    }
    if let Some(p) = a.opt("physical_properties") {
        m.young = p.must("Young_modulus")?.f32()?;
        m.poisson = p.must("Poisson_ratio")?.f32()?;
    }
    if let Some(c) = a.opt("coefficients") {
        m.kn = c.must("normal_stiffness")?.f32()?;
        m.gn = c.must("normal_damping")?.f32()?;
        m.kt = c.must("tangential_stiffness")?.f32()?;
        m.gt = c.must("tangential_damping")?.f32()?;
    }
    Ok(m)
}

impl ContactMaterial {
    fn rows(&self, path: &str, out: &mut Rows) {
        for (k, v) in [
            ("mu", self.mu),
            ("cr", self.cr),
            ("young", self.young),
            ("poisson", self.poisson),
            ("kn", self.kn),
            ("gn", self.gn),
            ("kt", self.kt),
            ("gt", self.gt),
        ] {
            out.num(&format!("{path}.{k}"), f64::from(v));
        }
    }
}

use crate::utils::body_geometry::axis_rotation;
pub use crate::utils::body_geometry::{
    BoxShape, CylinderShape, MaterialId, SphereShape, VisualizationType,
};

#[derive(Clone, Debug, PartialEq)]
pub struct MeshShape {
    pub pos: Vec3,
    pub rot: Quat,
    /// Resolved name of the mesh file.
    pub filename: String,
    pub scale: f64,
    pub contact_radius: f64,
    pub material: MaterialId,
    pub color: Option<[f32; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct HullShape {
    pub filename: String,
    pub material: MaterialId,
}

/// `ChBodyGeometry` as the YAML file fills it: meshes and hulls are named by
/// their files. [BodyGeometry::load] gives the geometry with their contents.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodyGeometry {
    pub materials: Vec<ContactMaterial>,
    pub coll_spheres: Vec<SphereShape>,
    pub coll_boxes: Vec<BoxShape>,
    pub coll_cylinders: Vec<CylinderShape>,
    pub coll_meshes: Vec<MeshShape>,
    pub coll_hulls: Vec<HullShape>,
    pub vis_model_file: Option<String>,
    pub vis_spheres: Vec<SphereShape>,
    pub vis_boxes: Vec<BoxShape>,
    pub vis_cylinders: Vec<CylinderShape>,
    pub vis_meshes: Vec<MeshShape>,
}

impl BodyGeometry {
    /// The geometry with the contents of its mesh and hull files, which
    /// `read` returns by resolved name. The model file stays a name. None
    /// for a missing or invalid file.
    pub fn load(
        &self,
        read: &mut dyn FnMut(&str) -> Option<String>,
    ) -> Option<crate::utils::body_geometry::BodyGeometry> {
        self.load_shapes(read, true)
    }

    pub(super) fn load_collision(
        &self,
        read: &mut dyn FnMut(&str) -> Option<String>,
    ) -> Option<crate::utils::body_geometry::BodyGeometry> {
        self.load_shapes(read, false)
    }

    fn load_shapes(
        &self,
        read: &mut dyn FnMut(&str) -> Option<String>,
        visual: bool,
    ) -> Option<crate::utils::body_geometry::BodyGeometry> {
        use crate::utils::body_geometry::{self as full, ConvexHullsShape, TrimeshShape};
        let mut meshes = |list: &[MeshShape]| {
            list.iter()
                .map(|m| {
                    let obj = read(&m.filename)?;
                    let (scale, radius) = (m.scale, m.contact_radius);
                    let mut mesh = TrimeshShape::from_wavefront(
                        m.pos,
                        m.rot,
                        &obj,
                        Vec3::ZERO,
                        scale,
                        radius,
                        m.material,
                    )?;
                    mesh.color = m.color;
                    Some(mesh)
                })
                .collect::<Option<Vec<_>>>()
        };
        Some(full::BodyGeometry {
            materials: self.materials.clone(),
            coll_boxes: self.coll_boxes.clone(),
            coll_spheres: self.coll_spheres.clone(),
            coll_cylinders: self.coll_cylinders.clone(),
            coll_meshes: meshes(&self.coll_meshes)?,
            vis_meshes: if visual {
                meshes(&self.vis_meshes)?
            } else {
                Vec::new()
            },
            coll_hulls: self
                .coll_hulls
                .iter()
                .map(|h| ConvexHullsShape::from_wavefront(&read(&h.filename)?, h.material))
                .collect::<Option<_>>()?,
            vis_boxes: self.vis_boxes.clone(),
            vis_spheres: self.vis_spheres.clone(),
            vis_cylinders: self.vis_cylinders.clone(),
            vis_model_file: self.vis_model_file.clone(),
            ..full::BodyGeometry::default()
        })
    }
}

/// What a geometry reader needs from its document.
pub struct GeometryContext<'a> {
    pub degrees: bool,
    pub files: &'a FileHandler,
    /// Folder of the YAML file.
    pub reference: &'a str,
    /// Answers whether a named file exists (`GetFilename` asserts it).
    pub exists: &'a dyn Fn(&str) -> bool,
}

impl GeometryContext<'_> {
    fn file(&self, a: &At, name: &str) -> Res<String> {
        let full = self.files.filename(self.reference, name);
        if (self.exists)(&full) {
            Ok(full)
        } else {
            Err(a.error(format!("file '{full}' does not exist")))
        }
    }
}

fn cylinder(
    a: &At,
    pos: Vec3,
    color: Option<[f32; 3]>,
    material: MaterialId,
) -> Res<CylinderShape> {
    let axis = read_vec3(&a.must("axis")?)?;
    let rot = axis_rotation(axis).ok_or_else(|| a.error("axis has no direction"))?;
    Ok(CylinderShape {
        pos,
        rot,
        radius: a.must("radius")?.f64()?,
        length: a.must("length")?.f64()?,
        material,
        color,
    })
}

fn mesh(
    a: &At,
    ctx: &GeometryContext,
    material: MaterialId,
    color: Option<[f32; 3]>,
    collision: bool,
) -> Res<MeshShape> {
    let name = a.must("filename")?;
    let filename = ctx.file(&name, &name.string()?)?;
    let pos = a
        .opt("location")
        .map(|v| read_vec3(&v))
        .transpose()?
        .unwrap_or(Vec3::ZERO);
    let rot = a
        .opt("orientation")
        .map(|v| read_rotation(&v, ctx.degrees))
        .transpose()?
        .unwrap_or(Quat::IDENTITY);
    let scale = a.opt("scale").map(|v| v.f64()).transpose()?.unwrap_or(1.);
    let contact_radius = if collision {
        a.opt("contact_radius")
            .map(|v| v.f64())
            .transpose()?
            .unwrap_or(0.)
    } else {
        0.
    };
    Ok(MeshShape {
        pos,
        rot,
        filename,
        scale,
        contact_radius,
        material,
        color,
    })
}

/// `ReadCollisionGeometry`: collision shapes without contact materials (index -1).
pub fn read_collision_geometry(a: &At, ctx: &GeometryContext) -> Res<BodyGeometry> {
    let mut g = BodyGeometry::default();
    read_collision_shapes(a, ctx, None, &mut g)?;
    Ok(g)
}

/// `LoadCollisionShapes`: the shapes of a sequence, each with the named contact material
/// when `materials` is given.
fn read_collision_shapes(
    shapes: &At,
    ctx: &GeometryContext,
    materials: Option<&std::collections::HashMap<String, MaterialId>>,
    g: &mut BodyGeometry,
) -> Res<()> {
    if !shapes.is_seq() {
        return Err(shapes.error("the shapes must be a sequence"));
    }
    for shape in shapes.items()? {
        let kind = shape.must("type")?.upper()?;
        let material = match materials {
            Some(ids) => {
                let m = shape.must("material")?;
                *ids.get(&m.string()?)
                    .ok_or_else(|| m.error("cannot find contact material"))?
            }
            None => -1,
        };
        match kind.as_str() {
            "SPHERE" => g.coll_spheres.push(SphereShape {
                pos: read_vec3(&shape.must("location")?)?,
                radius: shape.must("radius")?.f64()?,
                material,
                color: None,
            }),
            "BOX" => g.coll_boxes.push(BoxShape {
                pos: read_vec3(&shape.must("location")?)?,
                rot: read_rotation(&shape.must("orientation")?, ctx.degrees)?,
                dims: read_vec3(&shape.must("dimensions")?)?,
                material,
                color: None,
            }),
            "CYLINDER" => {
                let pos = read_vec3(&shape.must("location")?)?;
                g.coll_cylinders
                    .push(cylinder(&shape, pos, None, material)?);
            }
            "HULL" => {
                let name = shape.must("filename")?;
                g.coll_hulls.push(HullShape {
                    filename: ctx.file(&name, &name.string()?)?,
                    material,
                });
            }
            "MESH" => g.coll_meshes.push(mesh(&shape, ctx, material, None, true)?),
            _ => shape.note("unknown collision shape type: the shape is dropped"),
        }
    }
    Ok(())
}

/// `ReadBodyGeometry` with every part read: contact materials, collision and visualization shapes.
pub fn read_body_geometry(a: &At, ctx: &GeometryContext) -> Res<BodyGeometry> {
    let mut g = BodyGeometry::default();
    if let Some(contact) = a.opt("contact") {
        let mut ids = std::collections::HashMap::<String, MaterialId>::new();
        let materials = contact.must("materials")?.items()?;
        for (i, m) in materials.iter().enumerate() {
            let name = m.must("name")?.string()?;
            g.materials.push(read_contact_material(m)?);
            // std::unordered_map::insert keeps the first of two equal names.
            if let std::collections::hash_map::Entry::Vacant(e) = ids.entry(name) {
                e.insert(i as MaterialId);
            } else {
                m.note("duplicate material name: the first one is kept");
            }
        }
        read_collision_shapes(&contact.must("shapes")?, ctx, Some(&ids), &mut g)?;
    }
    if let Some(vis) = a.opt("visualization") {
        if let Some(file) = vis.opt("model_file") {
            g.vis_model_file = Some(ctx.file(&file, &file.string()?)?);
        }
        if let Some(shapes) = vis.opt("shapes") {
            for shape in shapes.items()? {
                let kind = shape.must("type")?.upper()?;
                let color = shape.opt("color").map(|c| read_color(&c)).transpose()?;
                match kind.as_str() {
                    "SPHERE" => g.vis_spheres.push(SphereShape {
                        pos: read_vec3(&shape.must("location")?)?,
                        radius: shape.must("radius")?.f64()?,
                        material: -1,
                        color,
                    }),
                    "BOX" => g.vis_boxes.push(BoxShape {
                        pos: read_vec3(&shape.must("location")?)?,
                        rot: read_rotation(&shape.must("orientation")?, ctx.degrees)?,
                        dims: read_vec3(&shape.must("dimensions")?)?,
                        material: -1,
                        color,
                    }),
                    "CYLINDER" => {
                        let pos = read_vec3(&shape.must("location")?)?;
                        g.vis_cylinders.push(cylinder(&shape, pos, color, -1)?);
                    }
                    "MESH" => g.vis_meshes.push(mesh(&shape, ctx, -1, color, false)?),
                    _ => shape.note("unknown visualization shape type: the shape is dropped"),
                }
            }
        }
    }
    Ok(g)
}

fn color_rows(path: &str, c: Option<[f32; 3]>, out: &mut Rows) {
    let c = c.unwrap_or([-1., -1., -1.]);
    for (k, v) in ["r", "g", "b"].iter().zip(c) {
        out.num(&format!("{path}.color.{k}"), f64::from(v));
    }
}

impl BodyGeometry {
    pub fn rows(&self, path: &str, out: &mut Rows) {
        for (i, m) in self.materials.iter().enumerate() {
            m.rows(&format!("{path}.materials.{i}"), out);
        }
        out.text(
            &format!("{path}.vis_model_file"),
            self.vis_model_file.as_deref().unwrap_or(""),
        );
        for (prefix, spheres) in [
            ("coll_spheres", &self.coll_spheres),
            ("vis_spheres", &self.vis_spheres),
        ] {
            out.num(&format!("{path}.{prefix}.n"), spheres.len() as f64);
            for (i, s) in spheres.iter().enumerate() {
                let p = format!("{path}.{prefix}.{i}");
                out.vec3(&format!("{p}.pos"), s.pos);
                out.num(&format!("{p}.radius"), s.radius);
                out.num(&format!("{p}.material"), f64::from(s.material));
                color_rows(&p, s.color, out);
            }
        }
        for (prefix, boxes) in [
            ("coll_boxes", &self.coll_boxes),
            ("vis_boxes", &self.vis_boxes),
        ] {
            out.num(&format!("{path}.{prefix}.n"), boxes.len() as f64);
            for (i, b) in boxes.iter().enumerate() {
                let p = format!("{path}.{prefix}.{i}");
                out.vec3(&format!("{p}.pos"), b.pos);
                out.quat(&format!("{p}.rot"), b.rot);
                out.vec3(&format!("{p}.dims"), b.dims);
                out.num(&format!("{p}.material"), f64::from(b.material));
                color_rows(&p, b.color, out);
            }
        }
        for (prefix, items) in [
            ("coll_cylinders", &self.coll_cylinders),
            ("vis_cylinders", &self.vis_cylinders),
        ] {
            out.num(&format!("{path}.{prefix}.n"), items.len() as f64);
            for (i, c) in items.iter().enumerate() {
                let p = format!("{path}.{prefix}.{i}");
                out.vec3(&format!("{p}.pos"), c.pos);
                out.quat(&format!("{p}.rot"), c.rot);
                out.num(&format!("{p}.radius"), c.radius);
                out.num(&format!("{p}.length"), c.length);
                out.num(&format!("{p}.material"), f64::from(c.material));
                color_rows(&p, c.color, out);
            }
        }
        for (prefix, items) in [
            ("coll_meshes", &self.coll_meshes),
            ("vis_meshes", &self.vis_meshes),
        ] {
            out.num(&format!("{path}.{prefix}.n"), items.len() as f64);
            for (i, m) in items.iter().enumerate() {
                let p = format!("{path}.{prefix}.{i}");
                out.vec3(&format!("{p}.pos"), m.pos);
                out.quat(&format!("{p}.rot"), m.rot);
                out.text(&format!("{p}.filename"), &m.filename);
                out.num(&format!("{p}.scale"), m.scale);
                out.num(&format!("{p}.radius"), m.contact_radius);
                out.num(&format!("{p}.material"), f64::from(m.material));
                color_rows(&p, m.color, out);
            }
        }
        out.num(
            &format!("{path}.coll_hulls.n"),
            self.coll_hulls.len() as f64,
        );
        for (i, h) in self.coll_hulls.iter().enumerate() {
            out.num(
                &format!("{path}.coll_hulls.{i}.material"),
                f64::from(h.material),
            );
        }
    }
}

impl VisualizationType {
    /// `ReadVisualizationType`: the visualization of the bodies of a run.
    pub fn read(a: &At) -> Res<Self> {
        Ok(match a.upper()?.as_str() {
            "PRIMITIVES" => Self::Primitives,
            "MODEL_FILE" => Self::Mesh,
            "COLLISION" => Self::Collision,
            "NONE" => Self::None,
            _ => {
                a.note("unknown visualization type: NONE is used");
                Self::None
            }
        })
    }
}

/// `ChVisualSystem::Settings`.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualSettings {
    /// Whether the file has a `visualization` block.
    pub given: bool,
    pub render: bool,
    pub render_fps: f64,
    /// Vertical direction of the camera: `Y` or `Z`.
    pub camera_vertical: char,
    pub camera_location: Vec3,
    pub camera_target: Vec3,
    pub enable_shadows: bool,
    pub write_images: bool,
    pub image_type: String,
}

impl Default for VisualSettings {
    fn default() -> Self {
        Self {
            given: false,
            render: false,
            render_fps: 120.,
            camera_vertical: 'Z',
            camera_location: Vec3::new(0., -1., 0.),
            camera_target: Vec3::ZERO,
            enable_shadows: true,
            write_images: false,
            image_type: "bmp".into(),
        }
    }
}

impl VisualSettings {
    pub fn read(a: &At) -> Res<Self> {
        let mut s = Self {
            given: true,
            render: true,
            ..Self::default()
        };
        if let Some(v) = a.opt("render_fps") {
            s.render_fps = v.f64()?;
        }
        if let Some(v) = a.opt("enable_shadows") {
            s.enable_shadows = v.bool()?;
        }
        if let Some(camera) = a.opt("camera") {
            if let Some(v) = camera.opt("vertical") {
                s.camera_vertical = match v.upper()?.as_str() {
                    "Y" => 'Y',
                    "Z" => 'Z',
                    _ => return Err(v.error("incorrect camera vertical")),
                };
            }
            if let Some(v) = camera.opt("location") {
                s.camera_location = read_vec3(&v)?;
            }
            if let Some(v) = camera.opt("target") {
                s.camera_target = read_vec3(&v)?;
            }
        }
        if let Some(out) = a.opt("output") {
            if let Some(v) = out.opt("save_images") {
                s.write_images = v.bool()?;
            }
            if let Some(v) = out.opt("image_type") {
                s.image_type = v.string()?;
            }
        }
        Ok(s)
    }

    pub fn rows(&self, path: &str, out: &mut Rows) {
        out.flag(&format!("{path}.render"), self.render);
        out.num(&format!("{path}.render_fps"), self.render_fps);
        out.text(
            &format!("{path}.camera_vertical"),
            &self.camera_vertical.to_string(),
        );
        out.vec3(&format!("{path}.camera_location"), self.camera_location);
        out.vec3(&format!("{path}.camera_target"), self.camera_target);
        out.flag(&format!("{path}.enable_shadows"), self.enable_shadows);
        out.flag(&format!("{path}.write_images"), self.write_images);
        out.text(&format!("{path}.image_type"), &self.image_type);
    }
}

/// `ChOutput::Settings`. A format that is not `ASCII` or `HDF5` is `NONE`.
#[derive(Clone, Debug, PartialEq)]
pub struct OutputSettings {
    /// `NONE`, `ASCII` or `HDF5`.
    pub format: &'static str,
    /// `FRAMES` or `SERIES`.
    pub mode: &'static str,
    pub fps: f64,
}

impl Default for OutputSettings {
    fn default() -> Self {
        Self {
            format: "NONE",
            mode: "FRAMES",
            fps: 100.,
        }
    }
}

impl OutputSettings {
    pub fn read(a: &At) -> Res<Self> {
        let mut s = Self::default();
        let format = a.must("format")?;
        s.format = match format.upper()?.as_str() {
            "ASCII" => "ASCII",
            "HDF5" => "HDF5",
            _ => {
                format.note("unknown output format: NONE is used");
                "NONE"
            }
        };
        if let Some(v) = a.opt("mode") {
            s.mode = if v.upper()? == "SERIES" {
                "SERIES"
            } else {
                "FRAMES"
            };
        }
        if let Some(v) = a.opt("fps") {
            s.fps = v.f64()?;
        }
        Ok(s)
    }

    pub fn rows(&self, path: &str, out: &mut Rows) {
        out.text(&format!("{path}.format"), self.format);
        out.text(&format!("{path}.mode"), self.mode);
        out.num(&format!("{path}.fps"), self.fps);
    }
}

/// Names of `ChVisualShapeFEA::DataType`, in the order of the enumeration.
pub const FEA_DATA_TYPES: [&str; 29] = [
    "NONE",
    "SURFACE",
    "CONTACTSURFACES",
    "LOADSURFACES",
    "NODE_DISP_NORM",
    "NODE_DISP_X",
    "NODE_DISP_Y",
    "NODE_DISP_Z",
    "NODE_SPEED_NORM",
    "NODE_SPEED_X",
    "NODE_SPEED_Y",
    "NODE_SPEED_Z",
    "NODE_ACCEL_NORM",
    "NODE_ACCEL_X",
    "NODE_ACCEL_Y",
    "NODE_ACCEL_Z",
    "ELEM_STRAIN_VONMISES",
    "ELEM_STRESS_VONMISES",
    "ELEM_STRAIN_HYDROSTATIC",
    "ELEM_STRESS_HYDROSTATIC",
    "ELEM_BEAM_MX",
    "ELEM_BEAM_MY",
    "ELEM_BEAM_MZ",
    "ELEM_BEAM_TX",
    "ELEM_BEAM_TY",
    "ELEM_BEAM_TZ",
    "NODE_FIELD_VALUE",
    "ANCF_BEAM_AX",
    "ANCF_BEAM_BD",
];
/// The names of the data types that the YAML reader accepts; any other name is `NONE`.
const FEA_DATA_READ: [&str; 16] = [
    "NONE",
    "SURFACE",
    "NODE_DISP_NORM",
    "NODE_SPEED_NORM",
    "NODE_ACCEL_NORM",
    "NODE_FIELD_VALUE",
    "ELEM_STRAIN_VONMISES",
    "ELEM_STRESS_VONMISES",
    "ELEM_BEAM_MX",
    "ELEM_BEAM_MY",
    "ELEM_BEAM_MZ",
    "ELEM_BEAM_TX",
    "ELEM_BEAM_TY",
    "ELEM_BEAM_TZ",
    "ANCF_BEAM_AX",
    "ANCF_BEAM_BD",
];
/// Names of `ChVisualShapeFEA::GlyphType`, in the order of the enumeration.
pub const FEA_GLYPH_TYPES: [&str; 8] = [
    "NONE",
    "NODE_DOT_POS",
    "NODE_CSYS",
    "NODE_VECT_SPEED",
    "NODE_VECT_ACCEL",
    "ELEM_TENS_STRAIN",
    "ELEM_TENS_STRESS",
    "ELEM_VECT_DP",
];
/// Names of `ChColormap::Type`, in the order of the enumeration.
pub const COLORMAPS: [&str; 12] = [
    "BLACK_BODY",
    "BLUE",
    "BROWN",
    "COPPER",
    "FAST",
    "INFERNO",
    "JET",
    "KINDLMANN",
    "PLASMA",
    "RED_BLUE",
    "REGOLITH",
    "VIRIDIS",
];

/// `ChVisualShapeFEA::Settings`. Types are indexes into the name tables.
#[derive(Clone, Debug, PartialEq)]
pub struct FeaVisualSettings {
    pub data_type: usize,
    pub colormap: usize,
    pub data_range: [f64; 2],
    pub smooth_faces: bool,
    pub wireframe: bool,
    pub glyph_type: usize,
    pub glyph_size: f64,
    pub glyph_color: [f32; 3],
}

impl Default for FeaVisualSettings {
    fn default() -> Self {
        Self {
            data_type: 0,
            colormap: 4,
            data_range: [0., 1.],
            smooth_faces: true,
            wireframe: false,
            glyph_type: 0,
            glyph_size: 0.002,
            glyph_color: [1., 1., 1.],
        }
    }
}

impl FeaVisualSettings {
    pub fn read(a: &At) -> Res<Self> {
        let mut s = Self::default();
        if let Some(data) = a.opt("data") {
            let name = data.must("type")?;
            let upper = name.upper()?;
            s.data_type = if FEA_DATA_READ.contains(&upper.as_str()) {
                FEA_DATA_TYPES.iter().position(|n| *n == upper).unwrap_or(0)
            } else {
                name.note("unknown data type: NONE is used");
                0
            };
            if let Some(v) = data.opt("range") {
                s.data_range = read_vec2(&v)?;
            }
            if let Some(v) = data.opt("colormap") {
                let upper = v.upper()?;
                s.colormap = COLORMAPS
                    .iter()
                    .position(|n| *n == upper)
                    .unwrap_or_else(|| {
                        v.note("unknown colormap: JET is used");
                        6
                    });
            }
            if let Some(v) = data.opt("smooth_faces") {
                s.smooth_faces = v.bool()?;
            }
            if let Some(v) = data.opt("wireframe") {
                s.wireframe = v.bool()?;
            }
        }
        if let Some(glyphs) = a.opt("glyphs") {
            let name = glyphs.must("type")?;
            let upper = name.upper()?;
            s.glyph_type = FEA_GLYPH_TYPES
                .iter()
                .position(|n| *n == upper)
                .unwrap_or_else(|| {
                    name.note("unknown glyph type: NONE is used");
                    0
                });
            if let Some(v) = glyphs.opt("size") {
                s.glyph_size = v.f64()?;
            }
            if let Some(v) = glyphs.opt("color") {
                s.glyph_color = read_color(&v)?;
            }
        }
        Ok(s)
    }

    pub fn rows(&self, path: &str, out: &mut Rows) {
        out.num(&format!("{path}.data_type"), self.data_type as f64);
        out.num(&format!("{path}.colormap"), self.colormap as f64);
        out.num(&format!("{path}.data_range.0"), self.data_range[0]);
        out.num(&format!("{path}.data_range.1"), self.data_range[1]);
        out.flag(&format!("{path}.smooth_faces"), self.smooth_faces);
        out.flag(&format!("{path}.wireframe"), self.wireframe);
        out.num(&format!("{path}.glyph_type"), self.glyph_type as f64);
        out.num(&format!("{path}.glyph_size"), self.glyph_size);
        color_rows(&format!("{path}.glyph"), Some(self.glyph_color), out);
    }
}
