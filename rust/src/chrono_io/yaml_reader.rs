// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.
//! ChUtilsYAML: readers of the nodes of a Chrono YAML file, on the parser of [crate::mbs_yaml]. A
//! [YamlDocument] is the file, and a path such as `model.bodies.0.location` names a node, with `.0` for
//! the first item of a sequence and the empty path for the whole document. What the C++ function asserts
//! or throws for is an error, as is a number that is not finite. Lengths are in m, results in rad.
use crate::{
    color::Colormap,
    math::{Frame, Quat, Vec3},
    mbs_yaml::{
        description::{IntegratorType, SolverType},
        syntax::{tree, At, Context, Node},
        utils::{
            check_version, read_body_geometry, read_collision_geometry, read_color,
            read_contact_material, read_function, read_rotation, read_vec2, read_vec3,
            BodyGeometry, ContactMaterial, FileHandler, FunctionSpec, GeometryContext,
            VisualizationType,
        },
        YamlError,
    },
};

type Res<T> = Result<T, YamlError>;

fn failure(path: &str, message: impl Into<String>) -> YamlError {
    YamlError {
        path: path.to_owned(),
        message: message.into(),
    }
}

/// `ChYamlFileHandler::Type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathType {
    /// File names are complete.
    Abs,
    /// File names start at the reference directory and the relative path.
    Rel,
}

/// What a path names on the disk of the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathKind {
    File,
    Directory,
}

/// `ChYamlFileHandler`: how the file names of a YAML file resolve. The port opens no file, so the caller
/// says what exists.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct YamlFileHandler {
    files: FileHandler,
    reference: String,
}

impl YamlFileHandler {
    /// Relative names, no reference directory and the relative path `.`. ChUtilsYAML.h:57 says that the
    /// default type is absolute, but the constructor (ChUtilsYAML.cpp:29) and the comment of `SetType` say relative.
    pub fn new() -> Self {
        Self::default()
    }

    /// `Read`: the block `data_path` of the node, or absolute names without one. The reference directory
    /// stays. An error leaves the handler unchanged.
    pub fn read(&mut self, document: &YamlDocument, path: &str) -> Res<()> {
        self.files = document.with(path, FileHandler::read)?;
        Ok(())
    }

    /// `SetType`.
    pub fn set_type(&mut self, kind: PathType) {
        self.files.relative = kind == PathType::Rel;
    }

    /// `GetType`.
    pub fn path_type(&self) -> PathType {
        if self.files.relative {
            PathType::Rel
        } else {
            PathType::Abs
        }
    }

    /// `SetReferenceDirectory`: the folder of a file, or a directory itself. None, for a path that does
    /// not exist, is an error and leaves the handler unchanged.
    pub fn set_reference_directory(&mut self, path: &str, kind: Option<PathKind>) -> Res<()> {
        self.reference = match kind.filter(|_| !path.is_empty()) {
            None => return Err(failure(path, "path does not exist")),
            Some(PathKind::Directory) => path.to_owned(),
            // std::filesystem::path::parent_path; a bare name is in the current directory.
            Some(PathKind::File) => match path.trim_end_matches(|c| c != '/') {
                "" => ".".to_owned(),
                parent => match parent.trim_end_matches('/') {
                    "" => "/".to_owned(),
                    parent => parent.to_owned(),
                },
            },
        };
        Ok(())
    }

    /// `GetReferenceDirectory`.
    pub fn reference_directory(&self) -> &str {
        &self.reference
    }

    /// `SetRelativePath`.
    pub fn set_relative_path(&mut self, path: &str) {
        self.files.root = path.to_owned();
    }

    /// `GetRelativePath`.
    pub fn relative_path(&self) -> &str {
        &self.files.root
    }

    /// `GetFilename`: the full name of a file. An error unless `exists` says that it is a file.
    pub fn filename(&self, name: &str, exists: &dyn Fn(&str) -> bool) -> Res<String> {
        let full = self.files.filename(&self.reference, name);
        if exists(&full) {
            Ok(full)
        } else {
            Err(failure(&full, "file does not exist"))
        }
    }

    /// The line that `PrintInfo` prints.
    pub fn info(&self) -> String {
        match self.path_type() {
            PathType::Abs => "using absolute file paths".to_owned(),
            PathType::Rel => format!(
                "using file paths relative to: '{}/{}'",
                self.reference, self.files.root
            ),
        }
    }
}

/// The options of `ReadBodyGeometry`, by default those of C++ with angles in degrees.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GeometryOptions {
    pub use_degrees: bool,
    pub read_visualization: bool,
    pub read_collision: bool,
    /// Without the materials each collision shape has the material index -1. C++ looks each shape's
    /// material up in an empty list and throws (ChUtilsYAML.cpp:389), as `compiled_quirks` does.
    pub read_contact_materials: bool,
    pub compiled_quirks: bool,
}

impl Default for GeometryOptions {
    fn default() -> Self {
        Self {
            use_degrees: true,
            read_visualization: true,
            read_collision: true,
            read_contact_materials: true,
            compiled_quirks: false,
        }
    }
}

/// A parsed YAML file, at most 1 MiB of text: block mappings and sequences, and flow sequences.
#[derive(Clone, Debug, PartialEq)]
pub struct YamlDocument(Node);

impl YamlDocument {
    /// The root of the file must be a mapping.
    pub fn parse(text: &str) -> Res<Self> {
        let error = || failure("", "invalid or unsupported YAML text");
        tree(text).map(Self).ok_or_else(error)
    }

    fn find(&self, path: &str) -> Option<&Node> {
        if path.is_empty() {
            return Some(&self.0);
        }
        path.split('.').try_fold(&self.0, |node, key| match node {
            Node::Map(entries) => entries.iter().find(|(k, _)| k == key).map(|(_, v)| v),
            Node::Seq { items, .. } => items.get(key.parse::<usize>().ok()?),
            _ => None,
        })
    }

    fn with<T>(&self, path: &str, read: impl FnOnce(&At) -> Res<T>) -> Res<T> {
        let node = self.find(path).ok_or_else(|| failure(path, "no node"))?;
        read(&At::root(node, path, &Context::new()))
    }

    /// `CheckVersion`: an error unless the major and minor number are those of this Chrono.
    pub fn check_version(&self, path: &str) -> Res<()> {
        self.with(path, check_version)
    }

    /// `ReadVector`: three numbers.
    pub fn read_vector(&self, path: &str) -> Res<Vec3> {
        let v = self.with(path, read_vec3)?;
        finite(path, v, &[v.x, v.y, v.z])
    }

    /// `ReadVector2`: two numbers.
    pub fn read_vector2(&self, path: &str) -> Res<[f64; 2]> {
        let v = self.with(path, read_vec2)?;
        finite(path, v, &v)
    }

    fn rotation(&self, path: &str, degrees: bool, count: Option<usize>) -> Res<Quat> {
        let q = self.with(path, |a| match count {
            Some(n) if a.len() != n => Err(a.error(format!("expected a sequence of {n} numbers"))),
            _ => read_rotation(a, degrees),
        })?;
        finite(path, q, &[q.w, q.x, q.y, q.z])
    }

    /// `ReadQuaternion`: four numbers, not normalized.
    pub fn read_quaternion(&self, path: &str) -> Res<Quat> {
        self.rotation(path, false, Some(4))
    }

    /// `ReadCardanAngles`: the quaternion Z(a0) Y(a1) X(a2) of three angles.
    pub fn read_cardan_angles(&self, path: &str, use_degrees: bool) -> Res<Quat> {
        self.rotation(path, use_degrees, Some(3))
    }

    /// `ReadRotation`: three Cardan angles or a quaternion.
    pub fn read_rotation(&self, path: &str, use_degrees: bool) -> Res<Quat> {
        self.rotation(path, use_degrees, None)
    }

    /// `ReadCoordinateSystem`: the keys `location` and `orientation`.
    pub fn read_coordinate_system(&self, path: &str, use_degrees: bool) -> Res<Frame> {
        let f = self.with(path, |a| {
            Ok(Frame {
                position: read_vec3(&a.must("location")?)?,
                rotation: read_rotation(&a.must("orientation")?, use_degrees)?,
            })
        })?;
        let (p, q) = (f.position, f.rotation);
        finite(path, f, &[p.x, p.y, p.z, q.w, q.x, q.y, q.z])
    }

    /// `ReadFunction`. [crate::mbs_yaml::sample_function] evaluates it.
    pub fn read_function(&self, path: &str, use_degrees: bool) -> Res<FunctionSpec> {
        fn numbers(f: &FunctionSpec) -> Vec<f64> {
            match f {
                FunctionSpec::Constant(v) => vec![*v],
                FunctionSpec::Polynomial(c) => c.clone(),
                FunctionSpec::Sine {
                    amplitude,
                    frequency,
                    phase,
                    shift,
                } => vec![*amplitude, *frequency, *phase, *shift],
                FunctionSpec::Ramp { intercept, slope } => vec![*intercept, *slope],
                FunctionSpec::Data(points) => points.concat(),
                FunctionSpec::Controller => Vec::new(),
                FunctionSpec::Repeat {
                    base,
                    start,
                    width,
                    shift,
                } => [vec![*start, *width, *shift], numbers(base)].concat(),
            }
        }
        let f = self.with(path, |a| read_function(a, use_degrees))?;
        let all = numbers(&f);
        finite(path, f, &all)
    }

    /// `ReadContactMaterialData`: keys that are absent keep the default.
    pub fn read_contact_material_data(&self, path: &str) -> Res<ContactMaterial> {
        let m = self.with(path, read_contact_material)?;
        let all = [m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt].map(f64::from);
        finite(path, m, &all)
    }

    /// `ReadBodyGeometry`: the blocks `contact` and `visualization`, both optional. `exists` says whether a
    /// resolved name is a file; the caller opens it.
    pub fn read_body_geometry(
        &self,
        path: &str,
        files: &YamlFileHandler,
        options: GeometryOptions,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<BodyGeometry> {
        let ctx = GeometryContext {
            degrees: options.use_degrees,
            files: &files.files,
            reference: &files.reference,
            exists,
        };
        let node = self.find(path).ok_or_else(|| failure(path, "no node"))?;
        let mut parts = Vec::new();
        if let Node::Map(entries) = node {
            for (key, value) in entries {
                let read = match key.as_str() {
                    "contact" => options.read_collision && options.read_contact_materials,
                    "visualization" => options.read_visualization,
                    _ => false,
                };
                if read {
                    parts.push((key.clone(), value.clone()));
                }
            }
        }
        let context = Context::new();
        let mut g = read_body_geometry(&At::root(&Node::Map(parts), path, &context), &ctx)?;
        if options.read_collision && !options.read_contact_materials {
            let root = At::root(node, path, &context);
            if let Some(contact) = root.opt("contact") {
                let shapes = contact.must("shapes")?;
                if options.compiled_quirks && shapes.len() > 0 {
                    return Err(shapes.error("cannot find contact material"));
                }
                let c = read_collision_geometry(&shapes, &ctx)?;
                g.coll_spheres = c.coll_spheres;
                g.coll_boxes = c.coll_boxes;
                g.coll_cylinders = c.coll_cylinders;
                g.coll_meshes = c.coll_meshes;
                g.coll_hulls = c.coll_hulls;
            }
        }
        finite_geometry(path, g)
    }

    /// `ReadCollisionGeometry`: a sequence of collision shapes, all with the material index -1.
    pub fn read_collision_geometry(
        &self,
        path: &str,
        files: &YamlFileHandler,
        use_degrees: bool,
        exists: &dyn Fn(&str) -> bool,
    ) -> Res<BodyGeometry> {
        let ctx = GeometryContext {
            degrees: use_degrees,
            files: &files.files,
            reference: &files.reference,
            exists,
        };
        finite_geometry(path, self.with(path, |a| read_collision_geometry(a, &ctx))?)
    }

    /// `ReadColor`: red, green and blue in single precision.
    pub fn read_color(&self, path: &str) -> Res<[f32; 3]> {
        let c = self.with(path, read_color)?;
        finite(path, c, &c.map(f64::from))
    }

    fn named<T: Copy>(&self, path: &str, all: &[T], name: fn(T) -> &'static str) -> Res<Option<T>> {
        let text = self.with(path, |a| a.upper())?;
        Ok(all.iter().copied().find(|&t| name(t) == text))
    }

    /// `ReadColorMapType`. As in C++ an unknown name gives [Colormap::Jet].
    pub fn read_color_map_type(&self, path: &str) -> Res<Colormap> {
        let map = self.named(path, &Colormap::ALL, Colormap::type_name)?;
        Ok(map.unwrap_or(Colormap::Jet))
    }

    /// `ReadVisualizationType`. As in C++ an unknown name gives [VisualizationType::None].
    pub fn read_visualization_type(&self, path: &str) -> Res<VisualizationType> {
        self.with(path, VisualizationType::read)
    }

    /// `ReadSolverType`.
    pub fn read_solver_type(&self, path: &str) -> Res<SolverType> {
        use SolverType::*;
        const ALL: [SolverType; 10] = [
            BarzilaiBorwein,
            Psor,
            Apgd,
            Minres,
            Gmres,
            Bicgstab,
            PardisoMkl,
            Mumps,
            SparseLu,
            SparseQr,
        ];
        self.named(path, &ALL, SolverType::name)?
            .ok_or_else(|| failure(path, "invalid solver type"))
    }

    /// `ReadIntegratorType`.
    pub fn read_integrator_type(&self, path: &str) -> Res<IntegratorType> {
        use IntegratorType::*;
        const ALL: [IntegratorType; 4] = [
            EulerImplicitLinearized,
            EulerImplicitProjected,
            EulerImplicit,
            Hht,
        ];
        self.named(path, &ALL, IntegratorType::name)?
            .ok_or_else(|| failure(path, "invalid integrator type"))
    }

    /// The name that `PrintNodeType` prints, `Undefined` for a path without a node.
    pub fn node_type(&self, path: &str) -> &'static str {
        match self.find(path) {
            None => "Undefined",
            Some(Node::Null) => "Null",
            Some(Node::Scalar { .. }) => "Scalar",
            Some(Node::Seq { .. }) => "Sequence",
            Some(Node::Map(_)) => "Map",
        }
    }
}

fn finite<T>(path: &str, value: T, numbers: &[f64]) -> Res<T> {
    if numbers.iter().all(|v| v.is_finite()) {
        Ok(value)
    } else {
        Err(failure(path, "a number is not finite"))
    }
}

fn finite_geometry(path: &str, g: BodyGeometry) -> Res<BodyGeometry> {
    let mut rows = crate::mbs_yaml::utils::Rows::default();
    g.rows("", &mut rows);
    let bad = |(key, v): &(String, String)| {
        !key.ends_with("file")
            && !key.ends_with("filename")
            && matches!(v.as_str(), "inf" | "-inf" | "NaN")
    };
    if rows.0.iter().any(bad) {
        return Err(failure(path, "a number is not finite"));
    }
    Ok(g)
}
