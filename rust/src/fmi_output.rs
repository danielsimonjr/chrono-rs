//! FMI 2 variables from archived members and visual shapes: `ChOutputFMU` and
//! `FmuChronoComponentBase::AddFmuVisualShapes` of
//! `src/chrono_fmi/fmi2/ChFmuForgeExport.h`, over [Exporter].
//!
//! [write_members] is `ChOutputFMU`: each archived member becomes one FMU
//! variable, named by its path (`outer.inner.list[0]`), with the causality and
//! variability of its name-value pair. [VisualShapes] is `AddFmuVisualShapes`:
//! seven Real variables for the global frame of each shape instance, the shape
//! class, the owner identifier and the owner name.
//!
//! Every call is all or nothing: an error leaves the exporter unchanged, where
//! the C++ keeps the variables added before the throw.

use crate::fmi3::{Causality, Exporter, Value, Variability, Version};
use crate::math::{Frame, Quat, Vec3};

/// Deepest nesting of objects and arrays that [write_members] accepts.
pub const MAX_DEPTH: usize = 64;

/// One archived value, by the C++ type that `ChOutputFMU::out` receives.
#[derive(Clone, Debug, PartialEq)]
pub enum Member {
    /// `bool`: a Boolean variable.
    Bool(bool),
    /// `int`: an Integer variable.
    Int(i32),
    /// `double`: a Real variable.
    Real(f64),
    /// `float`: a Real variable holding the value widened to f64.
    Float(f32),
    /// `char`: an Integer variable.
    Char(i8),
    /// `unsigned int`: an Integer variable holding the value cast to fmi2Integer.
    Unsigned(u32),
    /// `unsigned long` and `unsigned long long`: an Integer variable holding
    /// the value cast to fmi2Integer (the low 32 bits).
    UnsignedLong(u64),
    /// `std::string`: a String variable.
    Text(String),
    /// `ChEnumMapperBase`: counted, no variable.
    Enum,
    /// `std::vector`, `std::list` or a fixed array: the elements are named by
    /// their index and carry the default local, continuous flags.
    Array(Vec<Member>),
    /// A class with `ArchiveOut`: its members, in the order written.
    Object(Vec<Entry>),
}

/// A name-value pair (`ChNameValue`) with its causality and variability.
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub name: String,
    pub member: Member,
    pub causality: Causality,
    pub variability: Variability,
}

impl Entry {
    /// A pair with the `ChNameValue` defaults: local and continuous.
    pub fn new(name: &str, member: Member) -> Self {
        Self {
            name: name.to_owned(),
            member,
            causality: Causality::Local,
            variability: Variability::Continuous,
        }
    }

    /// The same pair with the given causality and variability.
    #[must_use]
    pub fn with(mut self, causality: Causality, variability: Variability) -> Self {
        self.causality = causality;
        self.variability = variability;
        self
    }
}

/// The level stack of `ChOutputFMU`: parent names and, for the root and each
/// level, whether it is an array.
struct Levels {
    parents: Vec<String>,
    is_array: Vec<bool>,
}

impl Levels {
    /// `getCurrentVarName`: a member at the root gets a leading dot, as in C++.
    fn name(&self, leaf: &str) -> String {
        let mut full = self.parents.first().cloned().unwrap_or_default();
        for (i, parent) in self.parents.iter().enumerate().skip(1) {
            if self.is_array[i] {
                full.push_str(&format!("[{parent}]"));
            } else {
                full.push('.');
                full.push_str(parent);
            }
        }
        if *self.is_array.last().unwrap_or(&false) {
            full.push_str(&format!("[{leaf}]"));
        } else {
            full.push('.');
            full.push_str(leaf);
        }
        full
    }

    fn write(
        &mut self,
        exporter: &mut Exporter,
        entry: &Entry,
        added: &mut Vec<String>,
    ) -> Result<(), String> {
        let value = match &entry.member {
            Member::Bool(b) => Value::Boolean(*b),
            Member::Int(i) => Value::Integer(i64::from(*i)),
            Member::Real(x) => Value::Real(*x),
            Member::Float(x) => Value::Real(f64::from(*x)),
            Member::Char(c) => Value::Integer(i64::from(*c)),
            // static_cast<fmi2Integer>: the low 32 bits as a signed integer.
            Member::Unsigned(u) => Value::Integer(i64::from(*u as i32)),
            Member::UnsignedLong(u) => Value::Integer(i64::from(*u as i32)),
            Member::Text(s) => Value::Text(s.clone()),
            Member::Enum => return Ok(()),
            Member::Array(items) => {
                return self.nest(&entry.name, true, |levels| {
                    for (i, item) in items.iter().enumerate() {
                        levels.write(exporter, &Entry::new(&i.to_string(), item.clone()), added)?;
                    }
                    Ok(())
                });
            }
            Member::Object(members) => {
                return self.nest(&entry.name, false, |levels| {
                    for member in members {
                        levels.write(exporter, member, added)?;
                    }
                    Ok(())
                });
            }
        };
        let name = self.name(&entry.name);
        exporter.add(
            &name,
            value,
            "",
            "",
            entry.causality,
            entry.variability,
            None,
        )?;
        added.push(name);
        Ok(())
    }

    fn nest(
        &mut self,
        name: &str,
        array: bool,
        body: impl FnOnce(&mut Self) -> Result<(), String>,
    ) -> Result<(), String> {
        if self.parents.len() >= MAX_DEPTH {
            return Err("archive nested too deep".into());
        }
        self.parents.push(name.to_owned());
        self.is_array.push(array);
        let result = body(self);
        self.parents.pop();
        self.is_array.pop();
        result
    }
}

/// `ChOutputFMU`: `variables_serializer << CHNVP(...)` for each entry, in order,
/// on an FMI 2 exporter. Returns the names of the variables added. The value
/// of each variable is the archived value; the unit and the description are
/// empty. A refusal of the exporter (an Integer, Boolean or String member left
/// continuous, a duplicate name) is the error and no variable is added.
pub fn write_members(exporter: &mut Exporter, entries: &[Entry]) -> Result<Vec<String>, String> {
    if exporter.version() != Version::Fmi2 {
        return Err("ChOutputFMU writes FMI 2 variables".into());
    }
    let mut work = exporter.clone();
    let mut levels = Levels {
        parents: Vec::new(),
        is_array: vec![false],
    };
    let mut added = Vec::new();
    for entry in entries {
        levels.write(&mut work, entry, &mut added)?;
    }
    *exporter = work;
    Ok(added)
}

/// The shape classes that `AddFmuVisualShapes` names, in the order of its
/// checks; any other class is [ShapeKind::Unknown].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ShapeKind {
    ModelFile,
    TriangleMesh,
    Surface,
    Sphere,
    Ellipsoid,
    Cylinder,
    Capsule,
    Box,
    Barrel,
    Glyphs,
    Path,
    Line,
    Unknown,
}

impl ShapeKind {
    pub const ALL: [ShapeKind; 13] = [
        Self::ModelFile,
        Self::TriangleMesh,
        Self::Surface,
        Self::Sphere,
        Self::Ellipsoid,
        Self::Cylinder,
        Self::Capsule,
        Self::Box,
        Self::Barrel,
        Self::Glyphs,
        Self::Path,
        Self::Line,
        Self::Unknown,
    ];

    /// The value of `VISUALIZER[i].shape.type`.
    pub fn type_name(self) -> &'static str {
        match self {
            Self::ModelFile => "ChVisualShapeModelFile",
            Self::TriangleMesh => "ChVisualShapeTriangleMesh",
            Self::Surface => "ChVisualShapeSurface",
            Self::Sphere => "ChVisualShapeSphere",
            Self::Ellipsoid => "ChVisualShapeEllipsoid",
            Self::Cylinder => "ChVisualShapeCylinder",
            Self::Capsule => "ChVisualShapeCapsule",
            Self::Box => "ChVisualShapeBox",
            Self::Barrel => "ChVisualShapeBarrel",
            Self::Glyphs => "ChGlyphs",
            Self::Path => "ChVisualShapePath",
            Self::Line => "ChVisualShapeLine",
            Self::Unknown => "ChVisualShapeUNKNOWN",
        }
    }

    /// The kind of a Chrono shape class name; an unlisted class is Unknown.
    pub fn of_class(name: &str) -> Self {
        Self::ALL
            .into_iter()
            .find(|k| k.type_name() == name)
            .unwrap_or(Self::Unknown)
    }
}

/// A `ChVisualShapeInstance`: the shape class and the frame of the shape in
/// the visual model (m, unit quaternion).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShapeInstance {
    pub kind: ShapeKind,
    pub frame: Frame,
}

/// A physics item as `AddFmuVisualShapes` reads it.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualItem {
    /// `GetName()`.
    pub name: String,
    /// `GetIdentifier()`: identifies the item in [VisualShapes::update].
    pub identifier: i32,
    /// `GetVisualModelFrame()` (for a body its reference frame), m.
    pub model_frame: Frame,
    /// The shape instances of the visual model; `None` for no visual model.
    pub shapes: Option<Vec<ShapeInstance>>,
}

/// Composition of `ChFrame<>::operator*`: the shape frame in the visual model
/// expressed in the absolute frame, without renormalization.
fn compose(model: Frame, local: Frame) -> Frame {
    Frame {
        position: model.position + model.rotation.rotate(local.position),
        rotation: model.rotation * local.rotation,
    }
}

const FRAME_PARTS: [(&str, &str, &str); 7] = [
    ("pos.x", "m", "global x position of shape"),
    ("pos.y", "m", "global y position of shape"),
    ("pos.z", "m", "global z position of shape"),
    (
        "rot.e0",
        "",
        "shape quaternion component e0 from local to global",
    ),
    (
        "rot.e1",
        "",
        "shape quaternion component e1 from local to global",
    ),
    (
        "rot.e2",
        "",
        "shape quaternion component e2 from local to global",
    ),
    (
        "rot.e3",
        "",
        "shape quaternion component e3 from local to global",
    ),
];

fn frame_values(f: Frame) -> [f64; 7] {
    let (p, q): (Vec3, Quat) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

/// The visualizers of a component: `AddFmuVisualShapes` and the frame
/// getters of `visualizer_frames`.
#[derive(Clone, Debug, Default)]
pub struct VisualShapes {
    /// Owner identifier and shape frame of each visualizer, by its index.
    visualizers: Vec<(i32, Frame)>,
    /// Reproduce the compiled function, which throws for every Chrono shape:
    /// `ChOutputFMU` writes the class version of the shape as a continuous
    /// Integer (ChArchive.cpp:50), which fmu-forge refuses.
    pub compiled_quirks: bool,
}

impl VisualShapes {
    pub fn new() -> Self {
        Self::default()
    }

    /// `visualizers_counter`.
    pub fn len(&self) -> usize {
        self.visualizers.len()
    }

    pub fn is_empty(&self) -> bool {
        self.visualizers.is_empty()
    }

    /// `AddFmuVisualShapes(pi, custom_pi_name)` for each item in order. For an
    /// assembly, list its bodies, links, shafts, meshes and other items, and
    /// the items of a nested assembly in its place, as the C++ overload does.
    /// For each shape instance `VISUALIZER[i]` gets `frame.pos.x|y|z` (m) and
    /// `frame.rot.e0..e3`, local continuous Real variables with the global
    /// frame of the shape; `shape.type` and `shape.owner_id`, output constants;
    /// and `shape.owner` (the custom name, else the item name) when one of the
    /// names is not empty. Returns the number of visualizers added. The shape
    /// members that the C++ also archives are not written.
    pub fn add(
        &mut self,
        exporter: &mut Exporter,
        items: &[(&VisualItem, &str)],
    ) -> Result<usize, String> {
        if exporter.version() != Version::Fmi2 {
            return Err("AddFmuVisualShapes writes FMI 2 variables".into());
        }
        let mut work = exporter.clone();
        let mut added = Vec::new();
        for (item, custom) in items {
            for shape in item.shapes.iter().flatten() {
                if self.compiled_quirks {
                    return Err("Only a variable of type = 'Real' can be 'continuous'.".into());
                }
                let index = self.visualizers.len() + added.len();
                let frame = compose(item.model_frame, shape.frame);
                let base = format!("VISUALIZER[{index}]");
                for ((part, unit, description), value) in
                    FRAME_PARTS.iter().zip(frame_values(frame))
                {
                    let name = format!("{base}.frame.{part}");
                    work.add(
                        &name,
                        Value::Real(value),
                        unit,
                        description,
                        Causality::Local,
                        Variability::Continuous,
                        None,
                    )?;
                }
                let output = |work: &mut Exporter, name: &str, value: Value, description: &str| {
                    let name = format!("{base}.shape.{name}");
                    work.add(
                        &name,
                        value,
                        "",
                        description,
                        Causality::Output,
                        Variability::Constant,
                        None,
                    )
                };
                output(
                    &mut work,
                    "type",
                    Value::Text(shape.kind.type_name().into()),
                    "shape type",
                )?;
                output(
                    &mut work,
                    "owner_id",
                    Value::Integer(i64::from(item.identifier)),
                    "shape owner id",
                )?;
                let owner: &str = if custom.is_empty() {
                    &item.name
                } else {
                    custom
                };
                if !owner.is_empty() {
                    output(
                        &mut work,
                        "owner",
                        Value::Text(owner.to_string()),
                        "shape owner tag",
                    )?;
                }
                added.push((item.identifier, shape.frame));
            }
        }
        *exporter = work;
        self.visualizers.extend(&added);
        Ok(added.len())
    }

    /// The frame getters after the item `identifier` moved to `model_frame`:
    /// the frame variables of its visualizers follow it, as the comment of
    /// `visualizer_frames` documents (the compiled getters keep the frame of
    /// registration: the update flag is never cleared). Returns the number of
    /// visualizers updated.
    pub fn update(
        &self,
        exporter: &mut Exporter,
        identifier: i32,
        model_frame: Frame,
    ) -> Result<usize, String> {
        let mut work = exporter.clone();
        let mut count = 0;
        for (index, (owner, local)) in self.visualizers.iter().enumerate() {
            if *owner != identifier {
                continue;
            }
            let values = frame_values(compose(model_frame, *local));
            for ((part, _, _), value) in FRAME_PARTS.iter().zip(values) {
                work.set_value(
                    &format!("VISUALIZER[{index}].frame.{part}"),
                    Value::Real(value),
                )?;
            }
            count += 1;
        }
        *exporter = work;
        Ok(count)
    }
}
