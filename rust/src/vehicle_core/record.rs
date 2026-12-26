// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The descriptive side of `ChPart`: name, template, tags, output flag,
//! visualization type and the lists of physics items that a subsystem owns
//! (`ChAssembly::Components`), with their JSON export
//! (`ChPart::ExportComponentList`). [VehicleRecord] collects the part records
//! of a wheeled vehicle as `ChVehicle` and `ChWheeledVehicle` do, and
//! [TrackedVehicleRecord] those of a tracked vehicle as `ChTrackedVehicle`.
//!
//! A record holds data only: the simulation state stays in
//! [crate::physics::System]. Lengths are in m, masses in kg, inertias in
//! kg m² and angles in rad. A frame is written as seven numbers, the position
//! and the unit quaternion e0..e3.

mod checkpoint;
mod field;
mod tracked;
mod vehicle;
pub use checkpoint::{PartState, VehicleCheckpoint};
pub use tracked::{
    IdlerRecord, TrackGroup, TrackNames, TrackPart, TrackRecord, TrackShoeRecord,
    TrackSuspensionRecord, TrackWheelRecord, TrackedVehicleRecord,
};
pub use vehicle::{
    any_output, AxleRecord, OutputSettings, OutputTarget, PowertrainRecord, VehicleRecord,
    ViolationGroup, WheelLocation, WheelRecord, MAX_AXLES,
};

use super::generate_tag;
use crate::{
    json::Value,
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::Body,
    rotation::raw_quat_matrix,
};
use field::{record, Field};

/// Largest number of items of one kind in a part record.
pub const MAX_PART_ITEMS: usize = 1024;
/// Largest name or file name in bytes.
pub const MAX_NAME: usize = 1024;
/// Largest deviation of the norm of a rotation from 1. Vehicle files round
/// their quaternions to as few as four digits, and ChFrame keeps them so.
pub(crate) const UNIT_TOLERANCE: f64 = 1e-3;

record! {
    /// Name and identifier (`ChObj::GetName`, `GetIdentifier`) of a body or
    /// shaft that another item refers to.
    ItemRef { name: String = "name", id: i64 = "id" }
}

/// Kind of a visual shape in the component export.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ShapeKind {
    #[default]
    Sphere,
    Box,
    Cylinder,
    Trimesh,
    ModelFile,
    /// Any other `ChVisualShape`; the export writes an empty object.
    Other,
}

record! {
    /// A visual shape of a body with its pose in the body frame.
    ShapeItem {
        kind: ShapeKind = "kind",
        frame: Frame = "frame",
        /// Mesh name or file name.
        name: Option<String> = "name",
        radius: f64 = "radius",
        height: f64 = "height",
        lengths: Vec3 = "lengths",
    }
}

record! {
    /// Shapes that a part can show for a body, per visualization type.
    ShapeAssets {
        primitives: Vec<ShapeItem> = "primitives",
        mesh: Vec<ShapeItem> = "mesh",
        collision: Vec<ShapeItem> = "collision",
    }
}

record! {
    /// A body of a part. `frame` is the absolute centroidal frame.
    BodyItem {
        name: String = "name",
        id: i64 = "id",
        mass: f64 = "mass",
        frame: Frame = "frame",
        /// Ixx, Iyy and Izz about the center of mass.
        moments: Vec3 = "moments",
        /// Ixy, Ixz and Iyz.
        products: Vec3 = "products",
        assets: ShapeAssets = "assets",
        /// The current visual model; None until a type first creates one.
        shown: Option<Vec<ShapeItem>> = "shown",
    }
}

record! {
    /// `ChMarker`: `frame` is relative to the centroidal frame of the body.
    MarkerItem { name: String = "name", id: i64 = "id", body: ItemRef = "body", frame: Frame = "frame" }
}

record! {
    ShaftItem { name: String = "name", id: i64 = "id", inertia: f64 = "inertia" }
}

record! {
    /// `ChLink`: `frame` is the absolute frame of body 2
    /// (`GetFrame2Abs`), `relative` the same frame on body 2.
    JointItem {
        name: String = "name",
        id: i64 = "id",
        body1: ItemRef = "body1",
        body2: ItemRef = "body2",
        frame: Frame = "frame",
        relative: Frame = "relative",
        /// `ChLink::GetConstraintViolation`.
        violations: Vec<f64> = "violations",
    }
}

record! {
    CoupleItem { name: String = "name", id: i64 = "id", shaft1: ItemRef = "shaft1", shaft2: ItemRef = "shaft2" }
}

record! {
    /// `ChShaftBodyRotation` or `ChShaftBodyTranslation`.
    ShaftBodyItem { name: String = "name", id: i64 = "id", shaft: ItemRef = "shaft", direction: Vec3 = "direction" }
}

record! {
    /// `ChLinkTSDA` with absolute end points, or `ChLinkRSDA` whose
    /// `frame` holds the absolute position and the axis Z.
    SpringItem {
        name: String = "name",
        id: i64 = "id",
        body1: ItemRef = "body1",
        body2: ItemRef = "body2",
        point1: Vec3 = "point1",
        point2: Vec3 = "point2",
        frame: Frame = "frame",
        /// `exportJSON` of the force or torque functor; an empty object for a
        /// functor that exports nothing (null in C++).
        functor: Option<Value> = "functor",
        stiffness: f64 = "stiffness",
        damping: f64 = "damping",
        preload: f64 = "preload",
        /// Rest length in m or rest angle in rad.
        rest: f64 = "rest",
    }
}

record! {
    /// `ChLoadBodyBody`; the 6x6 matrices (row order) belong to
    /// `ChLoadBodyBodyBushingGeneric` only.
    BushingItem {
        name: String = "name",
        id: i64 = "id",
        body1: ItemRef = "body1",
        body2: ItemRef = "body2",
        stiffness: Vec<f64> = "stiffness",
        damping: Vec<f64> = "damping",
    }
}

record! {
    /// `ChLinkMotorLinear` or `ChLinkMotorRotation`.
    MotorItem { name: String = "name", id: i64 = "id", body1: ItemRef = "body1", body2: ItemRef = "body2" }
}

record! {
    /// `ChAssembly::Components` of a part (`ChPart::GetComponents`).
    PartComponents {
        bodies: Vec<BodyItem> = "bodies",
        markers: Vec<MarkerItem> = "markers",
        shafts: Vec<ShaftItem> = "shafts",
        joints: Vec<JointItem> = "joints",
        couples: Vec<CoupleItem> = "couples",
        rotations: Vec<ShaftBodyItem> = "rotations",
        translations: Vec<ShaftBodyItem> = "translations",
        springs: Vec<SpringItem> = "springs",
        rotary_springs: Vec<SpringItem> = "rotarySprings",
        bushings: Vec<BushingItem> = "bushings",
        linear_motors: Vec<MotorItem> = "linearMotors",
        rotary_motors: Vec<MotorItem> = "rotaryMotors",
    }
}

record! {
    /// The descriptive state of a `ChPart`.
    PartRecord {
        name: String = "name",
        /// `GetTemplateName`.
        template: String = "template",
        /// One of [super::part_tag].
        part_tag: u16 = "partTag",
        output: bool = "output",
        visualization: VisualizationType = "visualization",
        /// `ChBody::EnableCollision` of the bodies of a chassis or wheel.
        collide: bool = "collide",
        /// Subsystem frame in world coordinates (`GetTransform`).
        frame: Frame = "frame",
        components: PartComponents = "components",
    }
}

fn vec3(v: Vec3) -> Value {
    Value::Array([v.x, v.y, v.z].map(Value::Float).to_vec())
}

fn quat(q: Quat) -> Value {
    Value::Array([q.w, q.x, q.y, q.z].map(Value::Float).to_vec())
}

/// The columns of the rotation matrix, as `ChMatrix33(ChQuaternion)` computes
/// them also for a quaternion that is not exactly a unit quaternion.
fn axes(q: Quat) -> [Vec3; 3] {
    let m = raw_quat_matrix(q);
    [0, 1, 2].map(|c| Vec3::new(m[0][c], m[1][c], m[2][c]))
}

fn to_parent(q: Quat, v: Vec3) -> Vec3 {
    let [x, y, z] = axes(q);
    v.x * x + v.y * y + v.z * z
}

fn to_local(q: Quat, v: Vec3) -> Vec3 {
    let [x, y, z] = axes(q);
    Vec3::new(x.dot(v), y.dot(v), z.dot(v))
}

/// `GetTransform().GetInverse() * f`, without the normalization of
/// [Frame::new].
fn relative(part: Frame, f: Frame) -> Frame {
    Frame {
        position: to_local(part.rotation, f.position - part.position),
        rotation: part.rotation.conjugate() * f.rotation,
    }
}

fn frame_value(f: Frame) -> Value {
    let [u, v, w] = axes(f.rotation);
    Value::object(vec![
        ("pos", vec3(f.position)),
        ("rot quat", quat(f.rotation)),
        ("rot u", vec3(u)),
        ("rot v", vec3(v)),
        ("rot w", vec3(w)),
    ])
}

fn text(s: &str) -> Value {
    Value::Str(s.to_owned())
}

/// The name and id pairs of the two bodies or shafts of an item.
fn pair(kind: &str, a: &ItemRef, b: &ItemRef) -> Vec<(String, Value)> {
    vec![
        (format!("{kind}1 name"), text(&a.name)),
        (format!("{kind}2 name"), text(&b.name)),
        (format!("{kind}1 id"), Value::Int(a.id)),
        (format!("{kind}2 id"), Value::Int(b.id)),
    ]
}

fn item(name: &str, id: i64, rest: Vec<(String, Value)>) -> Value {
    let mut fields = vec![
        ("name".to_owned(), text(name)),
        ("id".to_owned(), Value::Int(id)),
    ];
    fields.extend(rest);
    Value::Object(fields)
}

fn list<T>(items: &[T], f: impl Fn(&T) -> Value) -> Value {
    Value::Array(items.iter().map(f).collect())
}

fn keyed(fields: Vec<(&str, Value)>) -> Vec<(String, Value)> {
    fields.into_iter().map(|(k, v)| (k.to_owned(), v)).collect()
}

fn matrix6(m: &[f64]) -> Value {
    Value::Array(
        m.as_chunks::<6>()
            .0
            .iter()
            .map(|row| Value::Array(row.iter().copied().map(Value::Float).collect()))
            .collect(),
    )
}

impl ShapeAssets {
    /// The JSON form of the `assets` field of a body.
    pub fn to_value(&self) -> Value {
        self.write()
    }
}

impl ShapeItem {
    fn export(&self) -> Value {
        let name = text(self.name.as_deref().unwrap_or(""));
        let (center, orientation) = (vec3(self.frame.position), quat(self.frame.rotation));
        Value::object(match self.kind {
            ShapeKind::Trimesh => vec![
                ("type", text("TRIMESH")),
                ("name", name),
                ("center", center),
                ("orientation", orientation),
            ],
            ShapeKind::ModelFile => vec![
                ("type", text("MODELFILE")),
                ("filename", name),
                ("center", center),
                ("orientation", orientation),
            ],
            ShapeKind::Sphere => vec![
                ("type", text("SPHERE")),
                ("center", center),
                ("radius", Value::Float(self.radius)),
            ],
            ShapeKind::Cylinder => vec![
                ("type", text("CYLINDER")),
                ("center", center),
                ("orientation", orientation),
                ("radius", Value::Float(self.radius)),
                ("height", Value::Float(self.height)),
            ],
            ShapeKind::Box => vec![
                ("type", text("BOX")),
                ("center", center),
                ("orientation", orientation),
                ("lengths", vec3(self.lengths)),
            ],
            ShapeKind::Other => vec![],
        })
    }
}

impl BodyItem {
    /// Read name, identifier, mass, centroidal frame and inertia of `body`.
    pub fn from_body(body: &Body) -> Self {
        Self {
            name: body.name().into_owned(),
            id: i64::from(body.identifier()),
            mass: body.mass(),
            frame: body.frame(),
            moments: body.inertia,
            ..Self::default()
        }
    }

    /// The reference to this body in a joint, marker, spring or load.
    pub fn reference(&self) -> ItemRef {
        ItemRef {
            name: self.name.clone(),
            id: self.id,
        }
    }
}

impl SpringItem {
    /// `kind` is `force` for a TSDA and `torque` for an RSDA.
    fn law(&self, kind: &str) -> Vec<(String, Value)> {
        let mut out = vec![(
            "has functor".to_owned(),
            Value::Bool(self.functor.is_some()),
        )];
        match &self.functor {
            Some(f) => {
                let empty = matches!(f, Value::Object(fields) if fields.is_empty());
                let f = if empty { Value::Null } else { f.clone() };
                out.push((format!("{kind} functor"), f));
            }
            None => out.extend(keyed(vec![
                ("spring coefficient", Value::Float(self.stiffness)),
                ("damping coefficient", Value::Float(self.damping)),
                ("pre-load", Value::Float(self.preload)),
            ])),
        }
        out
    }
}

impl PartRecord {
    /// A part with the constructor arguments of `ChPart`: no output, no
    /// visualization, no components and the identity frame. None for a name
    /// or template longer than [MAX_NAME] bytes.
    pub fn new(name: &str, template: &str, part_tag: u16) -> Option<Self> {
        (name.len() <= MAX_NAME && template.len() <= MAX_NAME).then(|| Self {
            name: name.to_owned(),
            template: template.to_owned(),
            part_tag,
            collide: true,
            ..Self::default()
        })
    }

    /// Read a record written by [Self::to_value]. A missing key takes the
    /// default of its type; an unknown key, a wrong type, a nonfinite number
    /// or a list above [MAX_PART_ITEMS] is rejected.
    pub fn from_value(value: &Value) -> Option<Self> {
        Self::read(Some(value)).filter(Self::valid)
    }

    /// Both matrices of every bushing are 6x6 or absent.
    fn valid(&self) -> bool {
        let sized = |m: &[f64]| m.is_empty() || m.len() == 36;
        self.components.bushings.iter().all(|b| {
            sized(&b.stiffness) && sized(&b.damping) && b.stiffness.len() == b.damping.len()
        })
    }

    pub fn to_value(&self) -> Value {
        self.write()
    }

    /// `ChPart::Create`: take `Name` and the optional `Output` flag of a
    /// subsystem file, which must also hold `Type` and `Template`. Returns
    /// None and keeps the record when a key is missing or has a wrong type.
    pub fn create(&mut self, file: &Value) -> Option<()> {
        file.get("Type")?.as_str()?;
        file.get("Template")?.as_str()?;
        let name = file.get("Name")?.as_str()?;
        let output = match file.get("Output") {
            Some(v) => v.as_bool()?,
            None => self.output,
        };
        self.set_name(name).then_some(())?;
        self.set_output(output);
        Some(())
    }

    /// `ChPart::SetName`. A name above [MAX_NAME] bytes is rejected.
    pub fn set_name(&mut self, name: &str) -> bool {
        if name.len() > MAX_NAME {
            return false;
        }
        name.clone_into(&mut self.name);
        true
    }

    /// `ChPart::SetOutput`.
    pub fn set_output(&mut self, state: bool) {
        self.output = state;
    }

    /// `ChPart::OutputEnabled`.
    pub fn output_enabled(&self) -> bool {
        self.output
    }

    /// `ChPart::GetBodyTag` of an initialized part of vehicle `vehicle`.
    pub fn body_tag(&self, vehicle: u16) -> i32 {
        generate_tag(vehicle, self.part_tag)
    }

    /// `ChChassis::HasBushings`.
    pub fn has_bushings(&self) -> bool {
        !self.components.bushings.is_empty()
    }

    /// `ChPart::SetVisualizationType`: clear the shapes of every body, then
    /// show the assets of `vis`. A body without a visual model gets one only
    /// when it has a shape of this type.
    pub fn set_visualization(&mut self, vis: VisualizationType) {
        self.remove_visualization_assets();
        self.visualization = vis;
        for body in &mut self.components.bodies {
            let shapes = match vis {
                VisualizationType::None => continue,
                VisualizationType::Primitives => &body.assets.primitives,
                VisualizationType::Mesh => &body.assets.mesh,
                VisualizationType::Collision => &body.assets.collision,
            };
            if body.shown.is_some() || !shapes.is_empty() {
                body.shown = Some(shapes.clone());
            }
        }
    }

    /// `ChPart::RemoveVisualizationAssets`: empty the existing visual models.
    pub fn remove_visualization_assets(&mut self) {
        for shown in self
            .components
            .bodies
            .iter_mut()
            .filter_map(|b| b.shown.as_mut())
        {
            shown.clear();
        }
    }

    /// `ChPart::RemoveVisualizationAsset`: erase one shape of one body.
    /// Returns None when the body or the shape does not exist.
    pub fn remove_visualization_asset(&mut self, body: usize, shape: usize) -> Option<ShapeItem> {
        let shown = self.components.bodies.get_mut(body)?.shown.as_mut()?;
        (shape < shown.len()).then(|| shown.remove(shape))
    }

    /// `ChChassis::AddMarker` on the first body: `frame` is relative to the
    /// subsystem reference frame, the stored frame to the centroidal frame.
    /// The marker name is the part name, a space and `name`.
    pub fn add_marker(&mut self, name: &str, id: i64, frame: Frame) -> Option<()> {
        let body = self.components.bodies.first()?;
        let f = body.frame.inverse() * self.frame * frame;
        let name = format!("{} {name}", self.name);
        if !(f.position.is_finite() && f.rotation.is_finite())
            || name.len() > MAX_NAME
            || self.components.markers.len() >= MAX_PART_ITEMS
        {
            return None;
        }
        let body = body.reference();
        self.components.markers.push(MarkerItem {
            name,
            id,
            body,
            frame: f,
        });
        Some(())
    }

    /// `ChPart::ExportComponentList`. Frames are expressed in the part frame,
    /// except the relative frames of joints and markers. The C++ export of
    /// the two motor lists is empty (`ChPart.cpp:458-464`); the default
    /// writes them as `linear motors` and `rotational motors` with the names
    /// and ids of the motor and its bodies, and `compiled_quirks` omits them.
    pub fn component_list(&self, compiled_quirks: bool) -> Value {
        let c = &self.components;
        let turned = self.frame.rotation;
        let local = |f: Frame| frame_value(relative(self.frame, f));
        let point = |p: Vec3| vec3(to_local(turned, p - self.frame.position));
        let bodies = list(&c.bodies, |b| {
            let mut rest = vec![
                ("mass", Value::Float(b.mass)),
                ("coordinates w.r.t. subsystem", local(b.frame)),
                ("moments of inertia", vec3(b.moments)),
                ("products of inertia", vec3(b.products)),
            ];
            if let Some(shown) = &b.shown {
                rest.push(("visualization", list(shown, ShapeItem::export)));
            }
            item(&b.name, b.id, keyed(rest))
        });
        let markers = list(&c.markers, |m| {
            let rest = vec![
                ("body name", text(&m.body.name)),
                ("body id", Value::Int(m.body.id)),
                ("relative coordinates", frame_value(m.frame)),
            ];
            item(&m.name, m.id, keyed(rest))
        });
        let shafts = list(&c.shafts, |s| {
            item(
                &s.name,
                s.id,
                keyed(vec![("inertia", Value::Float(s.inertia))]),
            )
        });
        let joints = list(&c.joints, |j| {
            let mut rest = pair("body", &j.body1, &j.body2);
            rest.extend(keyed(vec![
                ("coordinates w.r.t. subsystem", local(j.frame)),
                ("relative link coordinates", frame_value(j.relative)),
            ]));
            item(&j.name, j.id, rest)
        });
        let couples = list(&c.couples, |s| {
            item(&s.name, s.id, pair("shaft", &s.shaft1, &s.shaft2))
        });
        let constraint = |kind: &str, s: &ShaftBodyItem| {
            Value::object(vec![
                ("name", text(&s.name)),
                ("type", text(kind)),
                ("id", Value::Int(s.id)),
                ("shaft name", text(&s.shaft.name)),
                ("shaft id", Value::Int(s.shaft.id)),
                ("constraint direction", vec3(s.direction)),
            ])
        };
        let constraints = c
            .rotations
            .iter()
            .map(|s| constraint("shaft-body rotation constraint", s))
            .chain(
                c.translations
                    .iter()
                    .map(|s| constraint("shaft-body translation constraint", s)),
            )
            .collect();
        let springs = list(&c.springs, |s| {
            let mut rest = pair("body", &s.body1, &s.body2);
            rest.push(("point1".to_owned(), point(s.point1)));
            rest.push(("point2".to_owned(), point(s.point2)));
            rest.extend(s.law("force"));
            rest.push(("rest length".to_owned(), Value::Float(s.rest)));
            item(&s.name, s.id, rest)
        });
        let rotary = list(&c.rotary_springs, |s| {
            let axis = to_parent(s.frame.rotation, Vec3::Z);
            let mut rest = pair("body", &s.body1, &s.body2);
            rest.push(("pos".to_owned(), point(s.frame.position)));
            rest.push(("axis".to_owned(), vec3(to_local(turned, axis))));
            rest.extend(s.law("torque"));
            rest.push(("rest angle".to_owned(), Value::Float(s.rest)));
            item(&s.name, s.id, rest)
        });
        let bushings = list(&c.bushings, |b| {
            let mut rest = pair("body", &b.body1, &b.body2);
            if b.stiffness.len() == 36 {
                rest.push(("stiffness matrix".to_owned(), matrix6(&b.stiffness)));
                rest.push(("damping matrix".to_owned(), matrix6(&b.damping)));
            }
            item(&b.name, b.id, rest)
        });
        let mut fields = vec![
            ("name", text(&self.name)),
            ("template", text(&self.template)),
            ("output", Value::Bool(self.output)),
            ("position", vec3(self.frame.position)),
            ("rotation", quat(self.frame.rotation)),
            ("bodies", bodies),
            ("markers", markers),
            ("shafts", shafts),
            ("joints", joints),
            ("couples", couples),
            ("shaft-body constraints", Value::Array(constraints)),
            ("linear spring-dampers", springs),
            ("rotational spring-dampers", rotary),
            ("bushings", bushings),
        ];
        if !compiled_quirks {
            let motors = |m: &[MotorItem]| {
                list(m, |m| item(&m.name, m.id, pair("body", &m.body1, &m.body2)))
            };
            fields.push(("linear motors", motors(&c.linear_motors)));
            fields.push(("rotational motors", motors(&c.rotary_motors)));
        }
        Value::object(fields)
    }
}
