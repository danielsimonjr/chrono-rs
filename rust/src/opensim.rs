//! OpenSim 3 rigid joint trees with ChParserOpenSim frame conventions.
//!
//! The document specifies joint frames relative to reference frames, not
//! centers of mass. Angles are in radians and follow intrinsic XYZ order.
//! The model is at rest. Its collision cylinders, visual shapes, contact
//! materials and report text are built by [shapes].
//! `PointActuator` and `TorqueActuator` records become [Actuator] loads
//! that [Model::apply_actuators] places on the bodies before a step, as the
//! `ChLoadBodyForce` and `ChLoadBodyBodyTorque` of ChParserOpenSim do.
use crate::joints::{Joint, Solver};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Body, System};
use crate::xml::{parse_data, Node};
use std::collections::{BTreeMap, BTreeSet};

pub mod shapes;

#[derive(Clone, Debug)]
pub struct Segment {
    pub name: String,
    /// Declared mass. A zero mass identifies the fixed base.
    pub mass: f64,
    pub inertia: Vec3,
    /// `inertia_xy`, `inertia_xz` and `inertia_yz`: the signed off-diagonal
    /// entries of the inertia tensor about the mass center (kg m²), as
    /// ChBody::SetInertiaXY takes them.
    pub products: Vec3,
    pub mass_center: Vec3,
    /// Initial world pose of the body reference frame.
    pub reference: Frame,
    /// The `geometry_file` of each object of the `GeometrySet` of the
    /// `VisibleObject`, in order (empty without a VisibleObject). `None` for
    /// a VisibleObject that has no `GeometrySet` objects list or an object
    /// without a `geometry_file`: ChParserOpenSim.cpp:656 then dereferences
    /// a null node when the visualization type is MESH, so
    /// [shapes::Settings] with [shapes::VisType::Mesh] refuses the model.
    pub meshes: Option<Vec<String>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Kind {
    Pin,
    Ball,
    Universal,
    Weld,
}

#[derive(Clone, Debug)]
pub struct Attachment {
    pub name: String,
    /// The joint element of the file, as `JointInfo::type`.
    pub type_name: String,
    /// `JointInfo::standin`: a joint type other than PinJoint, WeldJoint,
    /// UniversalJoint and BallJoint, replaced with a spherical joint.
    pub standin: bool,
    pub kind: Kind,
    pub parent: usize,
    pub child: usize,
    /// Initial joint pose in world space, before the coordinate offset.
    pub frame: Frame,
}

/// Load of an OpenSim actuator at full activation, in N or N m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ActuatorLoad {
    /// `PointActuator`: the force `optimal_force * direction` on `body` at
    /// `point`. A local point is in the body reference frame, as OpenSim
    /// documents it; a local force is in the body axes.
    Point {
        body: usize,
        point: Vec3,
        point_global: bool,
        force: Vec3,
        force_global: bool,
    },
    /// `TorqueActuator`: the torque `optimal_force * axis` on `body_a` and
    /// its opposite on `body_b`, about an axis in the axes of `body_a` unless
    /// global.
    Torque {
        body_a: usize,
        body_b: usize,
        torque: Vec3,
        global: bool,
    },
}

/// A controller of the ControllerSet. ChParserOpenSim reads none of them
/// (the reader is commented out in ChParserOpenSim.cpp:145): the record is
/// kept, and the excitations come from [Model::apply_actuators] as in C++.
#[derive(Clone, Debug, PartialEq)]
pub struct Controller {
    /// The controller element, such as `PrescribedController`.
    pub type_name: String,
    pub name: String,
    /// `actuator_list`: actuator names, or `ALL`.
    pub actuators: Vec<String>,
    /// The value of each `Constant` of the `FunctionSet` of a
    /// PrescribedController, in order; `None` for another function.
    pub constants: Vec<Option<f64>>,
}

/// A named actuator of the ForceSet.
#[derive(Clone, Debug, PartialEq)]
pub struct Actuator {
    pub name: String,
    pub load: ActuatorLoad,
    /// `isDisabled`. OpenSim documents that a disabled force is not applied;
    /// ChParserOpenSim never reads the field, so under
    /// [Model::compiled_quirks] the actuator acts as an enabled one.
    pub disabled: bool,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub gravity: Vec3,
    pub bodies: Vec<Segment>,
    pub joints: Vec<Attachment>,
    /// ChParserOpenSim does not install CoordinateActuator loads: the ones
    /// whose coordinate names a single coordinate of the model.
    pub ignored_coordinate_actuators: Vec<String>,
    /// Point and torque actuators in document order.
    pub actuators: Vec<Actuator>,
    /// The records that ChParserOpenSim does not read, as (type, name) in
    /// document order: the objects of ConstraintSet and ContactGeometrySet
    /// and the forces other than PointActuator, TorqueActuator and a
    /// well-formed CoordinateActuator ("Unknown actuator type",
    /// ChParserOpenSim.cpp:300).
    pub skipped: Vec<(String, String)>,
    /// The ControllerSet records in document order; they drive nothing.
    pub controllers: Vec<Controller>,
    /// Set to true for the compiled C++ result ([Model::parse_with] also
    /// keeps the CustomJoint quaternions of non-unit axes). ChLoadBodyForce places a
    /// local `PointActuator` point in the frame of the center of mass
    /// (ChParserOpenSim.cpp:270), not in the body reference frame that
    /// OpenSim documents; the two differ by the `mass_center` offset.
    /// ChLoadBodyBodyTorque (ChParserOpenSim.cpp:290) applies the torque in a
    /// world-aligned frame that body A carries from its pose at assembly
    /// (ChLoadsBody.cpp:303), so a local axis turns by `R(t) R0^T` instead of
    /// `R(t)`, and a global axis becomes `R(t) R0^T R(t)^T axis`.
    pub compiled_quirks: bool,
    /// The lines that ChParserOpenSim::Parse writes to the console while it
    /// reads the document, in order; `true` marks a line written only with
    /// SetVerbose(true). [shapes::console] adds the lines of the shape stage.
    /// The line that prints two node addresses (ChParserOpenSim.cpp:159) is
    /// left out. Numbers are printed as by an output stream of precision 6.
    pub log: Vec<(bool, String)>,
}

fn flag(node: &Node, key: &str) -> Option<bool> {
    match text(find(node, key)?)? {
        "true" => Some(true),
        "false" => Some(false),
        _ => None,
    }
}

// Only a small, explicit set of fields can affect the equations. Reject
// unsupported records and ambiguous duplicate fields before evaluating them.
fn fields(node: &Node, names: &[&str]) -> Option<()> {
    let attribute = if node.name == "OpenSimDocument" {
        "Version"
    } else {
        "name"
    };
    if node.attrs.keys().any(|key| key != attribute)
        || !node.text.trim().is_empty()
        || node.children.len() > names.len()
    {
        return None;
    }
    let mut seen = BTreeSet::new();
    node.children
        .iter()
        .all(|n| names.contains(&n.name.as_str()) && seen.insert(&n.name))
        .then_some(())
}

fn find<'a>(node: &'a Node, name: &str) -> Option<&'a Node> {
    node.children.iter().find(|n| n.name == name)
}

fn text(node: &Node) -> Option<&str> {
    (node.children.is_empty() && node.attrs.is_empty()).then(|| node.text.trim())
}

fn name(node: &Node) -> Option<&str> {
    if node.attrs.len() != 1 {
        return None;
    }
    let s = node.attr("name")?;
    (!s.is_empty() && !s.chars().any(|c| c.is_control() || c.is_whitespace())).then_some(s)
}

fn objects(set: &Node) -> Option<&[Node]> {
    fields(set, &["objects", "groups"])?;
    let items = find(set, "objects")?;
    (items.attrs.is_empty() && items.text.trim().is_empty()).then_some(items.children.as_slice())
}

fn scalar(s: &str) -> Option<f64> {
    let v = s.parse::<f64>().ok()?;
    // Keep zero distinguishable from an underflowed speed or cross
    // moment, and keep inverse masses and principal moments finite.
    let mantissa = s.split(['e', 'E']).next()?;
    (v.is_normal() || (v == 0. && !mantissa.bytes().any(|b| matches!(b, b'1'..=b'9')))).then_some(v)
}

fn number(node: &Node, key: &str) -> Option<f64> {
    scalar(text(find(node, key)?)?)
}

fn vector(node: &Node, key: &str) -> Option<Vec3> {
    let mut values = text(find(node, key)?)?.split_whitespace();
    let v = Vec3::new(
        scalar(values.next()?)?,
        scalar(values.next()?)?,
        scalar(values.next()?)?,
    );
    values.next().is_none().then_some(v)
}

fn xyz(v: Vec3) -> Quat {
    Quat::from_axis_angle(Vec3::X, v.x)
        * Quat::from_axis_angle(Vec3::Y, v.y)
        * Quat::from_axis_angle(Vec3::Z, v.z)
}

fn coordinate(c: &Node) -> Option<f64> {
    coordinate_of(c, &["rotational"])
}

fn coordinate_of(c: &Node, motions: &[&str]) -> Option<f64> {
    fields(
        c,
        &[
            "motion_type",
            "default_value",
            "default_speed_value",
            "range",
            "clamped",
            "locked",
            "prescribed_function",
            "prescribed",
        ],
    )?;
    if c.name != "Coordinate" || name(c).is_none() {
        return None;
    }
    if let Some(n) = find(c, "motion_type") {
        if !motions.contains(&text(n)?) {
            return None;
        }
    }
    // ChParserOpenSim reads the default value only: the clamp, lock,
    // prescription, range and default speed of a coordinate are skipped (the
    // model starts at rest).
    number(c, "default_value")
}

/// ChQuaternion::Rotate and the rotation matrix of a ChFrame
/// (ChMatrix33::SetFromQuaternion), which agree with [Quat::rotate] for a
/// unit quaternion only. Used under compiled_quirks, where a non-unit
/// CustomJoint quaternion reaches the body frames.
pub(crate) fn chrono_rotate(q: Quat, a: Vec3) -> Vec3 {
    let (e0, e1, e2, e3) = (q.w, q.x, q.y, q.z);
    let (e0e0, e1e1, e2e2, e3e3) = (e0 * e0, e1 * e1, e2 * e2, e3 * e3);
    let (e0e1, e0e2, e0e3) = (e0 * e1, e0 * e2, e0 * e3);
    let (e1e2, e1e3, e2e3) = (e1 * e2, e1 * e3, e2 * e3);
    Vec3::new(
        ((e0e0 + e1e1) * 2. - 1.) * a.x + ((e1e2 - e0e3) * 2.) * a.y + ((e1e3 + e0e2) * 2.) * a.z,
        ((e1e2 + e0e3) * 2.) * a.x + ((e0e0 + e2e2) * 2. - 1.) * a.y + ((e2e3 - e0e1) * 2.) * a.z,
        ((e1e3 - e0e2) * 2.) * a.x + ((e2e3 + e0e1) * 2.) * a.y + ((e0e0 + e3e3) * 2. - 1.) * a.z,
    )
}

/// `a * b` of ChFrame (TransformLocalToParent), or of [Frame] by default.
fn compose(a: Frame, b: Frame, compiled_quirks: bool) -> Frame {
    if compiled_quirks {
        Frame {
            position: a.position + chrono_rotate(a.rotation, b.position),
            rotation: a.rotation * b.rotation,
        }
    } else {
        a * b
    }
}

/// ChFrame::GetInverse (the conjugate and the transposed matrix), or
/// [Frame::inverse] by default.
fn invert(f: Frame, compiled_quirks: bool) -> Frame {
    if compiled_quirks {
        let rotation = f.rotation.conjugate();
        Frame {
            position: -chrono_rotate(rotation, f.position),
            rotation,
        }
    } else {
        f.inverse()
    }
}

/// `Quat` of `QuatFromAngleAxis`, which does not normalize the axis.
fn angle_axis(angle: f64, axis: Vec3) -> Quat {
    let (sin, cos) = (angle / 2.).sin_cos();
    Quat {
        w: cos,
        x: axis.x * sin,
        y: axis.y * sin,
        z: axis.z * sin,
    }
}

/// The initial offset `X_F_M` of a CustomJoint from its SpatialTransform:
/// the first three TransformAxis rotate, the next ones translate, each applied
/// on the left. An axis with no coordinates is skipped unless its function is a
/// Constant; a LinearFunction, Constant, NaturalCubicSpline or SimmSpline
/// (a natural cubic spline) of the first coordinate gives the value. An axis
/// with another function is skipped, as ChParserOpenSim.cpp:548 documents (the
/// compiled loop never advances there and does not return).
fn custom_offset(
    j: &Node,
    values: &BTreeMap<&str, f64>,
    compiled_quirks: bool,
    log: &mut Vec<(bool, String)>,
) -> Option<Frame> {
    let transform = find(j, "SpatialTransform")?;
    if !transform.attrs.is_empty()
        || !transform.text.trim().is_empty()
        || transform.children.len() > 6
    {
        return None;
    }
    let mut offset = Frame::IDENTITY;
    for (index, axis_node) in transform.children.iter().enumerate() {
        fields(axis_node, &["coordinates", "axis", "function"])?;
        if axis_node.name != "TransformAxis" {
            return None;
        }
        let coordinates: Vec<&str> = text(find(axis_node, "coordinates")?)?
            .split_whitespace()
            .collect();
        let function = find(axis_node, "function")?;
        let [f] = function.children.as_slice() else {
            return None;
        };
        if coordinates.is_empty() && f.name != "Constant" {
            continue;
        }
        let axis = vector(axis_node, "axis")?;
        // OpenSim normalizes the axis of a TransformAxis. QuatFromAngleAxis
        // (ChParserOpenSim.cpp:556) does not: a rotation about an axis that
        // is not a unit vector gives a quaternion that is not a unit one
        // (ScapulothorachicJoint_Shoulder.osim has such axes). The default
        // normalizes the axis; compiled_quirks keeps the C++ quaternion.
        let axis = if index < 3 && !compiled_quirks {
            let norm = axis.norm();
            if norm <= 0. || !norm.is_finite() {
                return None;
            }
            axis / norm
        } else {
            axis
        };
        // A coordinate that the joint does not list has the value 0, as the
        // C++ map lookup gives.
        let q = coordinates
            .first()
            .map_or(0., |c| values.get(c).copied().unwrap_or(0.));
        let numbers = |key: &str| -> Option<Vec<f64>> {
            text(find(f, key)?)?
                .split_whitespace()
                .map(scalar)
                .collect()
        };
        let value = match f.name.as_str() {
            "LinearFunction" => {
                fields(f, &["coefficients"])?;
                let [a, b] = numbers("coefficients")?[..] else {
                    return None;
                };
                a * q + b
            }
            "Constant" => {
                fields(f, &["value"])?;
                number(f, "value")?
            }
            "NaturalCubicSpline" | "SimmSpline" => {
                fields(f, &["x", "y"])?;
                let (x, y) = (numbers("x")?, numbers("y")?);
                if x.len() != y.len() || x.len() > 4096 {
                    return None;
                }
                let natural = crate::cubic_spline::Boundary::Second(0.);
                crate::cubic_spline::CubicSpline::with_boundaries(&x, &y, natural, natural)?
                    .evaluate(q)?[0]
            }
            other => {
                log.push((
                    true,
                    format!(
                        "Unknown transform type: {other}, skipping initial position calculations."
                    ),
                ));
                continue;
            }
        };
        offset = if index < 3 {
            let r = angle_axis(value, axis);
            Frame {
                position: if compiled_quirks {
                    chrono_rotate(r, offset.position)
                } else {
                    r.rotate(offset.position)
                },
                rotation: r * offset.rotation,
            }
        } else {
            Frame {
                position: offset.position + axis * value,
                rotation: offset.rotation,
            }
        };
    }
    offset.position.is_finite().then_some(offset)
}

/// Kind, initial offset `X_F_M` and stand-in flag of a joint. A joint type
/// other than the four known ones becomes a spherical stand-in: a CustomJoint
/// with the offset of its SpatialTransform, any other type with none.
fn joint_offset<'a>(
    j: &'a Node,
    coordinate_counts: &mut BTreeMap<&'a str, usize>,
    compiled_quirks: bool,
    log: &mut Vec<(bool, String)>,
) -> Option<(Kind, Frame, bool)> {
    let coordinates = match find(j, "CoordinateSet") {
        None => &[][..],
        Some(set) => objects(set)?,
    };
    // Coordinate names can repeat across joints (spherical_revolute.osim)
    // but an actuator reference must resolve to a single coordinate.
    let mut local = BTreeSet::new();
    for c in coordinates {
        let key = name(c)?;
        if !local.insert(key) {
            return None;
        }
        *coordinate_counts.entry(key).or_default() += 1;
    }
    let rotation = |q: Quat| Frame {
        position: Vec3::ZERO,
        rotation: q,
    };
    Some(match (j.name.as_str(), coordinates) {
        ("PinJoint", [z]) => (
            Kind::Pin,
            rotation(Quat::from_axis_angle(Vec3::Z, coordinate(z)?)),
            false,
        ),
        ("BallJoint", [x, y, z]) => (
            Kind::Ball,
            rotation(xyz(Vec3::new(
                coordinate(x)?,
                coordinate(y)?,
                coordinate(z)?,
            ))),
            false,
        ),
        ("UniversalJoint", [x, y]) => (
            Kind::Universal,
            rotation(xyz(Vec3::new(coordinate(x)?, coordinate(y)?, 0.))),
            false,
        ),
        ("WeldJoint", []) => (Kind::Weld, Frame::IDENTITY, false),
        ("PinJoint" | "BallJoint" | "UniversalJoint" | "WeldJoint", _) => return None,
        ("CustomJoint", _) => {
            let mut values = BTreeMap::new();
            for c in coordinates {
                values.insert(
                    name(c)?,
                    coordinate_of(c, &["rotational", "translational", "coupled"])?,
                );
            }
            (
                Kind::Ball,
                custom_offset(j, &values, compiled_quirks, log)?,
                true,
            )
        }
        (other, _) if !other.is_empty() && other.ends_with("Joint") => {
            (Kind::Ball, Frame::IDENTITY, true)
        }
        _ => return None,
    })
}

/// The mesh file names of a `VisibleObject` (ChParserOpenSim.cpp:652):
/// `Some(None)` when ChParserOpenSim would dereference a missing node.
/// At most 4096 objects; each name is one line of at most 4096 bytes.
fn visible_meshes(v: &Node) -> Option<Option<Vec<String>>> {
    let Some(items) = find(v, "GeometrySet").and_then(|g| find(g, "objects")) else {
        return Some(None);
    };
    if items.children.len() > 4096 {
        return None;
    }
    let mut out = Vec::with_capacity(items.children.len());
    for g in &items.children {
        let Some(file) = find(g, "geometry_file") else {
            return Some(None);
        };
        // rapidxml returns the text as written: an element has no value.
        let file = if file.children.is_empty() {
            file.text.as_str()
        } else {
            ""
        };
        if file.len() > 4096 || file.chars().any(|c| c == '\n' || c == '\r' || c == '\0') {
            return None;
        }
        out.push(file.to_owned());
    }
    Some(Some(out))
}

fn controller(c: &Node) -> Option<Controller> {
    let mut record = Controller {
        type_name: c.name.clone(),
        name: name(c)?.into(),
        actuators: vec![],
        constants: vec![],
    };
    if c.name == "PrescribedController" {
        fields(c, &["actuator_list", "FunctionSet", "isDisabled"])?;
        record.actuators = text(find(c, "actuator_list")?)?
            .split_whitespace()
            .map(str::to_owned)
            .collect();
        if let Some(set) = find(c, "FunctionSet") {
            let functions = objects(set)?;
            if functions.len() > 4096 {
                return None;
            }
            for f in functions {
                record.constants.push(match f.name.as_str() {
                    "Constant" => {
                        fields(f, &["value"])?;
                        Some(number(f, "value")?)
                    }
                    _ => None,
                });
            }
        }
    }
    Some(record)
}

impl Model {
    /// Parse an OpenSimDocument version 30000 in meters and newtons.
    /// The fixed base comes first. Each child must follow its parent.
    pub fn parse(xml: &str) -> Option<Self> {
        Self::parse_with(xml, false)
    }

    /// [Model::parse] with [Model::compiled_quirks] set from the start: a
    /// CustomJoint rotation about an axis that is not a unit vector then
    /// keeps the quaternion of the C++, which is not a unit one.
    pub fn parse_with(xml: &str, compiled_quirks: bool) -> Option<Self> {
        let doc = parse_data(xml).ok()?;
        fields(&doc, &["Model"])?;
        if doc.name != "OpenSimDocument" || doc.attr("Version")? != "30000" {
            return None;
        }
        let model = find(&doc, "Model")?;
        // The parser reads the units, the gravity, the BodySet and the
        // ForceSet; each must be unique. It ignores every other field of the
        // model (defaults, MarkerSet, ComponentSet, ProbeSet, ...), which may
        // repeat (the actuator demo decks repeat the ControllerSet).
        let read = [
            "length_units",
            "force_units",
            "gravity",
            "BodySet",
            "ConstraintSet",
            "ForceSet",
            "ContactGeometrySet",
        ];
        if model.attrs.keys().any(|key| key != "name") || !model.text.trim().is_empty() {
            return None;
        }
        let mut seen = BTreeSet::new();
        for n in &model.children {
            if read.contains(&n.name.as_str()) && !seen.insert(&n.name) {
                return None;
            }
        }
        if text(find(model, "length_units")?)? != "meters"
            || text(find(model, "force_units")?)? != "N"
        {
            return None;
        }
        let mut skipped = Vec::new();
        for key in ["ConstraintSet", "ContactGeometrySet"] {
            if let Some(set) = find(model, key) {
                // The C++ never reads these records: a nameless one is skipped too.
                for c in objects(set)? {
                    skipped.push((c.name.clone(), name(c).unwrap_or_default().to_owned()));
                }
            }
        }
        let mut result = Self {
            name: name(model)?.into(),
            gravity: vector(model, "gravity")?,
            bodies: vec![],
            joints: vec![],
            ignored_coordinate_actuators: vec![],
            actuators: vec![],
            skipped,
            controllers: vec![],
            compiled_quirks,
            log: vec![],
        };
        for set in model.children.iter().filter(|n| n.name == "ControllerSet") {
            for c in objects(set)? {
                if result.controllers.len() >= 4096 {
                    return None;
                }
                result.controllers.push(controller(c)?);
            }
        }
        let bodies = objects(find(model, "BodySet")?)?;
        if !(1..=4096).contains(&bodies.len()) {
            return None;
        }
        let mut indices = BTreeMap::new();
        let mut coordinate_counts = BTreeMap::new();
        for (i, b) in bodies.iter().enumerate() {
            if b.name != "Body" {
                return None;
            }
            fields(
                b,
                &[
                    "mass",
                    "mass_center",
                    "inertia_xx",
                    "inertia_yy",
                    "inertia_zz",
                    "inertia_xy",
                    "inertia_xz",
                    "inertia_yz",
                    "Joint",
                    "VisibleObject",
                    "WrapObjectSet",
                ],
            )?;
            let mass = number(b, "mass")?;
            let mass_center = vector(b, "mass_center")?;
            let inertia = Vec3::new(
                number(b, "inertia_xx")?,
                number(b, "inertia_yy")?,
                number(b, "inertia_zz")?,
            );
            let products = Vec3::new(
                number(b, "inertia_xy")?,
                number(b, "inertia_xz")?,
                number(b, "inertia_yz")?,
            );
            if !products.is_finite() || (i == 0 && products != Vec3::ZERO) {
                return None;
            }
            let joint = find(b, "Joint")?;
            if !joint.attrs.is_empty() || !joint.text.trim().is_empty() {
                return None;
            }
            let meshes = match find(b, "VisibleObject") {
                None => Some(vec![]),
                Some(v) => visible_meshes(v)?,
            };
            result.log.push((true, format!("New body {}", name(b)?)));
            let reference = if i == 0 {
                if mass != 0.
                    || mass_center != Vec3::ZERO
                    || inertia != Vec3::ZERO
                    || !joint.children.is_empty()
                {
                    return None;
                }
                result.log.push((true, "No joints for this body ".into()));
                Frame::IDENTITY
            } else {
                if mass <= 0. || inertia.x <= 0. || inertia.y <= 0. || inertia.z <= 0. {
                    return None;
                }
                let [j] = joint.children.as_slice() else {
                    return None;
                };
                let known = [
                    "parent_body",
                    "location_in_parent",
                    "orientation_in_parent",
                    "location",
                    "orientation",
                    "CoordinateSet",
                    "reverse",
                    "SpatialTransform",
                ];
                match j.name.as_str() {
                    // A SpatialTransform of a known type is ignored, as in C++.
                    "CustomJoint" | "PinJoint" | "BallJoint" | "UniversalJoint" | "WeldJoint" => {
                        fields(j, &known)?
                    }
                    // A stand-in ignores the fields of its own type; the
                    // fields that it reads must still be unique.
                    _ => {
                        for key in &known[..7] {
                            if j.children.iter().filter(|n| n.name == *key).count() > 1 {
                                return None;
                            }
                        }
                    }
                }
                // A repeated joint name keeps both joints, as the links of the
                // C++ system (its report keeps the first, ChParserOpenSim.cpp:648).
                name(j)?;
                if find(j, "reverse").is_some_and(|r| text(r) != Some("false")) {
                    return None;
                }
                let parent_name = text(find(j, "parent_body")?)?;
                let parent: usize = *indices.get(parent_name)?;
                result
                    .log
                    .push((true, format!("Making a {} with {parent_name}", j.name)));
                result.log.push((true, "other body found!".into()));
                let in_parent = Frame::new(
                    vector(j, "location_in_parent")?,
                    xyz(vector(j, "orientation_in_parent")?),
                );
                let frame = compose(result.bodies[parent].reference, in_parent, compiled_quirks);
                let (kind, offset, standin) =
                    joint_offset(j, &mut coordinate_counts, compiled_quirks, &mut result.log)?;
                let child = Frame::new(vector(j, "location")?, xyz(vector(j, "orientation")?));
                let reference = compose(
                    compose(frame, offset, compiled_quirks),
                    invert(child, compiled_quirks),
                    compiled_quirks,
                );
                let p = &result.bodies[parent];
                let parent_center = compose(
                    p.reference,
                    Frame::new(p.mass_center, Quat::IDENTITY),
                    compiled_quirks,
                );
                let pose = |f: Frame| {
                    let (v, q) = (f.position, f.rotation);
                    [v.x, v.y, v.z, q.w, q.x, q.y, q.z].map(shapes::stream)
                };
                let line = |label: &str, f: Frame| {
                    let v = pose(f);
                    format!(
                        "{label}{},{},{}|{},{},{},{}",
                        v[0], v[1], v[2], v[3], v[4], v[5], v[6]
                    )
                };
                result
                    .log
                    .push((true, line("Parent is at global ", parent_center)));
                result
                    .log
                    .push((true, line("Joint is at parent ", in_parent)));
                result.log.push((true, line("Joint is at global ", frame)));
                result.log.push((true, line("Joint is at child ", child)));
                let v = pose(reference);
                result.log.push((
                    true,
                    format!("Putting body {} at {},{},{}", name(b)?, v[0], v[1], v[2]),
                ));
                result.log.push((
                    true,
                    format!("Orientation is {},{},{},{}", v[3], v[4], v[5], v[6]),
                ));
                if standin {
                    result.log.push((
                        false,
                        format!(
                            "Unknown Joint type {} between {} and {} -- making spherical standin.",
                            j.name,
                            p.name,
                            name(b)?
                        ),
                    ));
                }
                // The marker of the link on the child body (GetFrame2Abs):
                // ChMarker::ImposeAbsoluteTransform takes the joint frame into
                // the frame of the mass center and back. With a unit
                // quaternion that returns the joint frame; under
                // compiled_quirks a non-unit quaternion scales it.
                let frame = if compiled_quirks {
                    let center = compose(reference, Frame::new(mass_center, Quat::IDENTITY), true);
                    let q = center.rotation;
                    let local = Frame {
                        position: chrono_rotate(q.conjugate(), frame.position - center.position),
                        rotation: q.conjugate() * frame.rotation,
                    };
                    compose(center, local, true)
                } else {
                    frame
                };
                result.joints.push(Attachment {
                    name: name(j)?.into(),
                    type_name: j.name.clone(),
                    standin,
                    kind,
                    parent,
                    child: i,
                    frame,
                });
                reference
            };
            if !reference.transform_point(mass_center).is_finite()
                || indices.insert(name(b)?, i).is_some()
            {
                return None;
            }
            result.bodies.push(Segment {
                name: name(b)?.into(),
                mass,
                mass_center,
                inertia,
                products,
                reference,
                meshes,
            });
        }
        let force_set = find(model, "ForceSet").filter(|set| find(set, "objects").is_some());
        if force_set.is_none() {
            result.log.push((false, "No forces detected.".into()));
        }
        if let Some(set) = force_set {
            let mut actuators = BTreeSet::new();
            let body = |f: &Node, key: &str| indices.get(text(find(f, key)?)?).copied();
            // The fields that OpenSim gives every actuator and that ChParserOpenSim never reads.
            let optional = |f: &Node| -> Option<bool> {
                if let Some(n) = find(f, "min_control") {
                    scalar(text(n)?)?;
                }
                if let Some(n) = find(f, "max_control") {
                    scalar(text(n)?)?;
                }
                match find(f, "isDisabled") {
                    None => Some(false),
                    Some(_) => flag(f, "isDisabled"),
                }
            };
            let required = |f: &Node, keys: &[&str]| keys.iter().all(|k| find(f, k).is_some());
            for f in objects(set)? {
                if !actuators.insert(name(f)?) {
                    return None;
                }
                let load = match f.name.as_str() {
                    "PointActuator" => {
                        let keys = [
                            "body",
                            "point",
                            "point_is_global",
                            "direction",
                            "force_is_global",
                            "optimal_force",
                            "isDisabled",
                            "min_control",
                            "max_control",
                        ];
                        fields(f, &keys)?;
                        if !required(f, &keys[..6]) {
                            return None;
                        }
                        result.log.push((false, format!("Actuator {}", name(f)?)));
                        ActuatorLoad::Point {
                            body: body(f, "body")?,
                            point: vector(f, "point")?,
                            point_global: flag(f, "point_is_global")?,
                            force: vector(f, "direction")? * number(f, "optimal_force")?,
                            force_global: flag(f, "force_is_global")?,
                        }
                    }
                    "TorqueActuator" => {
                        let keys = [
                            "bodyA",
                            "bodyB",
                            "torque_is_global",
                            "axis",
                            "optimal_force",
                            "isDisabled",
                            "min_control",
                            "max_control",
                        ];
                        fields(f, &keys)?;
                        if !required(f, &keys[..5]) {
                            return None;
                        }
                        let (body_a, body_b) = (body(f, "bodyA")?, body(f, "bodyB")?);
                        if body_a == body_b {
                            return None;
                        }
                        ActuatorLoad::Torque {
                            body_a,
                            body_b,
                            torque: vector(f, "axis")? * number(f, "optimal_force")?,
                            global: flag(f, "torque_is_global")?,
                        }
                    }
                    // A CoordinateActuator of one known coordinate is listed
                    // apart; any other one is skipped like the unknown forces.
                    "CoordinateActuator" => {
                        let keys = [
                            "isDisabled",
                            "min_control",
                            "max_control",
                            "coordinate",
                            "optimal_force",
                        ];
                        let unique = fields(f, &keys).is_some()
                            && find(f, "coordinate")
                                .and_then(text)
                                .is_some_and(|c| coordinate_counts.get(c) == Some(&1));
                        if unique {
                            result.ignored_coordinate_actuators.push(name(f)?.into());
                        } else {
                            result.skipped.push((f.name.clone(), name(f)?.to_owned()));
                        }
                        result
                            .log
                            .push((false, format!("Unknown actuator type: {}", f.name)));
                        continue;
                    }
                    _ => {
                        result.skipped.push((f.name.clone(), name(f)?.to_owned()));
                        result
                            .log
                            .push((false, format!("Unknown actuator type: {}", f.name)));
                        continue;
                    }
                };
                let disabled = optional(f)?;
                let finite = match load {
                    ActuatorLoad::Point { point, force, .. } => {
                        point.is_finite() && force.is_finite()
                    }
                    ActuatorLoad::Torque { torque, .. } => torque.is_finite(),
                };
                if !finite {
                    return None;
                }
                result.actuators.push(Actuator {
                    name: name(f)?.into(),
                    load,
                    disabled,
                });
            }
        }
        Some(result)
    }

    /// Place the actuator loads on the bodies of `world`, built by
    /// [Self::system], for its next step. `excitations` holds one modulation
    /// per actuator in document order: the value of its excitation function
    /// at the start time of the step (ChParserOpenSim uses 0 unless the
    /// actuators are activated, then 1). The loads use the body poses at the
    /// start of the step. Loads on the fixed base have no effect. Returns
    /// false and changes nothing for a wrong count, a modulation that is not
    /// finite or a world with other bodies.
    pub fn apply_actuators(&self, world: &mut System, excitations: &[f64]) -> bool {
        if excitations.len() != self.actuators.len()
            || !excitations.iter().all(|e| e.is_finite())
            || world.bodies().len() != self.bodies.len()
        {
            return false;
        }
        let mut loads = vec![(Vec3::ZERO, Vec3::ZERO); self.bodies.len()];
        for (actuator, &scale) in self.actuators.iter().zip(excitations) {
            let scale = if actuator.disabled && !self.compiled_quirks {
                0.
            } else {
                scale
            };
            let bodies = world.bodies();
            match actuator.load {
                ActuatorLoad::Point {
                    body,
                    point,
                    point_global,
                    force,
                    force_global,
                } => {
                    let b = &bodies[body];
                    let com = Frame::new(b.position, b.orientation);
                    let force = if force_global {
                        force
                    } else {
                        com.rotation.rotate(force)
                    } * scale;
                    let at = if point_global {
                        point
                    } else if self.compiled_quirks {
                        com.transform_point(point)
                    } else {
                        b.reference_moving_frame().frame.transform_point(point)
                    };
                    loads[body].0 += force;
                    loads[body].1 += (at - b.position).cross(force);
                }
                ActuatorLoad::Torque {
                    body_a,
                    body_b,
                    torque,
                    global,
                } => {
                    let now = bodies[body_a].orientation;
                    let torque = if self.compiled_quirks {
                        // ChLoadBodyBody carries a world-aligned frame on body A from
                        // its pose at assembly: R(t) R0^T, applied to the local axis,
                        // or to R(t)^T times a global one.
                        let carried = now * self.bodies[body_a].reference.rotation.conjugate();
                        carried.rotate(if global {
                            now.conjugate().rotate(torque)
                        } else {
                            torque
                        })
                    } else if global {
                        torque
                    } else {
                        now.rotate(torque)
                    } * scale;
                    loads[body_a].1 += torque;
                    loads[body_b].1 -= torque;
                }
            }
        }
        if !loads.iter().all(|(f, t)| f.is_finite() && t.is_finite()) {
            return false;
        }
        for (i, (force, torque)) in loads.into_iter().enumerate() {
            if let Some(body) = world.body_mut(i).filter(|b| !b.fixed) {
                body.apply_force(force);
                body.apply_torque(torque);
            }
        }
        true
    }

    /// Build a new collision-free, gravity-loaded world. The fixed base
    /// keeps the solver's unit placeholder for mass and principal moments.
    /// A body with products of inertia gets its principal axes.
    pub fn system(&self) -> Option<System> {
        let mut world = System::new(self.gravity);
        world.joint_solver = Solver::ChronoPsor;
        for b in &self.bodies {
            let fixed = b.mass == 0.;
            let body = if !fixed && b.products != Vec3::ZERO {
                // A full inertia tensor: the body frame is the frame of the
                // principal axes at the mass center.
                let center = b.reference * Frame::new(b.mass_center, Quat::IDENTITY);
                Body::from_local_inertia(b.mass, center, b.inertia, b.products).ok()?
            } else {
                let mut body = Body::new(if fixed { 1. } else { b.mass }, Vec3::ZERO).ok()?;
                body.fixed = fixed;
                if !fixed {
                    body.inertia = b.inertia;
                }
                body.set_com_to_reference(Frame::new(b.mass_center, Quat::IDENTITY))
                    .ok()?;
                body.set_reference_to_world(b.reference).ok()?;
                body
            };
            world.add_body(body);
        }
        for link in &self.joints {
            let (a, b, f) = (link.parent, link.child, link.frame);
            let bodies = world.bodies();
            let constraint = match link.kind {
                Kind::Pin => Joint::lock_revolute(a, b, f, bodies),
                Kind::Ball => Joint::spherical(a, b, f.position, bodies),
                Kind::Universal => Joint::universal(
                    a,
                    b,
                    f.position,
                    f.rotation.rotate(Vec3::X),
                    f.rotation.rotate(Vec3::Y),
                    bodies,
                ),
                Kind::Weld => Joint::weld(a, b, bodies),
            }?;
            world.joints.push(constraint);
        }
        Some(world)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DECK: &str = include_str!("../tests/parser-opensim-actuators.osim");

    // The deck with the twist reaction on the moving weight instead of the ground.
    fn moving_deck() -> String {
        DECK.replacen(
            "<bodyB>ground</bodyB>\n        <torque_is_global>false",
            "<bodyB>weight</bodyB>\n        <torque_is_global>false",
            1,
        )
    }

    // Force and torque on each body after `apply_actuators` with one active actuator.
    fn loads(model: &Model, active: usize) -> Vec<(Vec3, Vec3)> {
        let mut world = model.system().unwrap();
        let mut excitations = vec![0.; model.actuators.len()];
        excitations[active] = 1.;
        assert!(model.apply_actuators(&mut world, &excitations));
        world.bodies().iter().map(Body::accumulated_loads).collect()
    }

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-13, "{a:?} vs {b:?}");
    }

    /// The world inertia tensor of a body built from a deck with products of inertia equals the deck tensor about
    /// the mass center, turned by the body reference frame: the numbers of the body clavicle of
    /// ScapulothorachicJoint_Shoulder.osim on the lever of the parser deck, whose universal joint turns it.
    #[test]
    fn products_of_inertia_keep_the_deck_tensor_in_the_world() {
        let deck = include_str!("../tests/parser-opensim.osim").replacen(
            "<mass>2</mass><mass_center>0.125 0 -0.25</mass_center>\n        <inertia_xx>1</inertia_xx><inertia_yy>1.5</inertia_yy><inertia_zz>2</inertia_zz>\n        <inertia_xy>0</inertia_xy><inertia_xz>0</inertia_xz><inertia_yz>0</inertia_yz>",
            "<mass>0.156</mass><mass_center> -0.02172 0.01007 0.06704</mass_center>\n        <inertia_xx>6.4e-006</inertia_xx><inertia_yy>2.63e-005</inertia_yy><inertia_zz>2.43e-005</inertia_zz>\n        <inertia_xy>-6.7e-006</inertia_xy><inertia_xz>-9.5e-006</inertia_xz><inertia_yz>2.9e-006</inertia_yz>",
            1,
        );
        let model = Model::parse(&deck).unwrap();
        let lever = &model.bodies[1];
        assert_eq!(lever.products, Vec3::new(-6.7e-6, -9.5e-6, 2.9e-6));
        let world = model.system().unwrap();
        let body = &world.bodies()[1];
        let deck_tensor = |v: Vec3| {
            let (d, p) = (lever.inertia, lever.products);
            Vec3::new(
                d.x * v.x + p.x * v.y + p.y * v.z,
                p.x * v.x + d.y * v.y + p.z * v.z,
                p.y * v.x + p.z * v.y + d.z * v.z,
            )
        };
        let r = lever.reference.rotation;
        assert!(
            r.rotate(Vec3::X).dot(Vec3::X) < 0.999,
            "the reference frame must turn the body"
        );
        let mut largest = 0f64;
        for e in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.3, -0.5, 0.8)] {
            let local = body.orientation.conjugate().rotate(e);
            let principal = Vec3::new(
                local.x * body.inertia.x,
                local.y * body.inertia.y,
                local.z * body.inertia.z,
            );
            let mine = body.orientation.rotate(principal);
            let want = r.rotate(deck_tensor(r.conjugate().rotate(e)));
            largest = largest.max((mine - want).norm());
        }
        assert!(largest < 1e-17, "{largest:e}");
        let center = lever.reference.position + r.rotate(lever.mass_center);
        assert!((body.position - center).norm() < 1e-15);
        // A tensor that is not positive definite is refused.
        let bad = deck.replacen(
            "<inertia_xy>-6.7e-006</inertia_xy>",
            "<inertia_xy>-6.7e-003</inertia_xy>",
            1,
        );
        assert!(Model::parse(&bad).is_none_or(|m| m.system().is_none()));
    }

    #[test]
    fn torque_axes_follow_the_documented_and_the_compiled_frames() {
        let mut model = Model::parse(&moving_deck()).unwrap();
        let world = model.system().unwrap();
        let (lever, weight) = (world.bodies()[1].orientation, world.bodies()[2].orientation);
        assert!((lever.rotate(Vec3::Z) - Vec3::Z).norm() > 0.1);
        let ActuatorLoad::Torque { torque: twist, .. } = model.actuators[2].load else {
            panic!("twist is a torque actuator");
        };
        let ActuatorLoad::Torque { torque: spin, .. } = model.actuators[3].load else {
            panic!("spin is a torque actuator");
        };
        // Documented: a local axis turns with body A, a global axis stays, and
        // body B takes the opposite torque.
        let l = loads(&model, 2);
        near(l[1].1, lever.rotate(twist));
        near(l[2].1, -lever.rotate(twist));
        assert_eq!(l[0], (Vec3::ZERO, Vec3::ZERO));
        near(loads(&model, 3)[2].1, spin);
        // Compiled: the frame carried on body A starts world-aligned, so at
        // assembly a local axis acts as a world axis and a global axis turns
        // by the transpose of the body A rotation.
        model.compiled_quirks = true;
        let l = loads(&model, 2);
        near(l[1].1, twist);
        near(l[2].1, -twist);
        near(loads(&model, 3)[2].1, weight.conjugate().rotate(spin));
    }
}
