//! OpenSim 3 rigid joint trees with ChParserOpenSim frame conventions.
//!
//! The document specifies joint frames relative to reference frames, not
//! centers of mass. Angles are in radians and follow intrinsic XYZ order.
//! The model is at rest and has no collision or display geometry.
use crate::joints::{Joint, Solver};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::{Body, System};
use crate::xml::{parse_data, Node};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Debug)]
pub struct Segment {
    pub name: String,
    /// Declared mass. A zero mass identifies the fixed base.
    pub mass: f64,
    pub inertia: Vec3,
    pub mass_center: Vec3,
    /// Initial world pose of the body reference frame.
    pub reference: Frame,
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
    pub kind: Kind,
    pub parent: usize,
    pub child: usize,
    /// Initial joint pose in world space, before the coordinate offset.
    pub frame: Frame,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub gravity: Vec3,
    pub bodies: Vec<Segment>,
    pub joints: Vec<Attachment>,
    /// ChParserOpenSim does not install CoordinateActuator loads.
    pub ignored_coordinate_actuators: Vec<String>,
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
    for (key, expected) in [
        ("motion_type", "rotational"),
        ("clamped", "false"),
        ("locked", "false"),
        ("prescribed", "false"),
        ("prescribed_function", ""),
    ] {
        if let Some(n) = find(c, key) {
            if text(n)? != expected {
                return None;
            }
        }
    }
    if let Some(speed) = find(c, "default_speed_value") {
        if scalar(text(speed)?)? != 0. {
            return None;
        }
    }
    if let Some(range) = find(c, "range") {
        let mut values = text(range)?.split_whitespace();
        let min = scalar(values.next()?)?;
        let max = scalar(values.next()?)?;
        if min > max || values.next().is_some() {
            return None;
        }
    }
    number(c, "default_value")
}

fn joint_offset<'a>(
    j: &'a Node,
    coordinate_counts: &mut BTreeMap<&'a str, usize>,
) -> Option<(Kind, Quat)> {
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
    Some(match (j.name.as_str(), coordinates) {
        ("PinJoint", [z]) => (Kind::Pin, Quat::from_axis_angle(Vec3::Z, coordinate(z)?)),
        ("BallJoint", [x, y, z]) => (
            Kind::Ball,
            xyz(Vec3::new(coordinate(x)?, coordinate(y)?, coordinate(z)?)),
        ),
        ("UniversalJoint", [x, y]) => (
            Kind::Universal,
            xyz(Vec3::new(coordinate(x)?, coordinate(y)?, 0.)),
        ),
        ("WeldJoint", []) => (Kind::Weld, Quat::IDENTITY),
        _ => return None,
    })
}

impl Model {
    /// Parse an OpenSimDocument version 30000 in meters and newtons.
    /// The fixed base comes first. Each child must follow its parent.
    pub fn parse(xml: &str) -> Option<Self> {
        let doc = parse_data(xml).ok()?;
        fields(&doc, &["Model"])?;
        if doc.name != "OpenSimDocument" || doc.attr("Version")? != "30000" {
            return None;
        }
        let model = find(&doc, "Model")?;
        fields(
            model,
            &[
                "credits",
                "publications",
                "length_units",
                "force_units",
                "gravity",
                "BodySet",
                "ConstraintSet",
                "ControllerSet",
                "ForceSet",
                "MarkerSet",
                "ContactGeometrySet",
            ],
        )?;
        if text(find(model, "length_units")?)? != "meters"
            || text(find(model, "force_units")?)? != "N"
        {
            return None;
        }
        for key in ["ConstraintSet", "ControllerSet", "ContactGeometrySet"] {
            if let Some(set) = find(model, key) {
                if !objects(set)?.is_empty() {
                    return None;
                }
            }
        }
        let mut result = Self {
            name: name(model)?.into(),
            gravity: vector(model, "gravity")?,
            bodies: vec![],
            joints: vec![],
            ignored_coordinate_actuators: vec![],
        };
        let bodies = objects(find(model, "BodySet")?)?;
        if !(1..=4096).contains(&bodies.len()) {
            return None;
        }
        let mut indices = BTreeMap::new();
        let mut joint_names = BTreeSet::new();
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
            for k in ["inertia_xy", "inertia_xz", "inertia_yz"] {
                if number(b, k)? != 0. {
                    return None;
                }
            }
            let joint = find(b, "Joint")?;
            if !joint.attrs.is_empty() || !joint.text.trim().is_empty() {
                return None;
            }
            let reference = if i == 0 {
                if mass != 0.
                    || mass_center != Vec3::ZERO
                    || inertia != Vec3::ZERO
                    || !joint.children.is_empty()
                {
                    return None;
                }
                Frame::IDENTITY
            } else {
                if mass <= 0. || inertia.x <= 0. || inertia.y <= 0. || inertia.z <= 0. {
                    return None;
                }
                let [j] = joint.children.as_slice() else {
                    return None;
                };
                fields(
                    j,
                    &[
                        "parent_body",
                        "location_in_parent",
                        "orientation_in_parent",
                        "location",
                        "orientation",
                        "CoordinateSet",
                        "reverse",
                    ],
                )?;
                if !joint_names.insert(name(j)?)
                    || find(j, "reverse").is_some_and(|r| text(r) != Some("false"))
                {
                    return None;
                }
                let parent: usize = *indices.get(text(find(j, "parent_body")?)?)?;
                let frame = result.bodies[parent].reference
                    * Frame::new(
                        vector(j, "location_in_parent")?,
                        xyz(vector(j, "orientation_in_parent")?),
                    );
                let (kind, offset) = joint_offset(j, &mut coordinate_counts)?;
                let child = Frame::new(vector(j, "location")?, xyz(vector(j, "orientation")?));
                result.joints.push(Attachment {
                    name: name(j)?.into(),
                    kind,
                    parent,
                    child: i,
                    frame,
                });
                frame * Frame::new(Vec3::ZERO, offset) * child.inverse()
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
                reference,
            });
        }
        if let Some(set) = find(model, "ForceSet") {
            let mut actuators = BTreeSet::new();
            for f in objects(set)? {
                fields(
                    f,
                    &[
                        "isDisabled",
                        "min_control",
                        "max_control",
                        "coordinate",
                        "optimal_force",
                    ],
                )?;
                if f.name != "CoordinateActuator"
                    || !actuators.insert(name(f)?)
                    || coordinate_counts.get(text(find(f, "coordinate")?)?) != Some(&1)
                {
                    return None;
                }
                result.ignored_coordinate_actuators.push(name(f)?.into());
            }
        }
        Some(result)
    }

    /// Build a new collision-free, gravity-loaded world. The fixed base
    /// keeps the solver's unit placeholder for mass and principal moments.
    pub fn system(&self) -> Option<System> {
        let mut world = System::new(self.gravity);
        world.joint_solver = Solver::ChronoPsor;
        for b in &self.bodies {
            let fixed = b.mass == 0.;
            let mut body = Body::new(if fixed { 1. } else { b.mass }, Vec3::ZERO).ok()?;
            body.fixed = fixed;
            if !fixed {
                body.inertia = b.inertia;
            }
            body.set_com_to_reference(Frame::new(b.mass_center, Quat::IDENTITY))
                .ok()?;
            body.set_reference_to_world(b.reference).ok()?;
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
