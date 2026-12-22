//! OpenSim 3 rigid joint trees with ChParserOpenSim frame conventions.
//!
//! The document specifies joint frames relative to reference frames, not
//! centers of mass. Angles are in radians and follow intrinsic XYZ order.
//! The model is at rest and has no collision or display geometry.
//! `PointActuator` and `TorqueActuator` records become [Actuator] loads
//! that [Model::apply_actuators] places on the bodies before a step, as the
//! `ChLoadBodyForce` and `ChLoadBodyBodyTorque` of ChParserOpenSim do.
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

/// A named actuator of the ForceSet.
#[derive(Clone, Debug, PartialEq)]
pub struct Actuator {
    pub name: String,
    pub load: ActuatorLoad,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub gravity: Vec3,
    pub bodies: Vec<Segment>,
    pub joints: Vec<Attachment>,
    /// ChParserOpenSim does not install CoordinateActuator loads.
    pub ignored_coordinate_actuators: Vec<String>,
    /// Point and torque actuators in document order.
    pub actuators: Vec<Actuator>,
    /// Set to true for the compiled C++ result. ChLoadBodyForce places a
    /// local `PointActuator` point in the frame of the center of mass
    /// (ChParserOpenSim.cpp:270), not in the body reference frame that
    /// OpenSim documents; the two differ by the `mass_center` offset.
    /// ChLoadBodyBodyTorque (ChParserOpenSim.cpp:290) applies the torque in a
    /// world-aligned frame that body A carries from its pose at assembly
    /// (ChLoadsBody.cpp:303), so a local axis turns by `R(t) R0^T` instead of
    /// `R(t)`, and a global axis becomes `R(t) R0^T R(t)^T axis`.
    pub compiled_quirks: bool,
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
            actuators: vec![],
            compiled_quirks: false,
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
            let body = |f: &Node, key: &str| indices.get(text(find(f, key)?)?).copied();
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
                        ];
                        fields(f, &keys)?;
                        if f.children.len() != keys.len() {
                            return None;
                        }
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
                        ];
                        fields(f, &keys)?;
                        if f.children.len() != keys.len() {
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
                    "CoordinateActuator" => {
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
                        if coordinate_counts.get(text(find(f, "coordinate")?)?) != Some(&1) {
                            return None;
                        }
                        result.ignored_coordinate_actuators.push(name(f)?.into());
                        continue;
                    }
                    _ => return None,
                };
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
