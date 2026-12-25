//! URDF link trees, kinematics and fixed or floating-base dynamics.
use crate::math::{Frame, Vec3};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Fixed,
    Continuous,
    Revolute,
    Prismatic,
}

#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub kind: Kind,
    pub parent: usize,
    pub child: usize,
    pub origin: Frame,
    pub axis: Vec3,
    pub limits: Option<(f64, f64)>,
    pub effort: Option<f64>,
    pub velocity: Option<f64>,
    pub damping: f64,
    pub friction: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Inertial {
    pub mass: f64,
    pub origin: Frame,
    pub inertia: crate::composite::Tensor,
}

#[derive(Clone, Debug)]
pub struct Link {
    pub name: String,
    pub inertial: Option<Inertial>,
    pub collisions: Vec<Collider>,
}

#[derive(Clone, Debug)]
pub struct Robot {
    pub name: String,
    pub links: Vec<Link>,
    pub joints: Vec<Joint>,
    pub root: usize,
    // Joint indices in parent-first traversal order.
    order: Vec<usize>,
    // Validated triangle surfaces for the attached collision assets.
    surfaces: assets::Surfaces,
    // Sweep radii belong to link instances, even if their assets are shared.
    mesh_sweep_radii: BTreeMap<usize, f64>,
}

type Result<T> = std::result::Result<T, String>;

/// Joint coordinates and rates, in joint declaration order.
#[derive(Clone, Debug, PartialEq)]
pub struct JointState {
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
}

/// Free root pose and velocities in world axes, plus relative joint motion.
#[derive(Clone, Debug, PartialEq)]
pub struct FloatingState {
    pub root: Frame,
    /// Velocity at the root link origin in metres per second.
    pub linear: Vec3,
    /// Angular velocity in radians per second.
    pub angular: Vec3,
    pub joints: JointState,
}

/// Horizontal compliant plane. Parameters apply to each penetrating sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ground {
    /// World Z in metres.
    pub height: f64,
    /// Normal stiffness in N/m.
    pub stiffness: f64,
    /// Normal damping in N·s/m.
    pub damping: f64,
    /// Sliding friction coefficient.
    pub friction: f64,
    /// Speed in m/s below which friction varies linearly with slip.
    pub slip_speed: f64,
}

/// Instantaneous contact diagnostics before integration.
#[derive(Clone, Debug, PartialEq)]
pub struct GroundLoads {
    /// World force and moment at the root origin, then relative joint efforts.
    pub effort: Vec<f64>,
    /// Number of penetrating samples, including separating samples.
    pub contacts: usize,
    pub max_depth: f64,
}

/// Compliant contact between explicitly selected link pairs.
#[derive(Clone, Debug, PartialEq)]
pub struct SelfContact {
    /// Link indices. Each unordered pair may occur at most once.
    pub pairs: Vec<(usize, usize)>,
    /// Normal stiffness per contact, N/m.
    pub stiffness: f64,
    /// Normal damping per contact, N·s/m.
    pub damping: f64,
    pub friction: f64,
    /// Positive speed in m/s for sliding friction regularization.
    pub slip_speed: f64,
}

/// Joint loads from equal and opposite internal forces at common points.
#[derive(Clone, Debug, PartialEq)]
pub struct SelfLoads {
    pub contacts: usize,
    pub max_depth: f64,
    /// In declaration order. The net base wrench is zero.
    pub effort: Vec<f64>,
}

mod assets;
mod collision;
mod custom;
mod pair;
mod pairs;
mod self_contact;
pub use crate::xml::document::{XmlContent, XmlDocument, XmlElement};
pub use collision::{Collider, Shape};
pub use custom::CustomProcessor;
pub use model::{
    JointCalibration, JointDynamics, JointLimits, JointMimic, JointSafety, JointType, Model,
    ModelJoint, ModelLink, ModelMaterial, Visual, MAX_DEPTH, MAX_LINKS,
};
pub use parser::{ActuationType, MeshCollisionType, Parser};
pub use populate::{
    BodyVisual, PopulatedBody, PopulatedJoint, Population, MAX_MESH_BYTES, MAX_MESH_ELEMENTS,
    MAX_SHAPES, MESH_RADIUS,
};
mod dynamics;
mod energy;
mod ground;
mod inertia;
mod joint;
mod kinematics;
mod mass;
mod model;
mod parser;
mod passive;
mod populate;
mod rnea;
mod schur;
mod step;
mod support;
mod velocity;
use crate::math::Quat;
use crate::xml;
use std::collections::BTreeMap;
use xml::Node;

fn child<'a>(node: &'a Node, key: &str) -> Result<Option<&'a Node>> {
    let mut matches = node.children.iter().filter(|c| c.name == key);
    let first = matches.next();
    if matches.next().is_some() {
        return Err(format!("duplicate {key} in {}", node.name));
    }
    Ok(first)
}
fn required<'a>(node: &'a Node, key: &str) -> Result<&'a str> {
    node.attr(key)
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| format!("missing {key} on {}", node.name))
}
fn number(text: &str) -> Result<f64> {
    text.trim()
        .parse::<f64>()
        .ok()
        .filter(|n| n.is_finite())
        .ok_or_else(|| format!("invalid number {text:?}"))
}
fn vector(text: &str) -> Result<Vec3> {
    let mut values = text.split_whitespace();
    let mut next = || number(values.next().ok_or("expected three coordinates")?);
    let v = Vec3::new(next()?, next()?, next()?);
    if values.next().is_some() {
        return Err("expected three coordinates".into());
    }
    Ok(v)
}
fn origin(node: &Node) -> Result<Frame> {
    let Some(frame) = child(node, "origin")? else {
        return Ok(Frame::IDENTITY);
    };
    let read = |name| frame.attr(name).map_or(Ok(Vec3::ZERO), vector);
    let rpy = read("rpy")?;
    // URDF fixed-axis roll, pitch and yaw, applied in that order.
    let q = Quat::from_axis_angle(Vec3::Z, rpy.z)
        * Quat::from_axis_angle(Vec3::Y, rpy.y)
        * Quat::from_axis_angle(Vec3::X, rpy.x);
    Ok(Frame::new(read("xyz")?, q))
}

impl Robot {
    /// Read a single rooted tree. Link and joint indices follow XML order,
    /// independently of the order in which forward kinematics visits links.
    /// Reads primitives and mesh references. Attach external geometry with [Self::attach_mesh].
    pub fn parse(text: &str) -> Result<Self> {
        let doc = xml::parse(text)?;
        if doc.name != "robot" {
            return Err("expected a robot root element".into());
        }
        let name = required(&doc, "name")?.to_owned();
        let mut ids = BTreeMap::new();
        let mut links = Vec::new();
        for node in doc.children.iter().filter(|n| n.name == "link") {
            let name = required(node, "name")?.to_owned();
            if ids.insert(name.clone(), links.len()).is_some() {
                return Err(format!("duplicate link {name}"));
            }
            let inertial = inertia::parse(node).map_err(|e| format!("link {name}: {e}"))?;
            let collisions = collision::parse(node).map_err(|e| format!("link {name}: {e}"))?;
            links.push(Link {
                name,
                inertial,
                collisions,
            });
        }
        let mut joints = Vec::new();
        let mut names = std::collections::BTreeSet::new();
        let mut outgoing = vec![Vec::new(); links.len()];
        let mut parent = vec![false; links.len()];
        for node in doc.children.iter().filter(|n| n.name == "joint") {
            let key = required(node, "name")?;
            if !names.insert(key) {
                return Err(format!("duplicate joint {key}"));
            }
            let j = joint::parse(node, &ids).map_err(|e| format!("joint {key}: {e}"))?;
            if parent[j.child] {
                return Err(format!("multiple parents for {}", links[j.child].name));
            }
            parent[j.child] = true;
            outgoing[j.parent].push(joints.len());
            joints.push(j);
        }
        let mut roots = (0..links.len()).filter(|&i| !parent[i]);
        let root = roots.next().ok_or("no root link")?;
        if roots.next().is_some() {
            return Err("multiple root links".into());
        }
        // Each child has one incoming joint. A cycle cannot be reachable
        // from the root, so a length check also catches disconnected cycles.
        let mut order = Vec::with_capacity(joints.len());
        let mut stack = vec![root];
        while let Some(id) = stack.pop() {
            for &index in &outgoing[id] {
                order.push(index);
                stack.push(joints[index].child);
            }
        }
        if order.len() != joints.len() {
            return Err("disconnected joint cycle".into());
        }
        Ok(Self {
            name,
            links,
            joints,
            root,
            order,
            surfaces: assets::Surfaces::default(),
            mesh_sweep_radii: BTreeMap::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rejects_non_trees_and_duplicate_names() {
        for body in [
            "",
            "<link name='a'/><link name='a'/>",
            "<link name='a'/><link name='b'/>",
            "<link name='a'/><joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>",
            "<link name='a'/><link name='b'/><link name='c'/><joint name='j' type='fixed'><parent link='b'/><child link='c'/></joint><joint name='k' type='fixed'><parent link='c'/><child link='b'/></joint>",
            "<link name='a'/><link name='b'/><link name='c'/><joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint><joint name='j' type='fixed'><parent link='a'/><child link='c'/></joint>",
        ] {
            assert!(Robot::parse(&format!("<robot name='tree'>{body}</robot>")).is_err());
        }
    }
}
