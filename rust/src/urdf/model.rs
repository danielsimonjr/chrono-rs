//! The model tree of a URDF text, as urdf::parseURDF (urdfdom 4) reads it for ChParserURDF: links, joints of the six
//! types and materials. [super::Robot] reads the same records with the stricter rules of its reduced dynamics.
//!
//! The reader refuses a text that urdfdom refuses. It also refuses what urdfdom reports on the console and then keeps
//! half read or picks from: a malformed link or material, a repeated child element (urdfdom takes the first), a size that
//! is not positive, a joint axis of zero length, a link with two parent joints and links that the root does not reach. Not
//! read are a link or joint with an empty name and the markup that no URDF element needs: CDATA sections, a DOCTYPE and
//! processing instructions.
use super::{child, collision, inertia, number, origin, required, vector, xml, Inertial, Result};
use super::{xml::Node, Collider, Shape};
use crate::math::{Frame, Vec3};
use std::collections::BTreeMap;

/// Largest number of links in a model.
pub const MAX_LINKS: usize = 10_000;
/// Largest number of joints between the root and a link.
pub const MAX_DEPTH: usize = 256;

/// `urdf::Joint::type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum JointType {
    Revolute,
    Continuous,
    Prismatic,
    Planar,
    Floating,
    Fixed,
}

impl JointType {
    /// The `type` attribute of the joint element.
    pub fn name(self) -> &'static str {
        match self {
            Self::Revolute => "revolute",
            Self::Continuous => "continuous",
            Self::Prismatic => "prismatic",
            Self::Planar => "planar",
            Self::Floating => "floating",
            Self::Fixed => "fixed",
        }
    }

    /// Whether ChParserURDF can make a motor of the joint: revolute, continuous and prismatic joints.
    pub fn can_be_actuated(self) -> bool {
        matches!(self, Self::Revolute | Self::Continuous | Self::Prismatic)
    }
}

/// `urdf::JointLimits`: radians or metres, N m or N, and rad/s or m/s. An attribute that the text omits is None.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointLimits {
    pub lower: Option<f64>,
    pub upper: Option<f64>,
    pub effort: Option<f64>,
    pub velocity: Option<f64>,
}

impl JointLimits {
    /// The lower and upper limit; urdfdom reads an omitted one as 0.
    pub fn range(&self) -> [f64; 2] {
        [self.lower.unwrap_or(0.), self.upper.unwrap_or(0.)]
    }
}

/// `urdf::JointSafety`; an omitted limit or position gain is 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointSafety {
    pub soft_lower_limit: f64,
    pub soft_upper_limit: f64,
    pub k_position: f64,
    pub k_velocity: f64,
}

/// `urdf::JointCalibration`: the reference positions of the rising and falling edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointCalibration {
    pub rising: Option<f64>,
    pub falling: Option<f64>,
}

/// `urdf::JointDynamics`: the text gives at least one of the two.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointDynamics {
    pub damping: Option<f64>,
    pub friction: Option<f64>,
}

/// `urdf::JointMimic`: the joint follows `multiplier * position + offset` of `joint`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointMimic {
    pub joint: String,
    pub multiplier: f64,
    pub offset: f64,
}

/// `urdf::Joint`. The indices are those of [Model::links].
#[derive(Clone, Debug)]
pub struct ModelJoint {
    pub name: String,
    pub kind: JointType,
    pub parent: usize,
    pub child: usize,
    /// Pose of the joint, which is the frame of the child link, in the parent link.
    pub origin: Frame,
    /// Axis in the joint frame as the text gives it, not normalized; (1, 0, 0) by default. Zero for a fixed or floating
    /// joint, whose axis element is not read.
    pub axis: Vec3,
    pub limits: Option<JointLimits>,
    pub safety: Option<JointSafety>,
    pub calibration: Option<JointCalibration>,
    pub dynamics: Option<JointDynamics>,
    pub mimic: Option<JointMimic>,
}

/// `urdf::Material`: single-precision color, (0, 0, 0, 1) when the text gives none.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelMaterial {
    pub name: String,
    pub color: [f32; 4],
    /// File of the texture, empty without one.
    pub texture: String,
}

/// `urdf::Visual`.
#[derive(Clone, Debug, PartialEq)]
pub struct Visual {
    pub origin: Frame,
    pub shape: Shape,
    /// Index in [Model::materials]; None without a material or for a name that nothing defines.
    pub material: Option<usize>,
}

/// `urdf::Link`.
#[derive(Clone, Debug)]
pub struct ModelLink {
    pub name: String,
    pub inertial: Option<Inertial>,
    pub visuals: Vec<Visual>,
    pub collisions: Vec<Collider>,
    /// The joint to the parent link; None for the root.
    pub parent_joint: Option<usize>,
    /// The joints to the child links, in the order of their names.
    pub child_joints: Vec<usize>,
}

impl ModelLink {
    /// Whether ChParserURDF makes no body of a link that is not the root: it has no inertia, or its mass or one of its
    /// moments of inertia is below 1e-6. The shapes go to the parent.
    pub fn is_discarded(&self) -> bool {
        self.inertial.is_none_or(|i| {
            [i.mass, i.inertia[0][0], i.inertia[1][1], i.inertia[2][2]]
                .iter()
                .any(|&v| v < 1e-6)
        })
    }
}

/// `urdf::ModelInterface`, with links and joints in the order of the text.
#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub links: Vec<ModelLink>,
    pub joints: Vec<ModelJoint>,
    /// In the order of their names, then those that visuals define without a name, each for its visual alone; the map
    /// `urdf::ModelInterface::materials_` does not hold these.
    pub materials: Vec<ModelMaterial>,
    /// Index of the root link.
    pub root: usize,
    link_order: Vec<usize>,
    joint_order: Vec<usize>,
}

fn attribute(node: &Node, key: &str) -> Result<Option<f64>> {
    node.attr(key).map(number).transpose()
}

/// Read one joint element with its links given by `links`. Every record that is present must be readable; what a joint
/// needs besides (limits of a revolute joint, efforts) is for the caller to check.
pub(super) fn joint(node: &Node, links: &BTreeMap<String, usize>) -> Result<ModelJoint> {
    let name = required(node, "name")?.to_owned();
    let kind = match required(node, "type")? {
        "revolute" => JointType::Revolute,
        "continuous" => JointType::Continuous,
        "prismatic" => JointType::Prismatic,
        "planar" => JointType::Planar,
        "floating" => JointType::Floating,
        "fixed" => JointType::Fixed,
        other => return Err(format!("unsupported joint type {other}")),
    };
    let link = |key: &str| -> Result<usize> {
        let entry = child(node, key)?.ok_or_else(|| format!("missing {key}"))?;
        let label = required(entry, "link")?;
        links
            .get(label)
            .copied()
            .ok_or_else(|| format!("unknown {key} link {label}"))
    };
    let (parent, child_id) = (link("parent")?, link("child")?);
    if parent == child_id {
        return Err("joint connects a link to itself".into());
    }
    let axis = match (kind, child(node, "axis")?) {
        (JointType::Fixed | JointType::Floating, _) => Vec3::ZERO,
        (_, None) => Vec3::X,
        (_, Some(axis)) => {
            let direction = vector(required(axis, "xyz")?)?;
            // The squared norm must neither vanish nor overflow, or the axis has no direction.
            if !direction.norm_squared().is_normal() {
                return Err("invalid joint axis".into());
            }
            direction
        }
    };
    let limits = match child(node, "limit")? {
        None => None,
        Some(n) => Some(JointLimits {
            lower: attribute(n, "lower")?,
            upper: attribute(n, "upper")?,
            effort: attribute(n, "effort")?,
            velocity: attribute(n, "velocity")?,
        }),
    };
    let safety = match child(node, "safety_controller")? {
        None => None,
        Some(n) => Some(JointSafety {
            soft_lower_limit: attribute(n, "soft_lower_limit")?.unwrap_or(0.),
            soft_upper_limit: attribute(n, "soft_upper_limit")?.unwrap_or(0.),
            k_position: attribute(n, "k_position")?.unwrap_or(0.),
            k_velocity: number(required(n, "k_velocity")?)?,
        }),
    };
    let calibration = match child(node, "calibration")? {
        None => None,
        Some(n) => Some(JointCalibration {
            rising: attribute(n, "rising")?,
            falling: attribute(n, "falling")?,
        }),
    };
    let dynamics = match child(node, "dynamics")? {
        None => None,
        Some(n) => Some(JointDynamics {
            damping: attribute(n, "damping")?,
            friction: attribute(n, "friction")?,
        }),
    };
    if dynamics.is_some_and(|d| d.damping.is_none() && d.friction.is_none()) {
        return Err("empty joint dynamics".into());
    }
    let mimic = match child(node, "mimic")? {
        None => None,
        Some(n) => Some(JointMimic {
            joint: required(n, "joint")?.to_owned(),
            multiplier: attribute(n, "multiplier")?.unwrap_or(1.),
            offset: attribute(n, "offset")?.unwrap_or(0.),
        }),
    };
    Ok(ModelJoint {
        name,
        kind,
        parent,
        child: child_id,
        origin: origin(node)?,
        axis,
        limits,
        safety,
        calibration,
        dynamics,
        mimic,
    })
}

/// A material element; `defined` tells whether it has a color or a texture and not only a name.
fn material(node: &Node) -> Result<(ModelMaterial, bool)> {
    let name = node.attr("name").ok_or("missing name on material")?;
    let name = name.to_owned();
    let texture = child(node, "texture")?
        .and_then(|t| t.attr("filename"))
        .map(str::to_owned);
    let mut color = None;
    if let Some(text) = child(node, "color")?.and_then(|c| c.attr("rgba")) {
        let values = text
            .split_whitespace()
            .map(|v| number(v).map(|v| v as f32))
            .collect::<Result<Vec<f32>>>()?;
        let rgba = <[f32; 4]>::try_from(values)
            .ok()
            .filter(|rgba| rgba.iter().all(|v| (0. ..=1.).contains(v)))
            .ok_or_else(|| format!("material {name}: expected four color values in [0, 1]"))?;
        color = Some(rgba);
    }
    let defined = color.is_some() || texture.is_some();
    let read = ModelMaterial {
        name,
        color: color.unwrap_or([0., 0., 0., 1.]),
        texture: texture.unwrap_or_default(),
    };
    Ok((read, defined))
}

/// Index and depth of a link in a parent-first walk; see [Model::walk].
type Step = (usize, usize);

impl Model {
    /// Read a URDF text of at most 8 MiB with at most [MAX_LINKS] links and [MAX_DEPTH] joints between the root and any
    /// link. The error names the link or joint that is refused.
    pub fn parse(text: &str) -> Result<Self> {
        let doc = xml::parse_data(text)?;
        if doc.name != "robot" {
            return Err("expected a robot root element".into());
        }
        let name = doc.attr("name").ok_or("missing name on robot")?.to_owned();
        if doc.attr("version").is_some_and(|v| v != "1.0") {
            return Err("only URDF version 1.0 is supported".into());
        }
        let elements = |key: &'static str| doc.children.iter().filter(move |n| n.name == key);
        if elements("link").count() > MAX_LINKS {
            return Err(format!("more than {MAX_LINKS} links"));
        }
        let mut materials = BTreeMap::new();
        for node in elements("material") {
            let (m, _) = material(node)?;
            let key = m.name.clone();
            if materials.insert(key.clone(), m).is_some() {
                return Err(format!("duplicate material {key}"));
            }
        }
        let mut ids = BTreeMap::new();
        let mut links = Vec::new();
        // The material name of each visual, resolved when every definition is known by its name.
        let mut names = Vec::new();
        // The definitions without a name: link, visual and material.
        let mut unnamed: Vec<(usize, usize, ModelMaterial)> = Vec::new();
        for node in elements("link") {
            let name = required(node, "name")?.to_owned();
            if name.len() > crate::physics::object::MAX_NAME {
                return Err("link name too long".into());
            }
            if ids.insert(name.clone(), links.len()).is_some() {
                return Err(format!("duplicate link {name}"));
            }
            let read = || -> Result<_> {
                let mut visuals = Vec::new();
                let mut used = Vec::new();
                for (origin, shape, node) in collision::shapes(node, "visual")? {
                    let mut label = None;
                    if let Some(m) = child(node, "material")? {
                        let (m, defined) = material(m)?;
                        label = Some((m.name.clone(), defined.then_some(m)));
                    }
                    used.push(label);
                    visuals.push(Visual {
                        origin,
                        shape,
                        material: None,
                    });
                }
                let collisions = collision::parse(node)?;
                let shapes = visuals
                    .iter()
                    .map(|v| &v.shape)
                    .chain(collisions.iter().map(|c| &c.shape));
                if shapes.into_iter().any(|s| *s == Shape::Unsupported) {
                    return Err("unknown geometry".into());
                }
                Ok((inertia::read(node)?, visuals, collisions, used))
            };
            let (inertial, visuals, collisions, used) =
                read().map_err(|e| format!("link {name}: {e}"))?;
            // A definition in a visual serves the later links, unless the name is taken.
            let used: Vec<Option<String>> = used
                .into_iter()
                .enumerate()
                .map(|(visual, entry)| {
                    let (key, definition) = entry?;
                    if key.is_empty() {
                        unnamed.extend(definition.map(|m| (links.len(), visual, m)));
                        return None;
                    }
                    if let Some(m) = definition {
                        materials.entry(key.clone()).or_insert(m);
                    }
                    materials.contains_key(&key).then_some(key)
                })
                .collect();
            names.push(used);
            links.push(ModelLink {
                name,
                inertial,
                visuals,
                collisions,
                parent_joint: None,
                child_joints: Vec::new(),
            });
        }
        let index: BTreeMap<&str, usize> = materials
            .keys()
            .enumerate()
            .map(|(i, k)| (k.as_str(), i))
            .collect();
        for (link, used) in links.iter_mut().zip(&names) {
            for (visual, key) in link.visuals.iter_mut().zip(used) {
                visual.material = key.as_ref().and_then(|k| index.get(k.as_str()).copied());
            }
        }
        let mut materials: Vec<ModelMaterial> = materials.into_values().collect();
        for (link, visual, m) in unnamed {
            links[link].visuals[visual].material = Some(materials.len());
            materials.push(m);
        }
        let mut joints: Vec<ModelJoint> = Vec::new();
        let mut joint_ids = BTreeMap::new();
        for node in elements("joint") {
            let key = required(node, "name")?;
            let fail = |e: String| format!("joint {key}: {e}");
            if key.len() > crate::physics::object::MAX_NAME {
                return Err("joint name too long".into());
            }
            let j = joint(node, &ids).map_err(fail)?;
            match j.limits {
                Some(l) if l.effort.is_none() || l.velocity.is_none() => {
                    return Err(fail("limit without effort or velocity".into()));
                }
                None if matches!(j.kind, JointType::Revolute | JointType::Prismatic) => {
                    return Err(fail("missing limit".into()));
                }
                _ => {}
            }
            if joint_ids.insert(j.name.clone(), joints.len()).is_some() {
                return Err(format!("duplicate joint {key}"));
            }
            let slot = &mut links[j.child].parent_joint;
            if slot.replace(joints.len()).is_some() {
                return Err(format!("multiple parents for {}", links[j.child].name));
            }
            joints.push(j);
        }
        let joint_order: Vec<usize> = joint_ids.into_values().collect();
        for &j in &joint_order {
            links[joints[j].parent].child_joints.push(j);
        }
        let mut roots = (0..links.len()).filter(|&i| links[i].parent_joint.is_none());
        let root = roots.next().ok_or("no root link")?;
        if roots.next().is_some() {
            return Err("multiple root links".into());
        }
        let model = Self {
            name,
            joints,
            root,
            link_order: ids.into_values().collect(),
            joint_order,
            materials,
            links,
        };
        let walk = model.walk();
        if walk.len() != model.links.len() {
            return Err("disconnected joint cycle".into());
        }
        if walk.iter().any(|&(_, depth)| depth > MAX_DEPTH) {
            return Err(format!("more than {MAX_DEPTH} joints in a chain"));
        }
        Ok(model)
    }

    /// Links in the order of their names, as `urdf::ModelInterface::getLinks` gives them.
    pub fn links_by_name(&self) -> impl Iterator<Item = &ModelLink> {
        self.link_order.iter().map(|&i| &self.links[i])
    }

    /// Joints in the order of their names, as the map `urdf::ModelInterface::joints_`.
    pub fn joints_by_name(&self) -> impl Iterator<Item = &ModelJoint> {
        self.joint_order.iter().map(|&i| &self.joints[i])
    }

    /// `urdf::ModelInterface::getLink`: the index of a link.
    pub fn link(&self, name: &str) -> Option<usize> {
        let found = self
            .link_order
            .binary_search_by(|&i| self.links[i].name.as_str().cmp(name));
        found.ok().map(|k| self.link_order[k])
    }

    /// `urdf::ModelInterface::getJoint`: the index of a joint.
    pub fn joint(&self, name: &str) -> Option<usize> {
        let found = self
            .joint_order
            .binary_search_by(|&i| self.joints[i].name.as_str().cmp(name));
        found.ok().map(|k| self.joint_order[k])
    }

    /// Every link with its depth, a parent before its children and one branch after the other, the children in the
    /// order of their joint names: the order in which ChParserURDF visits the tree.
    pub(super) fn walk(&self) -> Vec<Step> {
        let mut out = Vec::with_capacity(self.links.len());
        let mut stack = vec![(self.root, 0)];
        while let Some((link, depth)) = stack.pop() {
            out.push((link, depth));
            for &j in self.links[link].child_joints.iter().rev() {
                stack.push((self.joints[j].child, depth + 1));
            }
        }
        out
    }
}
