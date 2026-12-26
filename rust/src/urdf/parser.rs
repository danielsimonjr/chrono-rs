//! ChParserURDF: a URDF model, the settings that a Chrono system is built with, and the text of the print functions.
//!
//! The C++ class reads a file; [Parser::new] takes its text, and its name only as the base of relative file names. The
//! print functions return their text instead of writing it to the standard output. A setting that C++ ignores with a
//! warning on the standard error stream gives the error text here.
use super::{populate::Settings, JointType, Model, Population, Result};
use std::{collections::BTreeMap, fmt::Write};

/// `ChParserURDF::ActuationType`: what the function of a motor gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ActuationType {
    /// Position of a linear motor in m, angle of a rotation motor in rad.
    Position,
    /// Speed in m/s or rad/s.
    Speed,
    /// Force in N or torque in N m.
    Force,
}

/// `ChParserURDF::MeshCollisionType`: how a collision mesh becomes collision shapes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum MeshCollisionType {
    /// The triangles themselves.
    #[default]
    TriangleMesh,
    /// The convex hull of the vertices.
    ConvexHull,
    /// A sphere of radius 2 mm at every vertex.
    NodeCloud,
}

/// ChParserURDF.
#[derive(Clone, Debug)]
pub struct Parser {
    filename: String,
    xml: String,
    model: Model,
    /// Actuation of the joints that become motors, by the index of the joint.
    pub(super) actuated: BTreeMap<usize, ActuationType>,
    pub(super) settings: Settings,
    pub(super) population: Option<Population>,
}

/// `std::left << std::setw(25)`: the field width counts bytes.
pub(super) fn left(out: &mut String, text: &str) {
    out.push_str(text);
    out.extend(std::iter::repeat_n(' ', 25usize.saturating_sub(text.len())));
}

impl Parser {
    /// The constructor of ChParserURDF for the text of the file `filename`; see [Model::parse] for the accepted text.
    pub fn new(filename: &str, text: &str) -> Result<Self> {
        let model = Model::parse(text)?;
        // The C++ reads line by line and ends each with a newline, also the empty one after a final newline.
        let xml = format!("{text}\n");
        Ok(Self {
            filename: filename.to_owned(),
            xml,
            model,
            actuated: BTreeMap::new(),
            settings: Settings::default(),
            population: None,
        })
    }

    /// `GetName` and `GetModelName`: the name of the robot element.
    pub fn name(&self) -> &str {
        &self.model.name
    }

    /// `GetFilename`.
    pub fn filename(&self) -> &str {
        &self.filename
    }

    /// `GetXMLstring`: the text with one more newline at its end.
    pub fn xml_string(&self) -> &str {
        &self.xml
    }

    /// `GetModelTree`.
    pub fn model(&self) -> &Model {
        &self.model
    }

    /// `SetJointActuationType`: make a motor of a revolute, continuous or prismatic joint. Another joint and an unknown
    /// name are refused.
    pub fn set_joint_actuation_type(&mut self, joint: &str, kind: ActuationType) -> Result<()> {
        self.before_populate()?;
        let id = self
            .model
            .joint(joint)
            .ok_or_else(|| format!("no joint named {joint}"))?;
        if !self.model.joints[id].kind.can_be_actuated() {
            return Err(format!("joint {joint} cannot be actuated"));
        }
        self.actuated.insert(id, kind);
        Ok(())
    }

    /// `SetAllJointsActuationType`: [Self::set_joint_actuation_type] of every joint that can be a motor.
    pub fn set_all_joints_actuation_type(&mut self, kind: ActuationType) -> Result<()> {
        self.before_populate()?;
        let joints = self.model.joints.iter().enumerate();
        self.actuated
            .extend(joints.filter_map(|(i, j)| j.kind.can_be_actuated().then_some((i, kind))));
        Ok(())
    }

    /// `PrintModelBodyTree`.
    pub fn print_model_body_tree(&self) -> String {
        let m = &self.model;
        let root = &m.links[m.root];
        let mut out = format!(
            "Body tree in <{}> model\n  Root body {} has {} child(ren)\n",
            m.name,
            root.name,
            root.child_joints.len()
        );
        // Children seen so far below each link on the way from the root.
        let mut counts = vec![0];
        for (link, depth) in m.walk().into_iter().skip(1) {
            counts.truncate(depth);
            counts[depth - 1] += 1;
            out.extend(std::iter::repeat_n("    ", depth));
            let _ = writeln!(out, "child({}):  {}", counts[depth - 1], m.links[link].name);
            counts.push(0);
        }
        out.push('\n');
        out
    }

    /// `PrintModelBodies`: the links in the order of their names, with a mark for the links without a body of their own
    /// and for those with collision shapes.
    pub fn print_model_bodies(&self) -> String {
        let mut out = format!("Body list in <{}> model\n", self.model.name);
        let mark = |on| if on { "Y    " } else { "     " };
        for link in self.model.links_by_name() {
            out.push_str("  ");
            left(&mut out, &link.name);
            let collision = !link.collisions.is_empty();
            let (discarded, collision) = (mark(link.is_discarded()), mark(collision));
            let _ = writeln!(out, "discarded? {discarded}collision? {collision}");
        }
        out.push('\n');
        out
    }

    /// `PrintModelJoints`: the joints in the order of the names of their child links, `[A]` for the actuated ones.
    pub fn print_model_joints(&self) -> String {
        let m = &self.model;
        let mut out = format!("Joint list in <{}> model\n", m.name);
        for link in m.links_by_name() {
            let Some(id) = link.parent_joint else {
                continue;
            };
            let joint = &m.joints[id];
            let mark = if self.actuated.contains_key(&id) {
                "[A]"
            } else {
                "[P]"
            };
            let kind = match joint.kind {
                JointType::Revolute => "revolute  ",
                JointType::Prismatic => "prismatic ",
                JointType::Planar => "planar    ",
                JointType::Floating => "floating  ",
                JointType::Fixed => "fixed     ",
                JointType::Continuous => "continuous ",
            };
            let _ = write!(out, "  {mark} {kind}Joint: ");
            left(&mut out, &joint.name);
            out.push_str("Link: ");
            left(&mut out, &link.name);
            out.push_str("Parent:");
            left(&mut out, &m.links[joint.parent].name);
            out.push('\n');
        }
        out.push('\n');
        out
    }
}
