// Copyright (c) 2025 projectchrono.org. BSD license, see LICENSE.
//! `ChOutput`: the output database base class shared by [super::output_ascii] and
//! [super::output_hdf5], with the `SERIES` time-series buffers.
//!
//! C++ reads the live objects of `ChAssembly::Components`. Here a [Components] holds
//! the values those getters return, one record per object, so a caller can fill it
//! from any simulation. Positions are in m, angles in rad, velocities and
//! accelerations in SI units, forces in N and torques in N m. `ChOutput::Settings`
//! is `mbs_yaml::utils::OutputSettings`.
//!
//! Errors leave the database unchanged. As in C++, the first `SERIES` write fixes
//! the ordered IDs and names per component kind, supported mesh nodes and their
//! coordinate types, and channel names and units. Start a new database to change them.
//!
//! Limits keep a database and one write below 96 MiB of memory, also in WebAssembly
//! (`tests/output_limits.mjs` measures at most 76 MiB): one write holds at most
//! [MAX_ITEMS] component sets, components, FEA nodes and channels together (a mesh
//! of 126 x 126 nodes) and at most [MAX_VIOLATIONS] constraint violations; the
//! `SERIES` buffers hold at most [MAX_SERIES_VALUES] numbers. A write past a limit
//! is refused with [OutputError::Size].
use crate::cxx_text::general;
use crate::fea::elements::node::{FeaNode, NodeKind};
use crate::fea::elements::node_rot::FeaFrameNode;
use crate::math::{Quat, Vec3};
use crate::mbs_yaml::utils::OutputSettings;

/// Most component sets, components, FEA nodes and channels of one write, together.
pub const MAX_ITEMS: usize = 16_384;
/// Most constraint violations of all joints of one write.
pub const MAX_VIOLATIONS: usize = 65_536;
/// Most numbers in the `SERIES` buffers, times included (8 MiB).
pub const MAX_SERIES_VALUES: usize = 1 << 20;

/// `ChOutput::Mode`: one group per frame, or one time series per component.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputMode {
    Frames,
    Series,
}

impl OutputMode {
    /// `ChOutput::GetModeAsString`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Frames => "FRAMES",
            Self::Series => "SERIES",
        }
    }
}

/// `ChOutput::Format`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputFormat {
    Ascii,
    Hdf5,
    None,
}

impl OutputFormat {
    /// `ChOutput::GetFormatAsString`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Ascii => "ASCII",
            Self::Hdf5 => "HDF5",
            Self::None => "NONE",
        }
    }
}

/// `ChOutput::Settings::PrintInfo`: the text that C++ prints. The rate has six significant
/// digits.
pub fn print_info(settings: &OutputSettings) -> String {
    let OutputSettings { format, mode, fps } = settings;
    if *format == OutputFormat::None.as_str() {
        return "no output\n".into();
    }
    format!(
        "output\n  format:               {format}\n  mode:                 {mode}\n  output FPS:           {}\n",
        general(*fps, 6)
    )
}

/// File name of an output database: `<stem>.<MODE>.txt` for ASCII and
/// `<stem>.<MODE>.h5` for HDF5; `None` for [OutputFormat::None].
pub fn file_name(stem: &str, mode: OutputMode, format: OutputFormat) -> Option<String> {
    let ext = match format {
        OutputFormat::Ascii => "txt",
        OutputFormat::Hdf5 => "h5",
        OutputFormat::None => return None,
    };
    Some(format!("{stem}.{}.{ext}", mode.as_str()))
}

/// Position, rotation and their first and second time derivatives of a body frame,
/// in the absolute frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameState {
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
    pub lin_acc: Vec3,
    pub ang_acc: Vec3,
}

/// `ChBody`: identifier, name, center-of-mass frame and reference frame.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyState {
    pub id: i32,
    pub name: String,
    pub com: FrameState,
    pub reference: FrameState,
}

/// `ChMarker`: absolute position, velocity and acceleration in FRAMES output.
#[derive(Clone, Debug, PartialEq)]
pub struct MarkerState {
    pub id: i32,
    pub name: String,
    pub pos: Vec3,
    pub vel: Vec3,
    pub acc: Vec3,
}

/// `ChShaft`: angle or position, its derivatives and the applied load.
#[derive(Clone, Debug, PartialEq)]
pub struct ShaftState {
    pub id: i32,
    pub name: String,
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
    pub load: f64,
}

/// `ChLink`: reactions on body 1 and body 2 and the constraint violations.
#[derive(Clone, Debug, PartialEq)]
pub struct JointState {
    /// A system joint is a value. Keep its definition with its output so a
    /// reordering cannot substitute another joint at the same list index.
    pub source: Option<Box<crate::joints::Joint>>,
    pub id: i32,
    pub name: String,
    pub force1: Vec3,
    pub torque1: Vec3,
    pub force2: Vec3,
    pub torque2: Vec3,
    pub violations: Vec<f64>,
}

/// `ChShaftsCouple`: shaft names, relative motion and the two reactions.
#[derive(Clone, Debug, PartialEq)]
pub struct CoupleState {
    pub id: i32,
    pub name: String,
    pub shaft1: String,
    pub shaft2: String,
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
    pub reaction1: f64,
    pub reaction2: f64,
}

/// `ChLinkTSDA`: end points, length, length rate and force.
#[derive(Clone, Debug, PartialEq)]
pub struct TsdaState {
    pub id: i32,
    pub name: String,
    pub point1: Vec3,
    pub point2: Vec3,
    pub length: f64,
    pub velocity: f64,
    pub force: f64,
}

/// `ChLinkRSDA`: angle, angular velocity and torque.
#[derive(Clone, Debug, PartialEq)]
pub struct RsdaState {
    pub id: i32,
    pub name: String,
    pub angle: f64,
    pub velocity: f64,
    pub torque: f64,
}

/// `ChLoadBodyBody`: force and torque.
#[derive(Clone, Debug, PartialEq)]
pub struct BushingState {
    pub id: i32,
    pub name: String,
    pub force: Vec3,
    pub torque: Vec3,
}

/// `ChLinkMotorLinear` (position, speed, force) or `ChLinkMotorRotation` (angle,
/// angular speed, torque).
#[derive(Clone, Debug, PartialEq)]
pub struct MotorState {
    pub id: i32,
    pub name: String,
    pub pos: f64,
    pub vel: f64,
    pub load: f64,
}

/// `ChOutput::MeshNodeState` of a supported node with its output identifier.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeState {
    pub id: u32,
    pub pos: Vec3,
    pub lin_vel: Vec3,
    /// Orientation and angular velocity of `ChNodeFEAxyzrot` nodes.
    pub rot: Option<(Quat, Vec3)>,
    /// Slope of `ChNodeFEAxyzD` nodes.
    pub slope: Option<Vec3>,
}

impl NodeState {
    /// `ChOutput::GetMeshNodeState` of a node without rotational coordinates. None for a type
    /// that C++ does not support: the field node and the curvature node. The slope is the first
    /// one of a node with position gradients.
    pub fn from_node(id: u32, node: &FeaNode) -> Option<Self> {
        let slope = match node.kind() {
            NodeKind::Xyz => None,
            NodeKind::XyzD | NodeKind::XyzDD | NodeKind::XyzDDD => Some(node.value(1)?),
            NodeKind::XyzP | NodeKind::Curv => return None,
        };
        Some(Self {
            id,
            pos: node.value(0)?,
            lin_vel: node.rate(0)?,
            rot: None,
            slope,
        })
    }

    /// `ChOutput::GetMeshNodeState` of a node with a rotation. The angular velocity is that in
    /// the absolute frame.
    pub fn from_frame_node(id: u32, node: &FeaFrameNode) -> Self {
        let rot = node.rot();
        Self {
            id,
            pos: node.pos(),
            lin_vel: node.pos_dt(),
            rot: Some((rot, rot.rotate(node.ang_vel_local()))),
            slope: None,
        }
    }
}

/// `ChAssembly::Components::MeshNodes`: the supported selected nodes of one mesh.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshNodes {
    /// Persistent identity for live meshes. Use None for legacy name-only records.
    pub mesh_id: Option<u32>,
    /// Output name of the mesh; see [mesh_output_name].
    pub mesh: String,
    pub nodes: Vec<NodeState>,
}

/// `ChOutput::GetMeshOutputName`: the mesh name, or `mesh_<identifier>`.
pub fn mesh_output_name(name: &str, identifier: i32) -> String {
    if name.is_empty() {
        format!("mesh_{identifier}")
    } else {
        name.to_owned()
    }
}

/// `ChAssembly::Components` as written to output.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Components {
    pub bodies: Vec<BodyState>,
    pub markers: Vec<MarkerState>,
    pub shafts: Vec<ShaftState>,
    pub joints: Vec<JointState>,
    pub couples: Vec<CoupleState>,
    pub bushings: Vec<BushingState>,
    pub tsdas: Vec<TsdaState>,
    pub rsdas: Vec<RsdaState>,
    pub lin_motors: Vec<MotorState>,
    pub rot_motors: Vec<MotorState>,
    pub mesh_nodes: Vec<MeshNodes>,
}

/// `ChOutput::Channel`: a named scalar with informational units.
#[derive(Clone, Debug, PartialEq)]
pub struct Channel {
    pub name: String,
    pub units: String,
    pub value: f64,
}

/// Why a write or finish was refused.
#[derive(Clone, Debug, PartialEq)]
pub enum OutputError {
    /// The ordered channel names or units differ from the first `SERIES` call.
    Channels,
    /// The ordered component IDs, names or node coordinates differ from the first `SERIES` call.
    Components,
    /// A reference rotation is not a unit quaternion (no Cardan angles).
    Rotation,
    /// The HDF5 file refused a name or a repeated frame.
    Hdf5(crate::hdf5::Error),
    /// The write exceeds [MAX_ITEMS], [MAX_VIOLATIONS] or [MAX_SERIES_VALUES], or the
    /// text or file would exceed its size limit.
    Size,
}

impl From<crate::hdf5::Error> for OutputError {
    fn from(e: crate::hdf5::Error) -> Self {
        Self::Hdf5(e)
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct BodyBuffers {
    pub id: i32,
    pub name: String,
    pub pos: Vec<f64>,
    pub rot: Vec<f64>,
    pub lin_vel: Vec<f64>,
    pub ang_vel: Vec<f64>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct ShaftBuffers {
    pub id: i32,
    pub name: String,
    pub pos: Vec<f64>,
    pub vel: Vec<f64>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct JointBuffers {
    pub source: Option<Box<crate::joints::Joint>>,
    pub id: i32,
    pub name: String,
    pub force1: Vec<f64>,
    pub torque1: Vec<f64>,
    pub force2: Vec<f64>,
    pub torque2: Vec<f64>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct TsdaBuffers {
    pub id: i32,
    pub name: String,
    pub point1: Vec<f64>,
    pub point2: Vec<f64>,
    pub len: Vec<f64>,
    pub vel: Vec<f64>,
    pub force: Vec<f64>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct RsdaBuffers {
    pub id: i32,
    pub name: String,
    pub ang: Vec<f64>,
    pub vel: Vec<f64>,
    pub torque: Vec<f64>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct NodeBuffers {
    pub mesh_id: Option<u32>,
    pub mesh: String,
    pub id: u32,
    pub has_rot: bool,
    pub has_slope: bool,
    pub pos: Vec<f64>,
    pub lin_vel: Vec<f64>,
    pub rot: Vec<f64>,
    pub ang_vel: Vec<f64>,
    pub slope: Vec<f64>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct ChannelBuffers {
    pub name: String,
    pub units: String,
    pub values: Vec<f64>,
}

/// The `SERIES` buffers of `ChOutput`.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Series {
    pub allocated: bool,
    pub time: Vec<f64>,
    pub bodies: Vec<BodyBuffers>,
    pub shafts: Vec<ShaftBuffers>,
    pub joints: Vec<JointBuffers>,
    pub tsdas: Vec<TsdaBuffers>,
    pub rsdas: Vec<RsdaBuffers>,
    pub nodes: Vec<NodeBuffers>,
    pub channels: Vec<ChannelBuffers>,
}

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn count<T>(sets: &[&Components], f: impl Fn(&Components) -> &Vec<T>) -> usize {
    sets.iter().map(|c| f(c).len()).sum()
}

/// Refuse a write past [MAX_ITEMS] or [MAX_VIOLATIONS].
pub(crate) fn check_size(sets: &[&Components], channels: &[Channel]) -> Result<(), OutputError> {
    let items = sets.len()
        + channels.len()
        + sets
            .iter()
            .map(|c| {
                c.bodies.len()
                    + c.markers.len()
                    + c.shafts.len()
                    + c.joints.len()
                    + c.couples.len()
                    + c.bushings.len()
                    + c.tsdas.len()
                    + c.rsdas.len()
                    + c.lin_motors.len()
                    + c.rot_motors.len()
                    + c.mesh_nodes.len()
                    + c.mesh_nodes.iter().map(|m| m.nodes.len()).sum::<usize>()
            })
            .sum::<usize>();
    let violations: usize = sets
        .iter()
        .flat_map(|c| &c.joints)
        .map(|j| j.violations.len())
        .sum();
    if items > MAX_ITEMS || violations > MAX_VIOLATIONS {
        return Err(OutputError::Size);
    }
    Ok(())
}

impl Series {
    /// The `SERIES` branch of `ChOutput::Write`.
    pub fn record(
        &mut self,
        time: f64,
        sets: &[&Components],
        channels: &[Channel],
    ) -> Result<(), OutputError> {
        let nodes: Vec<(&MeshNodes, &NodeState)> = sets
            .iter()
            .flat_map(|c| {
                c.mesh_nodes
                    .iter()
                    .flat_map(|m| m.nodes.iter().map(move |n| (m, n)))
            })
            .collect();
        let rotations = sets
            .iter()
            .flat_map(|c| c.bodies.iter().map(|b| b.reference.rot.cardan_xyz()))
            .chain(
                nodes
                    .iter()
                    .filter_map(|(_, n)| n.rot.map(|r| r.0.cardan_xyz())),
            )
            .collect::<Option<Vec<Vec3>>>()
            .ok_or(OutputError::Rotation)?;
        // Numbers one record adds: the time, 12 per body and joint, 2 per shaft, 9 per
        // TSDA, 3 per RSDA, 6 to 15 per node and 1 per channel.
        let per_record = 1
            + 12 * count(sets, |c| &c.bodies)
            + 2 * count(sets, |c| &c.shafts)
            + 12 * count(sets, |c| &c.joints)
            + 9 * count(sets, |c| &c.tsdas)
            + 3 * count(sets, |c| &c.rsdas)
            + nodes
                .iter()
                .map(|(_, n)| {
                    6 + 6 * usize::from(n.rot.is_some()) + 3 * usize::from(n.slope.is_some())
                })
                .sum::<usize>()
            + channels.len();
        if (self.time.len() + 1).saturating_mul(per_record) > MAX_SERIES_VALUES {
            return Err(OutputError::Size);
        }
        if self.allocated {
            macro_rules! same_components {
                ($kind:ident) => {
                    sets.iter()
                        .flat_map(|c| &c.$kind)
                        .map(|item| (item.id, &item.name))
                        .eq(self.$kind.iter().map(|b| (b.id, &b.name)))
                };
            }
            if !same_components!(bodies)
                || !same_components!(shafts)
                || !same_components!(joints)
                || sets
                    .iter()
                    .flat_map(|c| &c.joints)
                    .zip(&self.joints)
                    .any(|(j, b)| j.source != b.source)
                || !same_components!(tsdas)
                || !same_components!(rsdas)
                || nodes.len() != self.nodes.len()
                || nodes.iter().zip(&self.nodes).any(|((mesh, n), b)| {
                    mesh.mesh_id != b.mesh_id
                        || mesh.mesh != b.mesh
                        || n.id != b.id
                        || n.rot.is_some() != b.has_rot
                        || n.slope.is_some() != b.has_slope
                })
            {
                return Err(OutputError::Components);
            }
            if channels.len() != self.channels.len()
                || channels
                    .iter()
                    .zip(&self.channels)
                    .any(|(c, b)| c.name != b.name || c.units != b.units)
            {
                return Err(OutputError::Channels);
            }
        } else {
            *self = Series {
                allocated: true,
                bodies: vec![BodyBuffers::default(); count(sets, |c| &c.bodies)],
                shafts: vec![ShaftBuffers::default(); count(sets, |c| &c.shafts)],
                joints: vec![JointBuffers::default(); count(sets, |c| &c.joints)],
                tsdas: vec![TsdaBuffers::default(); count(sets, |c| &c.tsdas)],
                rsdas: vec![RsdaBuffers::default(); count(sets, |c| &c.rsdas)],
                nodes: nodes
                    .iter()
                    .map(|(mesh, n)| NodeBuffers {
                        mesh: mesh.mesh.clone(),
                        mesh_id: mesh.mesh_id,
                        id: n.id,
                        has_rot: n.rot.is_some(),
                        has_slope: n.slope.is_some(),
                        ..Default::default()
                    })
                    .collect(),
                channels: channels
                    .iter()
                    .map(|c| ChannelBuffers {
                        name: c.name.clone(),
                        units: c.units.clone(),
                        values: Vec::new(),
                    })
                    .collect(),
                time: Vec::new(),
            };
        }
        for (buf, c) in self.channels.iter_mut().zip(channels) {
            buf.values.push(c.value);
        }
        self.time.push(time);
        let mut rotations = rotations.into_iter();
        let bodies = sets.iter().flat_map(|c| &c.bodies);
        for (buf, body) in self.bodies.iter_mut().zip(bodies) {
            let r = &body.reference;
            buf.id = body.id;
            buf.name.clone_from(&body.name);
            buf.pos.extend(xyz(r.pos));
            buf.rot.extend(xyz(rotations.next().unwrap_or_default()));
            buf.lin_vel.extend(xyz(r.lin_vel));
            buf.ang_vel.extend(xyz(r.ang_vel));
        }
        for (buf, s) in self
            .shafts
            .iter_mut()
            .zip(sets.iter().flat_map(|c| &c.shafts))
        {
            buf.id = s.id;
            buf.name.clone_from(&s.name);
            buf.pos.push(s.pos);
            buf.vel.push(s.vel);
        }
        for (buf, j) in self
            .joints
            .iter_mut()
            .zip(sets.iter().flat_map(|c| &c.joints))
        {
            buf.id = j.id;
            buf.name.clone_from(&j.name);
            buf.source.clone_from(&j.source);
            buf.force1.extend(xyz(j.force1));
            buf.torque1.extend(xyz(j.torque1));
            buf.force2.extend(xyz(j.force2));
            buf.torque2.extend(xyz(j.torque2));
        }
        for (buf, t) in self
            .tsdas
            .iter_mut()
            .zip(sets.iter().flat_map(|c| &c.tsdas))
        {
            buf.id = t.id;
            buf.name.clone_from(&t.name);
            buf.point1.extend(xyz(t.point1));
            buf.point2.extend(xyz(t.point2));
            buf.len.push(t.length);
            buf.vel.push(t.velocity);
            buf.force.push(t.force);
        }
        for (buf, r) in self
            .rsdas
            .iter_mut()
            .zip(sets.iter().flat_map(|c| &c.rsdas))
        {
            buf.id = r.id;
            buf.name.clone_from(&r.name);
            buf.ang.push(r.angle);
            buf.vel.push(r.velocity);
            buf.torque.push(r.torque);
        }
        for (buf, (_, n)) in self.nodes.iter_mut().zip(&nodes) {
            buf.pos.extend(xyz(n.pos));
            buf.lin_vel.extend(xyz(n.lin_vel));
            if let Some((_, w)) = n.rot {
                buf.rot.extend(xyz(rotations.next().unwrap_or_default()));
                buf.ang_vel.extend(xyz(w));
            }
            if let Some(d) = n.slope {
                buf.slope.extend(xyz(d));
            }
        }
        Ok(())
    }
}
