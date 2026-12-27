//! Vehicle co-simulation of `src/chrono_vehicle/cosim` without MPI: the
//! message protocol of `ChVehicleCosimBaseNode` and its wheeled MBS, tracked
//! MBS, tire, terrain and other nodes, and the drawbar-pull rig
//! (`ChVehicleCosimDBPRig`).
//!
//! The nodes are sans-IO state machines. [Participant::poll] gives the next
//! operation: a buffered send, a posted receive or the all-gather of the node
//! types. The driver delivers the matching message with
//! [Participant::deliver]. One implementation therefore runs over threads
//! ([run]), over Web Workers (`rust/web/chrono.mjs`) or in one loop ([serial]),
//! and its traffic is the traffic of the MPI ranks: same order, sizes,
//! datatypes and tags. Rank 0 is the MBS node, rank 1 the main terrain node
//! and rank 2 + i tire i (`MBS_NODE_RANK`, `TERRAIN_NODE_RANK`,
//! `TIRE_NODE_RANK(i)`).
//!
//! Physics stays behind traits ([WheeledMbs], [TrackedMbs], [Tire],
//! [Terrain]), so any rig, tire or terrain model of the crate can take part.
//! The global frame has Z up, X forward and Y to the left. Units are SI.

pub mod base_node;
pub mod chrono_terrain;
pub mod dbp;
pub mod flexible_tire;
pub mod geometry;
pub mod granular;
pub mod granular_dem;
pub mod granular_omp;
pub mod granular_sph;
pub mod granular_system;
pub mod message;
pub mod nodes;
pub mod replay;
pub mod rig;
pub mod rigid_terrain;
pub mod rigid_tire;
pub mod rover;
#[cfg(not(target_arch = "wasm32"))]
pub mod run;
pub mod scm_terrain;
pub mod stepped_tracked;
pub mod tire_output;
pub mod tracked_vehicle;
pub mod wheeled_vehicle;

pub use base_node::{progress_bar, NodeFolders, RenderClock, TerrainGroup};
pub use chrono_terrain::{
    spec_size, spec_type, ChronoTerrainType, RigidObstacle, MAX_OBSTACLES, MAX_OBSTACLE_NAME,
    MAX_SPEC_BYTES, TAG_OBSTACLES,
};
pub use dbp::{
    dbp_output_line, imposed_speeds, rig_slip, DbpMechanism, DbpRig, DbpRigKind,
    ImposedSlipActuation, RampFunction, RampToConstant,
};
pub use flexible_tire::FlexibleTire;
pub use geometry::{CosimGeometry, CosimMesh, GeometryReader};
pub use granular_dem::{DemFriction, GranularDemTerrain};
pub use granular_omp::{GranularOmpTerrain, Sampling, SettleStats};
pub use granular_sph::GranularSphTerrain;
pub use granular_system::GranularSystem;
pub use message::{Count, Datatype, Mailbox, Message, Want};
pub use nodes::{
    heavy_substeps, straight_path, substeps, BypassTire, DataDriverInputs, OtherNode, Terrain,
    TerrainNode, TerrainSetup, Tire, TireNode, TrackedMbs, TrackedMbsNode, VehicleDriver,
    WheeledMbs, WheeledMbsNode,
};
pub use rig::{MotorReaction, RigBody, TestRig};
pub use rigid_terrain::{RigidTerrain, TangentialModel, TerrainMaterial};
pub use rigid_tire::{RigidMeshTire, TireType};
pub use rover::{RoverKind, RoverNode};
pub use scm_terrain::ScmTerrain;
pub use tire_output::{tire_results, TireFiles};
pub use wheeled_vehicle::{
    frame_file, frame_filename, results_frame, BodyRecord, OutputRecords, WheeledVehicleNode,
};

use crate::math::{Quat, Vec3};
use std::collections::VecDeque;

/// MPI rank in `MPI_COMM_WORLD`.
pub type Rank = u32;

/// `MBS_NODE_RANK`.
pub const MBS_NODE_RANK: Rank = 0;
/// `TERRAIN_NODE_RANK`.
pub const TERRAIN_NODE_RANK: Rank = 1;

/// `TIRE_NODE_RANK(i)`.
pub fn tire_node_rank(i: u32) -> Rank {
    i + 2
}

/// Standard gravity of all nodes, `ChVehicleCosimBaseNode::m_gacc`, in m/s^2 along Z.
pub const GRAVITY: f64 = -9.81;

#[derive(Clone, Debug, PartialEq)]
pub enum CosimError {
    /// A received message differs from the posted receive.
    Mismatch {
        want: Want,
        source: Rank,
        tag: i32,
        datatype: Datatype,
        count: usize,
    },
    /// A configuration that `ChVehicleCosimBaseNode::Initialize` aborts on.
    Census(&'static str),
    /// Data that the C++ would abort on or read out of bounds.
    Invalid(&'static str),
    /// An operation that the current phase does not accept.
    Phase(&'static str),
}

impl std::fmt::Display for CosimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for CosimError {}

/// `ChVehicleCosimBaseNode::NodeType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeType {
    MbsWheeled,
    MbsTracked,
    Terrain,
    Tire,
}

impl NodeType {
    /// The integer that `Initialize` gathers from every rank.
    pub fn code(self) -> i32 {
        match self {
            Self::MbsWheeled => 0,
            Self::MbsTracked => 1,
            Self::Terrain => 2,
            Self::Tire => 3,
        }
    }

    /// `GetNodeTypeString`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::MbsWheeled => "MBS wheeled",
            Self::MbsTracked => "MBS tracked",
            Self::Tire => "Tire",
            Self::Terrain => "Terrain",
        }
    }
}

/// `ChVehicleCosimBaseNode::InterfaceType`, sent as one char (0 body, 1 mesh).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InterfaceType {
    Body,
    Mesh,
}

/// `BodyState`: position, orientation and velocities in the absolute frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyState {
    pub pos: Vec3,
    pub rot: Quat,
    pub lin_vel: Vec3,
    pub ang_vel: Vec3,
}

impl BodyState {
    /// Finite values and a unit quaternion (within 1e-6).
    pub fn valid(&self) -> bool {
        let finite = [self.pos, self.lin_vel, self.ang_vel];
        finite.iter().all(|v| v.is_finite())
            && self.rot.is_finite()
            && (self.rot.norm() - 1.).abs() <= 1e-6
    }
}

impl Default for BodyState {
    fn default() -> Self {
        Self {
            pos: Vec3::ZERO,
            rot: Quat::IDENTITY,
            lin_vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
        }
    }
}

impl BodyState {
    /// The 13 doubles of a state message.
    pub fn to_array(&self) -> [f64; 13] {
        let (p, q, v, w) = (self.pos, self.rot, self.lin_vel, self.ang_vel);
        [
            p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z,
        ]
    }

    pub fn from_slice(d: &[f64]) -> Option<Self> {
        let d: &[f64; 13] = d.get(..13)?.try_into().ok()?;
        Some(Self {
            pos: Vec3::new(d[0], d[1], d[2]),
            rot: Quat::new(d[3], d[4], d[5], d[6]),
            lin_vel: Vec3::new(d[7], d[8], d[9]),
            ang_vel: Vec3::new(d[10], d[11], d[12]),
        })
    }
}

/// `TerrainForce`: resultant force and moment at `point`, absolute frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TerrainForce {
    pub point: Vec3,
    pub force: Vec3,
    pub moment: Vec3,
}

impl TerrainForce {
    /// The 6 doubles of a force message (the point is not sent).
    pub fn to_array(&self) -> [f64; 6] {
        let (f, m) = (self.force, self.moment);
        [f.x, f.y, f.z, m.x, m.y, m.z]
    }

    pub fn from_slice(d: &[f64]) -> Option<Self> {
        let d: &[f64; 6] = d.get(..6)?.try_into().ok()?;
        Some(Self {
            point: Vec3::ZERO,
            force: Vec3::new(d[0], d[1], d[2]),
            moment: Vec3::new(d[3], d[4], d[5]),
        })
    }
}

/// `MeshState`: vertex positions and velocities in the absolute frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshState {
    pub vpos: Vec<Vec3>,
    pub vvel: Vec<Vec3>,
}

impl MeshState {
    /// Finite positions and velocities of `n` vertices.
    pub fn valid(&self, n: usize) -> bool {
        let finite = |a: &[Vec3]| a.len() == n && a.iter().all(|v| v.is_finite());
        finite(&self.vpos) && finite(&self.vvel)
    }
}

/// `MeshContact`: forces on the vertices in contact.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshContact {
    pub vidx: Vec<i32>,
    pub vforce: Vec<Vec3>,
}

/// Node counts from the all-gather in `ChVehicleCosimBaseNode::Initialize`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Census {
    pub types: Vec<i32>,
    pub wheeled_mbs: u32,
    pub tracked_mbs: u32,
    pub terrain: u32,
    pub tire: u32,
}

impl Census {
    /// Count the gathered node types and apply the checks of `Initialize`,
    /// which aborts all ranks on failure. Ranks that the checks would read
    /// past the end of the list are an error here.
    pub fn new(types: &[i32]) -> Result<Self, CosimError> {
        let count = |c| types.iter().filter(|&&t| t == c).count() as u32;
        let census = Self {
            types: types.to_vec(),
            wheeled_mbs: count(0),
            tracked_mbs: count(1),
            terrain: count(2),
            tire: count(3),
        };
        let at = |r: Rank| types.get(r as usize).copied();
        if census.wheeled_mbs + census.tracked_mbs != 1 {
            return Err(CosimError::Census("exactly one MBS node must be present"));
        }
        if census.tracked_mbs == 1 && census.tire > 0 {
            return Err(CosimError::Census("tire nodes in a tracked MBS simulation"));
        }
        if !matches!(at(MBS_NODE_RANK), Some(0 | 1)) {
            return Err(CosimError::Census("rank 0 is not running an MBS node"));
        }
        if at(TERRAIN_NODE_RANK) != Some(2) {
            return Err(CosimError::Census("rank 1 is not running a TERRAIN node"));
        }
        if (0..census.tire).any(|i| at(tire_node_rank(i)) != Some(3)) {
            return Err(CosimError::Census("a tire rank is not running a TIRE node"));
        }
        Ok(census)
    }

    /// `IsCosimNode`: every node but the extra terrain ranks.
    pub fn is_cosim_node(&self, rank: Rank, node_type: NodeType) -> bool {
        self.terrain == 1 || rank == TERRAIN_NODE_RANK || node_type != NodeType::Terrain
    }
}

/// `ChVehicleCosimBaseNode::OutputFilename`: `dir/root_<frame>.ext` with the
/// frame number as the format `%0{digits}d` that the header documents. The
/// compiled stream pads in front of the sign of a negative frame ("0-1" for
/// width 3 in place of "-01"); `compiled_quirks` does so too.
pub fn output_filename(
    dir: &str,
    root: &str,
    ext: &str,
    frame: i32,
    digits: usize,
    compiled_quirks: bool,
) -> String {
    let number = frame.to_string();
    let pad = "0".repeat(digits.saturating_sub(number.len()));
    match number.strip_prefix('-') {
        Some(n) if !compiled_quirks => format!("{dir}/{root}_-{pad}{n}.{ext}"),
        _ => format!("{dir}/{root}_{pad}{number}.{ext}"),
    }
}

/// One operation of a node.
#[derive(Clone, Debug, PartialEq)]
pub enum Op {
    /// A buffered `MPI_Send`: the driver sends it and polls again.
    Send(Message),
    /// A posted `MPI_Recv`: the driver delivers the matching message.
    Recv(Want),
    /// `MPI_Allgather` of one int per rank: the driver delivers all of them
    /// in rank order.
    AllGather(i32),
}

/// What the driver delivers for a receive or an all-gather.
#[derive(Clone, Debug, PartialEq)]
pub enum Input {
    Message(Message),
    Gathered(Vec<i32>),
}

/// A co-simulation node seen by a driver. The phases are those of the demos:
/// `initialize`, then `synchronize(step, step * dt)` and `advance(dt)` for each
/// step. After a phase call the driver polls until `poll` returns `None`.
pub trait Participant {
    fn rank(&self) -> Rank;
    fn node_type(&self) -> NodeType;
    fn initialize(&mut self) -> Result<(), CosimError>;
    fn synchronize(&mut self, step: i32, time: f64) -> Result<(), CosimError>;
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError>;
    fn poll(&mut self) -> Option<Op>;
    fn deliver(&mut self, input: Input) -> Result<(), CosimError>;
}

/// The operations of a phase in order. `K` says what a receive is for.
#[derive(Clone, Debug)]
pub(crate) struct Script<K> {
    ops: VecDeque<(Op, Option<K>)>,
    waiting: Option<(Op, K)>,
    aborted: bool,
}

impl<K: Clone> Default for Script<K> {
    fn default() -> Self {
        Self {
            ops: VecDeque::new(),
            waiting: None,
            aborted: false,
        }
    }
}

impl<K: Clone> Script<K> {
    pub(crate) fn send(&mut self, m: Message) {
        self.ops.push_back((Op::Send(m), None));
    }

    pub(crate) fn recv(&mut self, want: Want, key: K) {
        self.ops.push_back((Op::Recv(want), Some(key)));
    }

    pub(crate) fn gather(&mut self, value: i32, key: K) {
        self.ops.push_back((Op::AllGather(value), Some(key)));
    }

    pub(crate) fn idle(&self) -> bool {
        !self.aborted && self.ops.is_empty() && self.waiting.is_none()
    }

    /// Run the handler of an accepted input. A handler error is the
    /// `MPI_Abort` of the C++ rank: the node drops its pending operations and
    /// refuses every later call, so that no half-initialized state is used.
    pub(crate) fn guard(&mut self, result: Result<(), CosimError>) -> Result<(), CosimError> {
        if result.is_err() {
            self.ops.clear();
            self.waiting = None;
            self.aborted = true;
        }
        result
    }

    pub(crate) fn poll(&mut self) -> Option<Op> {
        if self.aborted {
            return None;
        }
        if let Some((op, _)) = &self.waiting {
            return Some(op.clone());
        }
        let (op, key) = self.ops.pop_front()?;
        if let Some(key) = key {
            self.waiting = Some((op.clone(), key));
        }
        Some(op)
    }

    /// Check the input against the waiting operation and return its key. On
    /// error the operation stays posted.
    pub(crate) fn take(&mut self, input: &Input) -> Result<K, CosimError> {
        if self.aborted {
            return Err(CosimError::Phase("the node aborted on an earlier error"));
        }
        let Some((op, key)) = &self.waiting else {
            return Err(CosimError::Phase("no receive is posted"));
        };
        match (op, input) {
            (Op::Recv(want), Input::Message(m)) => want.check(m)?,
            (Op::AllGather(_), Input::Gathered(_)) => {}
            _ => {
                return Err(CosimError::Phase(
                    "input does not answer the posted operation",
                ))
            }
        }
        let key = key.clone();
        self.waiting = None;
        Ok(key)
    }
}

/// Run every participant of one process in a single loop with a mailbox per
/// rank: initialization, then `steps` exchanges of `step_size` seconds. The
/// nodes must be given in rank order starting at 0. Returns every message in
/// the order sent.
pub fn serial(
    nodes: &mut [&mut dyn Participant],
    steps: i32,
    step_size: f64,
) -> Result<Vec<Message>, CosimError> {
    if !step_size.is_finite() || step_size <= 0. || steps < 0 {
        return Err(CosimError::Invalid("invalid step"));
    }
    let mut run = Serial::new(nodes)?;
    run.initialize(nodes)?;
    for step in 0..steps {
        run.synchronize(nodes, step, f64::from(step) * step_size)?;
        run.advance(nodes, step_size)?;
    }
    Ok(run.log)
}

/// The phases of [serial] one at a time, for a driver that stops between
/// them: one mailbox per rank and the messages sent so far.
#[derive(Clone, Debug)]
pub struct Serial {
    boxes: Vec<Mailbox>,
    /// Every message in the order sent.
    pub log: Vec<Message>,
}

impl Serial {
    /// Mailboxes for `nodes`, which must be in rank order starting at 0.
    pub fn new(nodes: &[&mut dyn Participant]) -> Result<Self, CosimError> {
        if nodes
            .iter()
            .enumerate()
            .any(|(i, n)| n.rank() as usize != i)
        {
            return Err(CosimError::Invalid("participants must be in rank order"));
        }
        Ok(Self {
            boxes: vec![Mailbox::default(); nodes.len()],
            log: Vec::new(),
        })
    }

    /// `Initialize` of every node and its exchange.
    pub fn initialize(&mut self, nodes: &mut [&mut dyn Participant]) -> Result<(), CosimError> {
        for node in nodes.iter_mut() {
            node.initialize()?;
        }
        self.phase(nodes)
    }

    /// `Synchronize(step, time)` of every node and its exchange.
    pub fn synchronize(
        &mut self,
        nodes: &mut [&mut dyn Participant],
        step: i32,
        time: f64,
    ) -> Result<(), CosimError> {
        for node in nodes.iter_mut() {
            node.synchronize(step, time)?;
        }
        self.phase(nodes)
    }

    /// `Advance(step_size)` of every node.
    pub fn advance(
        &mut self,
        nodes: &mut [&mut dyn Participant],
        step_size: f64,
    ) -> Result<(), CosimError> {
        for node in nodes.iter_mut() {
            node.advance(step_size)?;
        }
        Ok(())
    }

    fn phase(&mut self, nodes: &mut [&mut dyn Participant]) -> Result<(), CosimError> {
        if nodes.len() != self.boxes.len() {
            return Err(CosimError::Invalid("participants must be in rank order"));
        }
        let mut gather: Vec<Option<i32>> = vec![None; nodes.len()];
        loop {
            let mut progress = false;
            for (i, node) in nodes.iter_mut().enumerate() {
                while let Some(op) = node.poll() {
                    match op {
                        Op::Send(m) => {
                            let dest = self
                                .boxes
                                .get_mut(m.dest as usize)
                                .ok_or(CosimError::Invalid("send to a missing rank"))?;
                            self.log.push(m.clone());
                            dest.push(m);
                            progress = true;
                        }
                        Op::Recv(want) => match self.boxes[i].take(&want) {
                            Some(m) => {
                                node.deliver(Input::Message(m))?;
                                progress = true;
                            }
                            None => break,
                        },
                        Op::AllGather(v) => {
                            if gather[i].is_none() {
                                gather[i] = Some(v);
                                progress = true;
                            }
                            if gather.iter().all(Option::is_some) {
                                let all: Vec<i32> = gather.iter().flatten().copied().collect();
                                node.deliver(Input::Gathered(all))?;
                                gather[i] = Some(v);
                                progress = true;
                            } else {
                                break;
                            }
                        }
                    }
                }
            }
            if !progress {
                break;
            }
        }
        if nodes.iter_mut().any(|n| n.poll().is_some()) {
            return Err(CosimError::Phase("deadlock: a receive has no message"));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::nodes::*;
    use super::*;
    use crate::mbs_yaml::utils::{BoxShape, ContactMaterial, SphereShape};

    #[test]
    fn census_rejects_what_initialize_aborts_on() {
        assert!(Census::new(&[0, 2, 3, 3]).is_ok());
        assert!(Census::new(&[1, 2, 2])
            .unwrap()
            .is_cosim_node(0, NodeType::MbsTracked));
        let c = Census::new(&[0, 2, 3, 2]).unwrap();
        assert!(!c.is_cosim_node(3, NodeType::Terrain) && c.is_cosim_node(1, NodeType::Terrain));
        for bad in [
            &[0, 0, 2][..],
            &[2, 2],
            &[1, 2, 3],
            &[2, 0, 3],
            &[0, 3, 2],
            &[0, 2, 2, 3],
            &[0],
            &[3, 3],
        ] {
            assert!(
                matches!(Census::new(bad), Err(CosimError::Census(_))),
                "{bad:?}"
            );
        }
    }

    #[test]
    fn messages_decode_and_match_in_order() {
        let m = Message::doubles(2, 1, 7, &[1.5, -2.]);
        let back = Message::decode(2, 1, &m.encode()).unwrap();
        assert_eq!(back, m);
        assert_eq!(back.count(), 2);
        assert!(Message::decode(2, 1, &[0, 0, 0, 0, 9]).is_none());
        assert!(Message::decode(2, 1, &[0, 0, 0, 0, 2, 1, 2]).is_none());
        assert!(Message::decode(2, 1, &[0, 0]).is_none());
        assert!(m.as_ints().is_none());
        let mut b = Mailbox::default();
        b.push(Message::ints(0, 1, 5, &[1]));
        b.push(Message::ints(0, 1, 4, &[2]));
        b.push(Message::ints(0, 1, 5, &[3]));
        let w = Want::new(0, 5, Datatype::Int, 1);
        assert_eq!(b.take(&w).unwrap().as_ints(), Some(vec![1]));
        assert_eq!(b.take(&w).unwrap().as_ints(), Some(vec![3]));
        assert!(b.take(&w).is_none());
        assert_eq!(b.len(), 1);
        assert!(Want::new(0, 4, Datatype::Double, 1)
            .check(&Message::ints(0, 1, 4, &[2]))
            .is_err());
        assert!(Want::new(0, 4, Datatype::Int, 2)
            .check(&Message::ints(0, 1, 4, &[2]))
            .is_err());
        assert_eq!(
            output_filename("out", "vis", "dat", 7, 5, false),
            "out/vis_00007.dat"
        );
        assert_eq!(
            output_filename("out", "vis", "dat", -1, 3, true),
            "out/vis_0-1.dat"
        );
    }

    fn mesh() -> CosimMesh {
        CosimMesh {
            vertices: vec![Vec3::ZERO, Vec3::X, Vec3::Y],
            normals: vec![Vec3::Z],
            face_vertices: vec![[0, 1, 2]],
            face_normals: vec![[0, 0, 0]],
            material: 1,
        }
    }

    #[test]
    fn geometry_round_trip_and_rejections() {
        let mut g = BypassTire::new(10., 0.5, 0.2).unwrap().geometry();
        let axis = g.cylinders[0].rot.rotate(Vec3::Z);
        assert!((axis - Vec3::Y).norm() < 1e-15);
        g.boxes.push(BoxShape {
            pos: Vec3::X,
            rot: Quat::IDENTITY,
            dims: Vec3::new(1., 2., 3.),
            material: 0,
            color: None,
        });
        g.spheres.push(SphereShape {
            pos: Vec3::Y,
            radius: 0.3,
            material: 0,
            color: None,
        });
        g.materials.push(ContactMaterial::default());
        g.cylinders[0].material = 1;
        g.hulls = 2;
        g.meshes.push(mesh());
        let msgs = g.encode(2, 1).unwrap();
        assert_eq!(msgs.len(), 1 + 2 + 1 + 1 + 1 + 3);
        let mut r = GeometryReader::new(2);
        for m in &msgs {
            assert!(!r.done());
            r.accept(m).unwrap();
        }
        assert!(r.accept(&msgs[0]).is_err());
        assert_eq!(r.finish().unwrap(), g);
        // A mesh needs one normal triple per face; negative counts are refused.
        let mut bad = CosimGeometry::default();
        bad.meshes.push(CosimMesh {
            face_normals: vec![],
            ..mesh()
        });
        assert!(bad.encode(2, 1).is_err());
        let mut r = GeometryReader::new(2);
        assert!(r
            .accept(&Message::ints(2, 1, 0, &[0, -1, 0, 0, 0, 0]))
            .is_err());
        assert_eq!(r.want(), Some(Want::new(2, 0, Datatype::Int, 6)));
        assert!(r.accept(&Message::ints(3, 1, 0, &[0; 6])).is_err());
    }

    // A tire with a three-vertex mesh, MESH interface.
    struct MeshTire {
        forces: Vec<MeshContact>,
        z: f64,
    }

    impl Tire for MeshTire {
        fn interface(&self) -> InterfaceType {
            InterfaceType::Mesh
        }
        fn initialize_tire(&mut self, location: Vec3) -> Result<(), CosimError> {
            self.z = location.z;
            Ok(())
        }
        fn mass(&self) -> f64 {
            2.
        }
        fn radius(&self) -> f64 {
            0.3
        }
        fn width(&self) -> f64 {
            0.1
        }
        fn geometry(&self) -> CosimGeometry {
            CosimGeometry {
                materials: vec![ContactMaterial::default()],
                meshes: vec![mesh()],
                ..CosimGeometry::default()
            }
        }
        fn apply_spindle_state(&mut self, state: &BodyState) -> Result<(), CosimError> {
            self.z = state.pos.z;
            Ok(())
        }
        fn load_mesh_state(&self) -> MeshState {
            let p = |v: Vec3| v + Vec3::new(0., 0., self.z);
            MeshState {
                vpos: mesh().vertices.into_iter().map(p).collect(),
                vvel: vec![Vec3::ZERO; 3],
            }
        }
        fn apply_mesh_forces(&mut self, c: &MeshContact) -> Result<(), CosimError> {
            self.forces.push(c.clone());
            Ok(())
        }
        fn load_spindle_force(&self) -> TerrainForce {
            let f = self.forces.last().map_or(Vec3::ZERO, |c| {
                c.vforce.iter().fold(Vec3::ZERO, |a, &b| a + b)
            });
            TerrainForce {
                force: f,
                ..TerrainForce::default()
            }
        }
        fn advance(&mut self, _: f64) -> Result<(), CosimError> {
            Ok(())
        }
    }

    // A penalty floor at z = 0 for vertices and bodies.
    #[derive(Default)]
    struct Floor {
        states: Vec<BodyState>,
        mesh: Vec<MeshState>,
        mesh_support: bool,
    }

    impl Terrain for Floor {
        fn init_height(&self) -> f64 {
            0.
        }
        fn supports_mesh(&self) -> bool {
            self.mesh_support
        }
        fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
            self.states = vec![BodyState::default(); setup.locations.len()];
            self.mesh = vec![MeshState::default(); setup.locations.len()];
            Ok(())
        }
        fn update_rigid_proxy(&mut self, i: usize, s: &BodyState) {
            self.states[i] = *s;
        }
        fn rigid_force(&mut self, i: usize) -> TerrainForce {
            let pen = (-self.states[i].pos.z).max(0.);
            TerrainForce {
                force: Vec3::new(0., 0., 1000. * pen),
                ..TerrainForce::default()
            }
        }
        fn update_mesh_proxy(&mut self, i: usize, s: &MeshState) {
            self.mesh[i] = s.clone();
        }
        fn mesh_force(&mut self, i: usize) -> MeshContact {
            let mut c = MeshContact::default();
            for (k, p) in self.mesh[i].vpos.iter().enumerate() {
                if p.z < 0. {
                    c.vidx.push(k as i32);
                    c.vforce.push(Vec3::new(0., 0., -1000. * p.z));
                }
            }
            c
        }
        fn advance(&mut self, _: f64) -> Result<(), CosimError> {
            Ok(())
        }
    }

    // Contact at every call: one unit force on the body, one on vertex 0.
    struct Sticky;

    impl Terrain for Sticky {
        fn init_height(&self) -> f64 {
            0.
        }
        fn supports_mesh(&self) -> bool {
            true
        }
        fn on_initialize(&mut self, _: &TerrainSetup) -> Result<(), CosimError> {
            Ok(())
        }
        fn update_rigid_proxy(&mut self, _: usize, _: &BodyState) {}
        fn rigid_force(&mut self, _: usize) -> TerrainForce {
            TerrainForce {
                force: Vec3::Z,
                ..TerrainForce::default()
            }
        }
        fn mesh_force(&mut self, _: usize) -> MeshContact {
            MeshContact {
                vidx: vec![0],
                vforce: vec![Vec3::Z],
            }
        }
        fn advance(&mut self, _: f64) -> Result<(), CosimError> {
            Ok(())
        }
    }

    // One spindle falling at 1 m/s from z = 0.01.
    struct Drop {
        z: f64,
        forces: Vec<f64>,
    }

    impl WheeledMbs for Drop {
        fn initialize_mbs(
            &mut self,
            _: [f64; 2],
            h: f64,
            path: &[Vec3],
        ) -> Result<usize, CosimError> {
            assert_eq!(path.len(), 3);
            self.z = h + 0.01 - 0.05;
            Ok(1)
        }
        fn spindle_state(&self, _: usize) -> BodyState {
            BodyState {
                pos: Vec3::new(0., 0., self.z),
                lin_vel: Vec3::new(0., 0., -1.),
                ..BodyState::default()
            }
        }
        fn spindle_load(&self, _: usize) -> f64 {
            50.
        }
        fn apply_tire_info(&mut self, info: &[[f64; 3]]) {
            assert_eq!(info, &[[2., 0.3, 0.1]]);
        }
        fn spindle_position(&self, i: usize) -> Vec3 {
            self.spindle_state(i).pos
        }
        fn apply_spindle_force(&mut self, _: usize, f: &TerrainForce) {
            self.forces.push(f.force.z);
        }
        fn chassis_position(&self) -> Vec3 {
            Vec3::new(1., 0., self.z)
        }
        fn advance(&mut self, h: f64) -> Result<(), CosimError> {
            self.z -= h;
            Ok(())
        }
    }

    #[test]
    fn mesh_interface_sends_contact_indices_and_forces() {
        let mut mbs = WheeledMbsNode::new(
            Drop {
                z: 0.,
                forces: vec![],
            },
            1e-3,
        )
        .unwrap();
        let mut terrain = TerrainNode::new(
            Floor {
                mesh_support: true,
                ..Floor::default()
            },
            4.,
            1.,
        )
        .unwrap();
        terrain.path = straight_path(4.);
        let mut tire = TireNode::new(
            MeshTire {
                forces: vec![],
                z: 0.,
            },
            0,
        )
        .unwrap();
        let log = serial(&mut [&mut mbs, &mut terrain, &mut tire], 20, 2e-3).unwrap();
        // Step 0 sends no contact; the penetration then grows by 2 mm a step.
        assert_eq!(tire.physics.forces[0].vidx.len(), 0);
        let f = &mbs.physics.forces;
        assert_eq!(f.len(), 20);
        assert_eq!(f[0], 0.);
        let pen = |k: f64| 0.002 * k - 0.01;
        for (k, &fz) in f.iter().enumerate().skip(1) {
            let want = 3. * 1000. * pen(k as f64).max(0.);
            assert!((fz - want).abs() < 1e-9, "step {k}: {fz} vs {want}");
        }
        assert!(log
            .iter()
            .any(|m| m.datatype == Datatype::Int && m.count() == 3 && m.tag > 0));
        assert_eq!(terrain.setup().load_mass, vec![52.]);
        // A terrain without MESH support refuses the interface.
        let mut mbs = WheeledMbsNode::new(
            Drop {
                z: 0.,
                forces: vec![],
            },
            1e-3,
        )
        .unwrap();
        let mut terrain = TerrainNode::new(Floor::default(), 4., 1.).unwrap();
        terrain.path = straight_path(4.);
        let mut tire = TireNode::new(
            MeshTire {
                forces: vec![],
                z: 0.,
            },
            0,
        )
        .unwrap();
        assert!(matches!(
            serial(&mut [&mut mbs, &mut terrain, &mut tire], 1, 1e-3),
            Err(CosimError::Invalid(_))
        ));
    }

    // Chrono asks the terrain for forces from step 1 on (`step_number > 0`),
    // through both interfaces.
    #[test]
    fn no_terrain_force_at_step_zero() {
        for mesh in [false, true] {
            let drop = Drop {
                z: 0.,
                forces: vec![],
            };
            let mut mbs = WheeledMbsNode::new(drop, 1e-3).unwrap();
            let mut terrain = TerrainNode::new(Sticky, 4., 1.).unwrap();
            terrain.path = straight_path(4.);
            if mesh {
                let t = MeshTire {
                    forces: vec![],
                    z: 0.,
                };
                let mut tire = TireNode::new(t, 0).unwrap();
                serial(&mut [&mut mbs, &mut terrain, &mut tire], 2, 1e-3).unwrap();
                assert!(tire.physics.forces[0].vidx.is_empty());
                assert_eq!(tire.physics.forces[1].vidx, vec![0]);
            } else {
                let mut tire = TireNode::new(BypassTire::new(2., 0.3, 0.1).unwrap(), 0).unwrap();
                serial(&mut [&mut mbs, &mut terrain, &mut tire], 2, 1e-3).unwrap();
            }
            assert_eq!(mbs.physics.forces, vec![0., 1.], "mesh {mesh}");
        }
    }

    // Two tracks of two shoes at z = -0.01 and -0.02.
    struct Tracks {
        forces: Vec<(usize, usize, f64)>,
    }

    impl TrackedMbs for Tracks {
        fn initialize_mbs(
            &mut self,
            _: [f64; 2],
            _: f64,
            _: &[Vec3],
        ) -> Result<Vec<usize>, CosimError> {
            Ok(vec![2, 2])
        }
        fn shoe_state(&self, t: usize, s: usize) -> BodyState {
            BodyState {
                pos: Vec3::new(s as f64, t as f64, -0.01 * (s + 1) as f64),
                ..BodyState::default()
            }
        }
        fn shoe_position(&self, t: usize, s: usize) -> Vec3 {
            self.shoe_state(t, s).pos
        }
        fn apply_shoe_force(&mut self, t: usize, s: usize, f: &TerrainForce) {
            assert_eq!(f.point, self.shoe_position(t, s));
            self.forces.push((t, s, f.force.z));
        }
        fn shoe_geometry(&self) -> CosimGeometry {
            BypassTire::new(0., 0.1, 0.1).unwrap().geometry()
        }
        fn shoe_mass(&self) -> f64 {
            3.
        }
        fn sprocket_addendum_radius(&self) -> f64 {
            0.25
        }
        fn chassis_position(&self) -> Vec3 {
            Vec3::ZERO
        }
        fn advance(&mut self, _: f64) -> Result<(), CosimError> {
            Ok(())
        }
    }

    #[test]
    fn tracked_node_exchanges_all_shoes_at_once() {
        let mut mbs = TrackedMbsNode::new(Tracks { forces: vec![] }, 1e-3).unwrap();
        let mut rig = DbpRig::new(DbpRigKind::ImposedAngVel {
            ang_vel: 2.,
            force_rate: 1.,
        })
        .unwrap();
        rig.dbp_filter_window = 0.002;
        mbs.dbp = Some(rig);
        let mut terrain = TerrainNode::new(Floor::default(), 4., 1.).unwrap();
        let log = serial(&mut [&mut mbs, &mut terrain], 3, 1e-3).unwrap();
        let setup = terrain.setup();
        assert!(!setup.wheeled && setup.object_map == vec![0; 4] && setup.load_mass == vec![3.]);
        assert_eq!(setup.locations.len(), 4);
        // Forces arrive from step 1 on.
        let f = &mbs.physics.forces;
        assert_eq!(f.len(), 12);
        assert!(f[..4].iter().all(|x| x.2 == 0.));
        assert!((f[5].2 - 20.).abs() < 1e-12 && (f[4].2 - 10.).abs() < 1e-12);
        assert_eq!(log.iter().filter(|m| m.count() == 52).count(), 3);
        // The rig takes the sprocket addendum radius at initialization.
        let rig = mbs.dbp.as_ref().unwrap();
        assert_eq!((rig.ang_vel(), rig.slip(0.25)), (2., 0.5));
        // Tire nodes are not allowed with a tracked MBS node.
        let mut mbs = TrackedMbsNode::new(Tracks { forces: vec![] }, 1e-3).unwrap();
        let mut terrain = TerrainNode::new(Floor::default(), 4., 1.).unwrap();
        let mut tire = TireNode::new(BypassTire::new(1., 0.3, 0.2).unwrap(), 0).unwrap();
        assert!(matches!(
            serial(&mut [&mut mbs, &mut terrain, &mut tire], 1, 1e-3),
            Err(CosimError::Census(_))
        ));
    }

    #[test]
    fn phases_and_inputs_out_of_order_are_refused() {
        let mut tire = TireNode::new(BypassTire::new(1., 0.3, 0.2).unwrap(), 0).unwrap();
        assert!(tire.synchronize(0, 0.).is_err());
        assert!(tire.deliver(Input::Gathered(vec![0, 2, 3])).is_err());
        tire.initialize().unwrap();
        assert!(tire.initialize().is_err());
        assert_eq!(tire.poll(), Some(Op::AllGather(3)));
        assert_eq!(tire.poll(), Some(Op::AllGather(3)));
        assert!(tire
            .deliver(Input::Message(Message::ints(0, 2, 0, &[1])))
            .is_err());
        tire.deliver(Input::Gathered(vec![0, 2, 3])).unwrap();
        // A wrong count keeps the receive posted.
        let bad = Message::doubles(0, 2, 0, &[1., 2.]);
        assert!(tire.deliver(Input::Message(bad)).is_err());
        assert_eq!(
            tire.poll(),
            Some(Op::Recv(Want::new(0, 0, Datatype::Double, 3)))
        );
        assert!(tire.advance(1e-3).is_err());
        assert!(OtherNode::new(1).is_none());
        let mut other = OtherNode::new(3).unwrap();
        other.initialize().unwrap();
        assert_eq!(other.poll(), Some(Op::AllGather(2)));
        other.deliver(Input::Gathered(vec![0, 2, 2, 2])).unwrap();
        assert_eq!(other.census().unwrap().terrain, 3);
        assert!(WheeledMbsNode::new(
            Drop {
                z: 0.,
                forces: vec![]
            },
            0.
        )
        .is_none());
        assert_eq!(substeps(2.5e-3, 1e-3).unwrap().len(), 3);
        let mut a = OtherNode::new(2).unwrap();
        assert!(serial(&mut [&mut a], 1, 1e-3).is_err());
    }
}
