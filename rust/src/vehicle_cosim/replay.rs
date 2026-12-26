//! Replay of a recorded MPI co-simulation (`src/tests/rust/vehicle-cosim.sh`).
//! The physics of each rank comes from the trace: the MBS node replays the
//! spindle states and chassis positions that the C++ rig node sent, the
//! terrain replays its contact forces. The tire is the rigid mesh tire node
//! built from its JSON and Wavefront files. Everything else (message order,
//! sizes, tags, the tire conduit and geometry, the geometry codec and the
//! drawbar-pull filters) is computed by the nodes, so a replay that reproduces
//! the trace checks the protocol against the compiled C++. The motion itself
//! comes from the trace.
//!
//! Trace lines: `M,rank,seq,op,peer,tag,datatype,count,values...` with op 0
//! send, 1 receive, 2 all-gather (own value, then all values), and
//! `D,step,time,location,lin_vel,ang_vel,slip,filtered_slip,dbp,filtered_dbp`
//! for the rig after each step.

use super::flexible_tire::FlexibleTire;
use super::geometry::CosimGeometry;
use super::granular_dem::GranularDemTerrain;
use super::granular_omp::GranularOmpTerrain;
use super::message::{Datatype, Message};
use super::nodes::{BypassTire, Terrain, TerrainSetup, Tire, WheeledMbs};
use super::rig::TestRig;
use super::rigid_terrain::RigidTerrain;
use super::rigid_tire::RigidMeshTire;
use super::scm_terrain::ScmTerrain;
use super::tracked_vehicle::{InitialTrackedVehicle, TrackedVehicleNode};
use super::{
    BodyState, CosimError, InterfaceType, MeshContact, MeshState, OtherNode, Participant, Rank,
    TerrainForce, TerrainNode, TireNode, TrackedMbsNode, WheeledMbsNode, MBS_NODE_RANK,
    TERRAIN_NODE_RANK,
};
use crate::math::Vec3;

/// One recorded MPI call.
#[derive(Clone, Debug, PartialEq)]
pub enum Traffic {
    Sent(Message),
    Received(Message),
    /// Own value, then the values of all ranks.
    Gathered(i32, Vec<i32>),
}

/// The rig's drawbar-pull output after one step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DbpSample {
    pub step: i32,
    pub time: f64,
    pub location: f64,
    pub lin_vel: f64,
    pub ang_vel: f64,
    pub slip: f64,
    pub filtered_slip: f64,
    pub dbp: f64,
    pub filtered_dbp: f64,
}

/// Ranks a trace may name: `MPI_COMM_WORLD` of a co-simulation has the MBS,
/// terrain and tire ranks and a few extra terrain ranks, far fewer than 2^16.
pub const MAX_TRACE_RANKS: usize = 1 << 16;

/// A parsed trace.
#[derive(Clone, Debug, Default)]
pub struct Trace {
    /// Calls of each rank in order.
    pub ranks: Vec<Vec<Traffic>>,
    pub dbp: Vec<DbpSample>,
}

fn number(s: &str) -> Option<f64> {
    match s {
        "nan" | "-nan" => Some(f64::NAN),
        _ => s.parse().ok(),
    }
}

fn message(source: Rank, dest: Rank, tag: i32, dt: Datatype, v: &[&str]) -> Option<Message> {
    Some(match dt {
        Datatype::Double => {
            let d: Option<Vec<f64>> = v.iter().map(|s| number(s)).collect();
            Message::doubles(source, dest, tag, &d?)
        }
        Datatype::Float => {
            let d: Option<Vec<f32>> = v.iter().map(|s| number(s).map(|x| x as f32)).collect();
            Message::floats(source, dest, tag, &d?)
        }
        Datatype::Int => {
            let d: Option<Vec<i32>> = v.iter().map(|s| s.parse().ok()).collect();
            Message::ints(source, dest, tag, &d?)
        }
        Datatype::Char => {
            let d: Option<Vec<u8>> = v.iter().map(|s| s.parse().ok()).collect();
            Message::chars(source, dest, tag, &d?)
        }
    })
}

impl Trace {
    /// `None` for a malformed line or a rank of [MAX_TRACE_RANKS] or more.
    pub fn parse(text: &str) -> Option<Self> {
        let mut t = Self::default();
        for line in text.lines().filter(|l| !l.trim().is_empty()) {
            let f: Vec<&str> = line.trim().split(',').collect();
            match *f.first()? {
                "M" => {
                    let rank: usize = f.get(1)?.parse().ok()?;
                    if rank >= MAX_TRACE_RANKS {
                        return None;
                    }
                    let op: u8 = f.get(3)?.parse().ok()?;
                    let peer: i64 = f.get(4)?.parse().ok()?;
                    let tag: i32 = f.get(5)?.parse().ok()?;
                    let dt = Datatype::from_code(f.get(6)?.parse().ok()?)?;
                    let count: usize = f.get(7)?.parse().ok()?;
                    if t.ranks.len() <= rank {
                        t.ranks.resize(rank + 1, Vec::new());
                    }
                    let r = rank as Rank;
                    let item = match op {
                        0 | 1 => {
                            let v = f.get(8..)?;
                            if v.len() != count {
                                return None;
                            }
                            let peer = Rank::try_from(peer).ok()?;
                            if op == 0 {
                                Traffic::Sent(message(r, peer, tag, dt, v)?)
                            } else {
                                Traffic::Received(message(peer, r, tag, dt, v)?)
                            }
                        }
                        2 => {
                            let own = f.get(8)?.parse().ok()?;
                            let all: Option<Vec<i32>> =
                                f.get(9..)?.iter().map(|s| s.parse().ok()).collect();
                            let all = all?;
                            if all.len() != count {
                                return None;
                            }
                            Traffic::Gathered(own, all)
                        }
                        _ => return None,
                    };
                    t.ranks[rank].push(item);
                }
                "D" => {
                    let v: Option<Vec<f64>> = f.get(2..10)?.iter().map(|s| number(s)).collect();
                    let v = v?;
                    t.dbp.push(DbpSample {
                        step: f.get(1)?.parse().ok()?,
                        time: v[0],
                        location: v[1],
                        lin_vel: v[2],
                        ang_vel: v[3],
                        slip: v[4],
                        filtered_slip: v[5],
                        dbp: v[6],
                        filtered_dbp: v[7],
                    });
                }
                _ => return None,
            }
        }
        Some(t)
    }

    fn sent(&self, rank: Rank) -> impl Iterator<Item = &Message> {
        self.ranks
            .get(rank as usize)
            .into_iter()
            .flatten()
            .filter_map(|t| match t {
                Traffic::Sent(m) => Some(m),
                _ => None,
            })
    }
}

/// Rig physics replayed from the trace of rank 0 (one spindle).
#[derive(Clone, Debug, Default)]
pub struct TraceMbs {
    initial: BodyState,
    load: f64,
    states: Vec<BodyState>,
    chassis: Vec<Vec3>,
    dbp: Vec<(f64, f64)>,
    step: usize,
    /// Calls the node made, for checks: received tire info and forces.
    pub tire_info: Vec<[f64; 3]>,
    pub forces: Vec<TerrainForce>,
    pub terrain: Option<([f64; 2], f64, Vec<Vec3>)>,
}

impl WheeledMbs for TraceMbs {
    fn initialize_mbs(
        &mut self,
        size: [f64; 2],
        height: f64,
        path: &[Vec3],
    ) -> Result<usize, CosimError> {
        self.terrain = Some((size, height, path.to_vec()));
        Ok(1)
    }
    fn spindle_state(&self, _i: usize) -> BodyState {
        if self.step == 0 && self.states.is_empty() {
            return self.initial;
        }
        self.states.get(self.step).copied().unwrap_or(self.initial)
    }
    fn spindle_load(&self, _i: usize) -> f64 {
        self.load
    }
    fn apply_tire_info(&mut self, info: &[[f64; 3]]) {
        self.tire_info = info.to_vec();
    }
    fn spindle_position(&self, i: usize) -> Vec3 {
        self.spindle_state(i).pos
    }
    fn apply_spindle_force(&mut self, _i: usize, force: &TerrainForce) {
        self.forces.push(*force);
    }
    fn chassis_position(&self) -> Vec3 {
        self.chassis.get(self.step).copied().unwrap_or(Vec3::ZERO)
    }
    fn advance(&mut self, _h: f64) -> Result<(), CosimError> {
        self.step += 1;
        Ok(())
    }
    fn dbp_inputs(&self) -> (f64, f64) {
        self.dbp.get(self.step - 1).copied().unwrap_or((0., 0.))
    }
}

/// Terrain replaying its recorded contact forces.
#[derive(Clone, Debug, Default)]
pub struct TraceTerrain {
    height: f64,
    forces: Vec<TerrainForce>,
    /// The recorded vertex forces of a MESH run, one entry per step.
    contacts: Vec<MeshContact>,
    step: usize,
    pub setup: Option<TerrainSetup>,
    pub states: Vec<BodyState>,
    /// The mesh states received in a MESH run.
    pub meshes: Vec<MeshState>,
    pub chassis: Vec<Vec3>,
}

impl TraceTerrain {
    /// A terrain of initial height `height` (m) that returns `forces` at
    /// the successive steps, then zero.
    pub fn new(height: f64, forces: Vec<TerrainForce>) -> Self {
        Self {
            height,
            forces,
            ..Self::default()
        }
    }
}

impl Terrain for TraceTerrain {
    fn init_height(&self) -> f64 {
        self.height
    }
    fn supports_mesh(&self) -> bool {
        !self.contacts.is_empty()
    }
    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        self.setup = Some(setup.clone());
        Ok(())
    }
    fn update_rigid_proxy(&mut self, _i: usize, state: &BodyState) {
        self.states.push(*state);
    }
    fn rigid_force(&mut self, _i: usize) -> TerrainForce {
        self.forces.get(self.step).copied().unwrap_or_default()
    }
    fn update_mesh_proxy(&mut self, _i: usize, state: &MeshState) {
        self.meshes.push(state.clone());
    }
    fn mesh_force(&mut self, _i: usize) -> MeshContact {
        self.contacts.get(self.step).cloned().unwrap_or_default()
    }
    fn on_synchronize(&mut self, _step: i32, _time: f64, chassis: Vec3) {
        self.chassis.push(chassis);
    }
    fn advance(&mut self, _step_size: f64) -> Result<(), CosimError> {
        self.step += 1;
        Ok(())
    }
}

/// The tire node of a rig trace: the rigid mesh tire or the bypass tire.
#[derive(Clone, Debug)]
pub enum ReplayTire {
    Rigid(Box<RigidMeshTire>),
    Bypass(BypassTire),
    Flexible(Box<FlexibleTire>),
}

macro_rules! each_tire {
    ($self:expr, $t:ident => $e:expr) => {
        match $self {
            ReplayTire::Rigid($t) => $e,
            ReplayTire::Bypass($t) => $e,
            ReplayTire::Flexible($t) => $e,
        }
    };
}

impl Tire for ReplayTire {
    fn interface(&self) -> InterfaceType {
        each_tire!(self, t => t.interface())
    }
    fn initialize_tire(&mut self, location: Vec3) -> Result<(), CosimError> {
        each_tire!(self, t => t.initialize_tire(location))
    }
    fn mass(&self) -> f64 {
        each_tire!(self, t => t.mass())
    }
    fn radius(&self) -> f64 {
        each_tire!(self, t => t.radius())
    }
    fn width(&self) -> f64 {
        each_tire!(self, t => t.width())
    }
    fn geometry(&self) -> CosimGeometry {
        each_tire!(self, t => t.geometry())
    }
    fn set_spindle_mass(&mut self, mass: f64) -> Result<(), CosimError> {
        each_tire!(self, t => t.set_spindle_mass(mass))
    }
    fn apply_spindle_state(&mut self, state: &BodyState) -> Result<(), CosimError> {
        each_tire!(self, t => t.apply_spindle_state(state))
    }
    fn apply_spindle_force(&mut self, force: &TerrainForce) {
        each_tire!(self, t => t.apply_spindle_force(force))
    }
    fn load_mesh_state(&self) -> MeshState {
        each_tire!(self, t => t.load_mesh_state())
    }
    fn apply_mesh_forces(&mut self, contact: &MeshContact) -> Result<(), CosimError> {
        each_tire!(self, t => t.apply_mesh_forces(contact))
    }
    fn load_spindle_force(&self) -> TerrainForce {
        each_tire!(self, t => t.load_spindle_force())
    }
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        each_tire!(self, t => t.advance(step_size))
    }
}

/// The three replay nodes of a single-wheel rig trace.
pub struct RigReplay {
    pub mbs: WheeledMbsNode<TraceMbs>,
    pub terrain: TerrainNode<TraceTerrain>,
    pub tire: TireNode<ReplayTire>,
    pub steps: i32,
}

/// Build the replay nodes of a single-wheel rig trace. `rig` is the drawbar
/// pull rig the run used; `tire` the tire node's tire; `terrain_height`,
/// `dims` and `path` are the terrain's `GetInitHeight`, patch size and path;
/// the step is that of the run.
#[allow(clippy::too_many_arguments)]
pub fn rig_replay(
    trace: &Trace,
    rig: Option<super::DbpRig>,
    tire: ReplayTire,
    terrain_height: f64,
    dims: [f64; 2],
    path: Vec<Vec3>,
    step_size: f64,
) -> Result<RigReplay, CosimError> {
    let bad = CosimError::Invalid("trace does not describe a single-wheel rig");
    let mut mbs = TraceMbs::default();
    let tire_rank = super::tire_node_rank(0);
    for m in trace.sent(MBS_NODE_RANK) {
        let d = m.as_doubles().unwrap_or_default();
        match (m.dest, m.tag, d.len()) {
            (r, 0, 3) if r == tire_rank => mbs.initial.pos = Vec3::new(d[0], d[1], d[2]),
            (r, 0, 1) if r == tire_rank => mbs.load = d[0],
            (r, _, 13) if r == tire_rank => mbs
                .states
                .push(BodyState::from_slice(&d).ok_or(bad.clone())?),
            (TERRAIN_NODE_RANK, t, 3) if t > 0 || !mbs.states.is_empty() => {
                mbs.chassis.push(Vec3::new(d[0], d[1], d[2]))
            }
            _ => {}
        }
    }
    mbs.dbp = trace.dbp.iter().map(|s| (s.lin_vel, s.dbp)).collect();
    let steps = mbs.states.len() as i32;
    let mut mbs_node = WheeledMbsNode::new(mbs, step_size).ok_or(bad.clone())?;
    mbs_node.dbp = rig;

    let tire_node = TireNode::new(tire, 0).ok_or(bad.clone())?;

    let mut terrain = TraceTerrain {
        height: terrain_height,
        ..TraceTerrain::default()
    };
    for m in trace
        .sent(TERRAIN_NODE_RANK)
        .filter(|m| m.dest == tire_rank && m.tag >= 0)
    {
        // A MESH run sends the vertex indices, then one force for each.
        if let Some(vidx) = m.as_ints() {
            let vforce = Vec::new();
            terrain.contacts.push(MeshContact { vidx, vforce });
            continue;
        }
        let d = m.as_doubles().unwrap_or_default();
        if let Some(c) = terrain.contacts.last_mut() {
            let (rows, _) = d.as_chunks::<3>();
            c.vforce = rows.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect();
        } else if let Some(f) = TerrainForce::from_slice(&d) {
            terrain.forces.push(f);
        }
    }
    let mut terrain_node = TerrainNode::new(terrain, dims[0], dims[1]).ok_or(bad)?;
    terrain_node.path = path;
    Ok(RigReplay {
        mbs: mbs_node,
        terrain: terrain_node,
        tire: tire_node,
        steps,
    })
}

/// A participant that records its traffic, for comparison with a trace.
pub struct Recorder<P: Participant> {
    pub node: P,
    pub traffic: Vec<Traffic>,
    gathered: Option<i32>,
}

impl<P: Participant> Recorder<P> {
    pub fn new(node: P) -> Self {
        Self {
            node,
            traffic: Vec::new(),
            gathered: None,
        }
    }
}

impl<P: Participant> Participant for Recorder<P> {
    fn rank(&self) -> Rank {
        self.node.rank()
    }
    fn node_type(&self) -> super::NodeType {
        self.node.node_type()
    }
    fn initialize(&mut self) -> Result<(), CosimError> {
        self.node.initialize()
    }
    fn synchronize(&mut self, step: i32, time: f64) -> Result<(), CosimError> {
        self.node.synchronize(step, time)
    }
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        self.node.advance(step_size)
    }
    fn poll(&mut self) -> Option<super::Op> {
        let op = self.node.poll()?;
        match &op {
            super::Op::Send(m) => self.traffic.push(Traffic::Sent(m.clone())),
            super::Op::AllGather(v) => self.gathered = Some(*v),
            super::Op::Recv(_) => {}
        }
        Some(op)
    }
    fn deliver(&mut self, input: super::Input) -> Result<(), CosimError> {
        let item = match &input {
            super::Input::Message(m) => Traffic::Received(m.clone()),
            super::Input::Gathered(all) => {
                Traffic::Gathered(self.gathered.unwrap_or(-1), all.clone())
            }
        };
        self.node.deliver(input)?;
        self.traffic.push(item);
        Ok(())
    }
}

/// One node of a [RigReplay] with its recorded traffic, for a driver that
/// runs each rank on its own (a thread or a Web Worker).
pub enum RigReplayNode {
    Mbs(Recorder<WheeledMbsNode<TraceMbs>>),
    /// The MBS rank with the physics of `ChVehicleCosimRigNode` ([TestRig]).
    Rig(Recorder<WheeledMbsNode<TestRig>>),
    Terrain(Recorder<TerrainNode<TraceTerrain>>),
    /// The terrain rank with the physics of `ChVehicleCosimTerrainNodeRigid`.
    RigidTerrain(Recorder<TerrainNode<RigidTerrain>>),
    /// The terrain rank with the physics of `ChVehicleCosimTerrainNodeSCM`.
    ScmTerrain(Box<Recorder<TerrainNode<ScmTerrain>>>),
    /// The terrain rank with the physics of `ChVehicleCosimTerrainNodeGranularOMP`.
    GranularOmpTerrain(Box<Recorder<TerrainNode<GranularOmpTerrain>>>),
    /// The terrain rank with the physics of `ChVehicleCosimTerrainNodeGranularDEM`.
    GranularDemTerrain(Box<Recorder<TerrainNode<GranularDemTerrain>>>),
    Tire(Recorder<TireNode<ReplayTire>>),
    /// `ChVehicleCosimOtherNode` on an extra terrain rank.
    Other(Recorder<OtherNode>),
    /// The MBS rank of a tracked vehicle trace with the physics of
    /// `ChVehicleCosimTrackedVehicleNode` ([super::tracked_vehicle::TrackedReplay::nodes]).
    TrackedVehicle(Box<Recorder<TrackedMbsNode<TrackedVehicleNode<InitialTrackedVehicle>>>>),
}

impl RigReplay {
    /// The nodes in rank order: MBS, terrain, tire. Extra terrain ranks of a
    /// trace are [OtherNode]s ([RigReplayNode::other]).
    pub fn into_nodes(self) -> Vec<RigReplayNode> {
        vec![
            RigReplayNode::Mbs(Recorder::new(self.mbs)),
            RigReplayNode::Terrain(Recorder::new(self.terrain)),
            RigReplayNode::Tire(Recorder::new(self.tire)),
        ]
    }

    /// As [Self::into_nodes], with `rig` in place of the replayed MBS rank:
    /// same drawbar-pull rig and step size.
    pub fn into_nodes_with_rig(self, rig: TestRig) -> Option<Vec<RigReplayNode>> {
        let mut node = WheeledMbsNode::new(rig, self.mbs.step_size)?;
        node.dbp = self.mbs.dbp;
        Some(vec![
            RigReplayNode::Rig(Recorder::new(node)),
            RigReplayNode::Terrain(Recorder::new(self.terrain)),
            RigReplayNode::Tire(Recorder::new(self.tire)),
        ])
    }
}

/// Bounds on the differences between computed and recorded traffic: spindle
/// states (13 doubles) split into pose (position and quaternion) and
/// velocities, terrain forces (6 doubles) and every other double (chassis
/// positions and initialization data), absolute.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TraceTolerance {
    pub pose: f64,
    pub velocity: f64,
    pub force: f64,
    pub other: f64,
}

/// Largest differences of [TraceTolerance]'s four kinds between two
/// sequences of calls. `Err(k)` names the first call whose kind, peer, tag,
/// datatype, count or integer data differ, or the shorter length when one
/// sequence ends early.
pub fn traffic_error(got: &[Traffic], want: &[Traffic]) -> Result<[f64; 4], usize> {
    let mut worst = [0f64; 4];
    for (k, (g, w)) in got.iter().zip(want).enumerate() {
        let (g, w) = match (g, w) {
            (Traffic::Sent(g), Traffic::Sent(w)) | (Traffic::Received(g), Traffic::Received(w)) => {
                (g, w)
            }
            (Traffic::Gathered(a, x), Traffic::Gathered(b, y)) if a == b && x == y => continue,
            _ => return Err(k),
        };
        let same = g.source == w.source
            && g.dest == w.dest
            && g.tag == w.tag
            && g.datatype == w.datatype
            && g.count() == w.count();
        let (Some(x), Some(y)) = (g.as_doubles(), w.as_doubles()) else {
            if same && g == w {
                continue;
            }
            return Err(k);
        };
        if !same {
            return Err(k);
        }
        for (i, (a, b)) in x.iter().zip(&y).enumerate() {
            let slot = match (x.len(), i) {
                (13, 0..=6) => 0,
                (13, _) => 1,
                (6, _) => 2,
                _ => 3,
            };
            // Equal values, NaN included, differ by nothing; NaN against a
            // number differs without bound.
            let e = if a == b || (a.is_nan() && b.is_nan()) {
                0.
            } else if a.is_nan() || b.is_nan() {
                f64::INFINITY
            } else {
                (a - b).abs()
            };
            worst[slot] = worst[slot].max(e);
        }
    }
    if got.len() != want.len() {
        return Err(got.len().min(want.len()));
    }
    Ok(worst)
}

impl TraceTolerance {
    /// Whether the errors of [traffic_error] are within these bounds.
    pub fn admits(&self, e: &[f64; 4]) -> bool {
        e[0] <= self.pose && e[1] <= self.velocity && e[2] <= self.force && e[3] <= self.other
    }
}

impl RigReplayNode {
    /// The `ChVehicleCosimOtherNode` of rank 3 or above.
    pub fn other(rank: Rank) -> Option<Self> {
        (rank > super::tire_node_rank(0))
            .then(|| OtherNode::new(rank))
            .flatten()
            .map(|n| Self::Other(Recorder::new(n)))
    }

    fn inner(&self) -> &dyn Participant {
        match self {
            Self::Mbs(n) => n,
            Self::Rig(n) => n,
            Self::Terrain(n) => n,
            Self::RigidTerrain(n) => n,
            Self::ScmTerrain(n) => n.as_ref(),
            Self::GranularOmpTerrain(n) => n.as_ref(),
            Self::GranularDemTerrain(n) => n.as_ref(),
            Self::Tire(n) => n,
            Self::Other(n) => n,
            Self::TrackedVehicle(n) => n.as_ref(),
        }
    }

    fn inner_mut(&mut self) -> &mut dyn Participant {
        match self {
            Self::Mbs(n) => n,
            Self::Rig(n) => n,
            Self::Terrain(n) => n,
            Self::RigidTerrain(n) => n,
            Self::ScmTerrain(n) => n.as_mut(),
            Self::GranularOmpTerrain(n) => n.as_mut(),
            Self::GranularDemTerrain(n) => n.as_mut(),
            Self::Tire(n) => n,
            Self::Other(n) => n,
            Self::TrackedVehicle(n) => n.as_mut(),
        }
    }

    pub fn traffic(&self) -> &[Traffic] {
        match self {
            Self::Mbs(n) => &n.traffic,
            Self::Rig(n) => &n.traffic,
            Self::Terrain(n) => &n.traffic,
            Self::RigidTerrain(n) => &n.traffic,
            Self::ScmTerrain(n) => &n.traffic,
            Self::GranularOmpTerrain(n) => &n.traffic,
            Self::GranularDemTerrain(n) => &n.traffic,
            Self::Tire(n) => &n.traffic,
            Self::Other(n) => &n.traffic,
            Self::TrackedVehicle(n) => &n.traffic,
        }
    }
}

impl Participant for RigReplayNode {
    fn rank(&self) -> Rank {
        self.inner().rank()
    }
    fn node_type(&self) -> super::NodeType {
        self.inner().node_type()
    }
    fn initialize(&mut self) -> Result<(), CosimError> {
        self.inner_mut().initialize()
    }
    fn synchronize(&mut self, step: i32, time: f64) -> Result<(), CosimError> {
        self.inner_mut().synchronize(step, time)
    }
    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        self.inner_mut().advance(step_size)
    }
    fn poll(&mut self) -> Option<super::Op> {
        self.inner_mut().poll()
    }
    fn deliver(&mut self, input: super::Input) -> Result<(), CosimError> {
        self.inner_mut().deliver(input)
    }
}

/// Most steps of one [OpenLoopReplay::advance] call: 2^20.
pub const MAX_REPLAY_STEPS: i32 = 1 << 20;

/// One rank run open loop against its recorded traffic: every receive and
/// all-gather of the node is answered with the next recorded one, so that
/// the node's physics stays apart from the other ranks. A trace may keep only
/// the sends of every `send_every`-th step (the tag of a synchronization
/// message is its step number); [Self::error] compares the node's traffic
/// thinned the same way.
pub struct OpenLoopReplay<P: Participant> {
    pub node: Recorder<P>,
    want: Vec<Traffic>,
    next: usize,
    send_every: i32,
    /// Steps taken.
    pub steps: i32,
    initialized: bool,
}

impl<P: Participant> OpenLoopReplay<P> {
    /// `want` is the recorded traffic of the node's rank; `send_every` at
    /// least 1.
    pub fn new(node: P, want: Vec<Traffic>, send_every: i32) -> Option<Self> {
        (send_every >= 1).then(|| Self {
            node: Recorder::new(node),
            want,
            next: 0,
            send_every,
            steps: 0,
            initialized: false,
        })
    }

    /// Poll the node until it is idle, answering its receives from the trace.
    fn pump(&mut self) -> Result<(), CosimError> {
        let missing = CosimError::Invalid("the trace has no recorded answer");
        while let Some(op) = self.node.poll() {
            let input = match op {
                super::Op::Send(_) => continue,
                super::Op::Recv(_) => loop {
                    match self.want.get(self.next) {
                        Some(Traffic::Received(m)) => break super::Input::Message(m.clone()),
                        Some(_) => self.next += 1,
                        None => return Err(missing),
                    }
                },
                super::Op::AllGather(_) => loop {
                    match self.want.get(self.next) {
                        Some(Traffic::Gathered(_, all)) => {
                            break super::Input::Gathered(all.clone())
                        }
                        Some(_) => self.next += 1,
                        None => return Err(missing),
                    }
                },
            };
            self.next += 1;
            self.node.deliver(input)?;
        }
        Ok(())
    }

    /// `Initialize` and its exchange, once.
    pub fn initialize(&mut self) -> Result<(), CosimError> {
        if self.initialized {
            return Err(CosimError::Phase("already initialized"));
        }
        self.node.initialize()?;
        self.initialized = true;
        self.pump()
    }

    /// `count` more steps of `step_size` s: `Synchronize(step, step *
    /// step_size)`, its exchange, then `Advance(step_size)`. At most
    /// [MAX_REPLAY_STEPS] per call.
    pub fn advance(&mut self, count: i32, step_size: f64) -> Result<(), CosimError> {
        if !self.initialized {
            return Err(CosimError::Phase("advance before initialize"));
        }
        if !(0..=MAX_REPLAY_STEPS).contains(&count) || !(step_size.is_finite() && step_size > 0.) {
            return Err(CosimError::Invalid("step count or size"));
        }
        for _ in 0..count {
            let step = self.steps;
            self.node.synchronize(step, f64::from(step) * step_size)?;
            self.pump()?;
            self.node.advance(step_size)?;
            self.steps += 1;
        }
        Ok(())
    }

    /// The node's traffic without the sends that the trace leaves out.
    pub fn thinned(&self) -> Vec<Traffic> {
        self.node
            .traffic
            .iter()
            .filter(|t| !matches!(t, Traffic::Sent(m) if m.tag % self.send_every != 0))
            .cloned()
            .collect()
    }

    /// [traffic_error] of the thinned traffic against as many recorded calls.
    pub fn error(&self) -> Result<[f64; 4], usize> {
        let got = self.thinned();
        if got.len() > self.want.len() {
            return Err(self.want.len());
        }
        traffic_error(&got, &self.want[..got.len()])
    }
}
