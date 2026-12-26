//! The SynMessage family of SynChrono. Every message class of
//! `chrono_synchrono/flatbuffer/message` is one [Payload] variant:
//! SynWheeledVehicleStateMessage and SynWheeledVehicleDescriptionMessage,
//! SynTrackedVehicleStateMessage and SynTrackedVehicleDescriptionMessage,
//! SynCopterStateMessage and SynCopterDescriptionMessage,
//! SynEnvironmentMessage, SynSCMMessage, SynSPATMessage, SynMAPMessage
//! (with SynApproachMessage inside it) and SynSimulationMessage.
//! [encode_buffer] is SynFlatBuffersManager::AddMessage and ::Finish with a
//! size prefix, and [decode_buffer] is ::ProcessBuffer with
//! SynMessageFactory::GenerateMessage. Time is in seconds and lengths are in
//! metres. A [Pose] holds the raw SynPose wire fields.
//!
//! Differences from the C++ classes, which dereference every field and
//! crash on a buffer that lacks one:
//! - An absent vector or string decodes as empty.
//! - A truncated or inconsistent buffer is an error.
//! - Decoding a [Payload::TrackedState] reads `time`. SynTrackedVehicleStateMessage
//!   never reads it, and its `SetState` assigns `time = time`.

use super::fb::{Builder, Offset, Table};
use super::schema::verify_within;
use crate::{
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

pub const MAX_BYTES: usize = 2 * 1024 * 1024;
const MAX_ITEMS: usize = 1 << 17;

// SynFlatBuffers::Type
const AGENT_STATE: u8 = 1;
const AGENT_DESCRIPTION: u8 = 2;
const SPAT_STATE: u8 = 3;
const MAP_STATE: u8 = 4;
const TERRAIN_STATE: u8 = 5;
const APPROACH_STATE: u8 = 6;
const SIMULATION_STATE: u8 = 7;
// SynFlatBuffers::Agent::Type
const WHEELED_STATE: u8 = 1;
const WHEELED_DESCRIPTION: u8 = 2;
const TRACKED_STATE: u8 = 3;
const TRACKED_DESCRIPTION: u8 = 4;
const ENVIRONMENT_STATE: u8 = 5;
const ENVIRONMENT_DESCRIPTION: u8 = 6;
const COPTER_STATE: u8 = 7;
const COPTER_DESCRIPTION: u8 = 8;
// SynFlatBuffers::Terrain::Type
const SCM_STATE: u8 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MessageError {
    /// The buffer is not a valid SynFlatBuffers buffer.
    Malformed,
    /// A valid buffer with a message type that SynMessageFactory does not
    /// accept (a top-level Approach state only with `compiled_quirks`).
    Unsupported,
}

/// SynChrono AgentKey. The default key (-1, -1) means "everyone" for a
/// destination and "no agent" for a source.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AgentKey {
    pub node: i32,
    pub agent: i32,
}

impl Default for AgentKey {
    fn default() -> Self {
        Self::new(-1, -1)
    }
}

impl AgentKey {
    pub const fn new(node: i32, agent: i32) -> Self {
        Self { node, agent }
    }

    /// AgentKey::GetUniqueID, the Szudzik pairing of the two ids. The C++
    /// overflows silently for large ids. This returns `None` instead.
    pub fn unique_id(&self) -> Option<i32> {
        i32::try_from(self.pairing()).ok()
    }

    /// The pairing of `unique_id` without the 32-bit limit. The C++ maps of
    /// agents are ordered by the unique id.
    pub(crate) fn pairing(&self) -> i64 {
        let (n, a) = (i64::from(self.node), i64::from(self.agent));
        if n >= a {
            n * n + n + a
        } else {
            a * a + n
        }
    }

    /// AgentKey::GetKeyString.
    pub fn key_string(&self) -> String {
        format!("{}.{}", self.node, self.agent)
    }

    /// AgentKey::operator==: the unique ids are equal. Negative ids can
    /// share one, so (-1, -1) equals (0, -1) here while the derived `==`
    /// compares both ids. Uses the pairing without the 32-bit limit.
    pub fn same_unique_id(&self, other: &AgentKey) -> bool {
        self.pairing() == other.pairing()
    }

    /// AgentKey::operator<: the order of the unique ids, that of the C++
    /// maps of agents, so (2, 0) comes before (1, 3). The derived `Ord`
    /// orders by node, then agent.
    pub fn cmp_unique_id(&self, other: &AgentKey) -> std::cmp::Ordering {
        self.pairing().cmp(&other.pairing())
    }

    /// AgentKey::operator() (the hash): the unique id converted to size_t,
    /// so -1 gives 2^64 - 1. `None` where the unique id passes the 32-bit
    /// limit.
    pub fn unique_hash(&self) -> Option<u64> {
        self.unique_id().map(|id| i64::from(id) as u64)
    }

    /// AgentKey::GetFlatbuffersKey: the eight bytes of the
    /// SynFlatBuffers::AgentKey struct, node id then agent id, little-endian.
    /// The C++ call allocates a struct that nothing frees.
    pub fn flatbuffers_key(&self) -> [u8; 8] {
        self.bytes()
    }

    fn bytes(&self) -> [u8; 8] {
        let mut out = [0; 8];
        out[..4].copy_from_slice(&self.node.to_le_bytes());
        out[4..].copy_from_slice(&self.agent.to_le_bytes());
        out
    }
}

/// SynPose: position, quaternion (e0..e3) and their first and second time
/// derivatives, as ChFrameMoving stores them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub pos: [f64; 3],
    pub rot: [f64; 4],
    pub pos_dt: [f64; 3],
    pub rot_dt: [f64; 4],
    pub pos_dt2: [f64; 3],
    pub rot_dt2: [f64; 4],
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            pos: [0.; 3],
            rot: [1., 0., 0., 0.],
            pos_dt: [0.; 3],
            rot_dt: [0.; 4],
            pos_dt2: [0.; 3],
            rot_dt2: [0.; 4],
        }
    }
}

impl Pose {
    /// SynPose(ChVector3d, ChQuaternion): a position in metres and a
    /// quaternion (e0..e3, not normalized, as ChFrameMoving keeps it) with
    /// zero derivatives.
    pub fn new(pos: [f64; 3], rot: [f64; 4]) -> Self {
        Self {
            pos,
            rot,
            ..Self::default()
        }
    }

    /// SynPose(ChFrameMoving): the quaternion derivatives come from the
    /// angular velocity and acceleration of the frame.
    pub fn from_moving(frame: &MovingFrame) -> Option<Self> {
        if !frame.is_finite() {
            return None;
        }
        let rate = frame.quaternion_rate()?;
        let (q, d, d2) = (rate.rotation(), rate.dt(), rate.dt2());
        let v = |v: Vec3| [v.x, v.y, v.z];
        let w = |q: Quat| [q.w, q.x, q.y, q.z];
        Some(Self {
            pos: v(frame.frame.position),
            rot: w(q),
            pos_dt: v(frame.velocity),
            rot_dt: w(d),
            pos_dt2: v(frame.acceleration),
            rot_dt2: w(d2),
        })
    }

    /// The inverse of [Self::from_moving]. `None` when the quaternion
    /// derivatives do not describe a rotation of a unit quaternion.
    pub fn to_moving(&self) -> Option<MovingFrame> {
        let finite = |a: &[f64]| a.iter().all(|v| v.is_finite());
        if !(finite(&self.pos)
            && finite(&self.rot)
            && finite(&self.pos_dt)
            && finite(&self.rot_dt)
            && finite(&self.pos_dt2)
            && finite(&self.rot_dt2))
        {
            return None;
        }
        let q = |a: [f64; 4]| Quat::new(a[0], a[1], a[2], a[3]);
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let rotation = q(self.rot);
        let rate = QuaternionRate::from_derivatives(rotation, q(self.rot_dt), q(self.rot_dt2))?;
        let (angular_velocity, angular_acceleration) = rate.parent();
        let frame = MovingFrame {
            frame: Frame {
                position: v(self.pos),
                rotation,
            },
            velocity: v(self.pos_dt),
            acceleration: v(self.pos_dt2),
            angular_velocity,
            angular_acceleration,
        };
        frame.quaternion_rate()?;
        Some(frame)
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct WheeledState {
    pub time: f64,
    pub chassis: Pose,
    pub wheels: Vec<Pose>,
}

/// A wheel that SynWheeledVehicleAgent::Update reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelMotion {
    /// The reference frame of the spindle body with its motion, in parent
    /// axes.
    pub spindle: MovingFrame,
    /// The wheel centre along the Y axis of the spindle, in metres.
    pub offset: f64,
}

impl WheeledState {
    /// SynWheeledVehicleAgent::Update: the state of a vehicle from the
    /// reference frame of its chassis and its wheels, axle by axle. A wheel
    /// pose is ChWheel::GetState (the wheel centre, turned as the spindle);
    /// its derivatives are those of the spindle frame, so they leave out the
    /// motion of the centre about the spindle origin. `None` for a number that
    /// is not finite or a rotation that is not a unit quaternion.
    pub fn from_vehicle(time: f64, chassis: &MovingFrame, wheels: &[WheelMotion]) -> Option<Self> {
        time.is_finite().then_some(())?;
        let wheel = |w: &WheelMotion| {
            let frame = w.spindle.frame;
            let centre = frame.position + frame.rotation.rotate(Vec3::new(0., w.offset, 0.));
            let mut pose = Pose::from_moving(&w.spindle)?;
            pose.pos = [centre.x, centre.y, centre.z];
            (pose.pos.iter().all(|x| x.is_finite())).then_some(pose)
        };
        Some(Self {
            time,
            chassis: Pose::from_moving(chassis)?,
            wheels: wheels.iter().map(wheel).collect::<Option<_>>()?,
        })
    }
}

/// SynWheeledVehicleDescriptionMessage. A non-empty `json` replaces the
/// visualization files on the wire.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct WheeledDescription {
    pub json: String,
    pub chassis_vis_file: String,
    pub wheel_vis_file: String,
    pub tire_vis_file: String,
    pub num_wheels: i32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrackedState {
    pub time: f64,
    pub chassis: Pose,
    pub track_shoes: Vec<Pose>,
    pub sprockets: Vec<Pose>,
    pub idlers: Vec<Pose>,
    pub road_wheels: Vec<Pose>,
}

/// SynTrackedVehicleDescriptionMessage. A non-empty `json` replaces the
/// visualization files and counts on the wire.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrackedDescription {
    pub json: String,
    pub chassis_vis_file: String,
    pub track_shoe_vis_file: String,
    pub left_sprocket_vis_file: String,
    pub right_sprocket_vis_file: String,
    pub left_idler_vis_file: String,
    pub right_idler_vis_file: String,
    pub left_road_wheel_vis_file: String,
    pub right_road_wheel_vis_file: String,
    pub num_track_shoes: i32,
    pub num_sprockets: i32,
    pub num_idlers: i32,
    pub num_road_wheels: i32,
}

/// The Zombie object of a vehicle JSON text whose Type is "Vehicle" and
/// whose Template is `template`, with its Name, as
/// SetZombieVisualizationFilesFromJSON asserts.
fn zombie_object(text: &str, template: &str) -> Option<crate::json::Value> {
    let d = crate::json::Value::parse(text)?;
    d.get("Name")?.as_str()?;
    (d.get("Type")?.as_str()? == "Vehicle" && d.get("Template")?.as_str()? == template)
        .then_some(())?;
    d.get("Zombie").cloned()
}

fn zombie_text(z: &crate::json::Value, key: &str) -> Option<String> {
    z.get(key)?.as_str().map(str::to_owned)
}

fn zombie_count(z: &crate::json::Value, key: &str) -> Option<i32> {
    i32::try_from(z.get(key)?.as_i64()?).ok()
}

impl WheeledDescription {
    /// SetZombieVisualizationFilesFromJSON: the visualization files and the
    /// wheel count of the Zombie object of a wheeled vehicle JSON text. False
    /// and no change for a text that is not such a file, or a missing or
    /// mistyped member (C++ asserts, so a release build reads garbage). The
    /// `json` field is kept.
    pub fn set_zombie_visualization_files_from_json(&mut self, text: &str) -> bool {
        let read = || {
            let z = zombie_object(text, "WheeledVehicle")?;
            Some(Self {
                json: self.json.clone(),
                chassis_vis_file: zombie_text(&z, "Chassis Visualization File")?,
                wheel_vis_file: zombie_text(&z, "Wheel Visualization File")?,
                tire_vis_file: zombie_text(&z, "Tire Visualization File")?,
                num_wheels: zombie_count(&z, "Number of Wheels")?,
            })
        };
        read().map(|d| *self = d).is_some()
    }
}

impl TrackedDescription {
    /// SetZombieVisualizationFilesFromJSON: the visualization files and the
    /// counts of the Zombie object of a tracked vehicle JSON text. False and
    /// no change as for [WheeledDescription].
    pub fn set_zombie_visualization_files_from_json(&mut self, text: &str) -> bool {
        let read = || {
            let z = zombie_object(text, "TrackedVehicle")?;
            let file = |key| zombie_text(&z, key);
            Some(Self {
                json: self.json.clone(),
                chassis_vis_file: file("Chassis Visualization File")?,
                track_shoe_vis_file: file("Track Shoe Visualization File")?,
                left_sprocket_vis_file: file("Left Sprocket Visualization File")?,
                right_sprocket_vis_file: file("Right Sprocket Visualization File")?,
                left_idler_vis_file: file("Left Idler Visualization File")?,
                right_idler_vis_file: file("Right Idler Visualization File")?,
                left_road_wheel_vis_file: file("Left Road Wheel Visualization File")?,
                right_road_wheel_vis_file: file("Right Road Wheel Visualization File")?,
                num_track_shoes: zombie_count(&z, "Number of Track Shoes")?,
                num_sprockets: zombie_count(&z, "Number of Sprockets")?,
                num_idlers: zombie_count(&z, "Number of Idlers")?,
                num_road_wheels: zombie_count(&z, "Number of Road Wheels")?,
            })
        };
        read().map(|d| *self = d).is_some()
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct CopterState {
    pub time: f64,
    pub chassis: Pose,
    pub propellers: Vec<Pose>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct CopterDescription {
    pub chassis_vis_file: String,
    pub propeller_vis_file: String,
    pub num_props: i32,
}

/// SCMTerrain::NodeLevel: a node of the integer grid and its level in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct NodeLevel {
    pub x: i32,
    pub y: i32,
    pub level: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ScmState {
    pub time: f64,
    pub nodes: Vec<NodeLevel>,
}

pub const GREEN: i8 = 0;
pub const YELLOW: i8 = 1;
pub const RED: i8 = 2;

/// IntersectionLane of SynSPATMessage. `color` is GREEN, YELLOW or RED.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SpatLane {
    pub intersection: i32,
    pub approach: i32,
    pub lane: i32,
    pub color: i8,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SpatState {
    pub time: f64,
    pub lanes: Vec<SpatLane>,
}

impl SpatState {
    /// SynSPATMessage::SetColor: change every matching lane, or append one.
    pub fn set_color(&mut self, intersection: i32, approach: i32, lane: i32, color: i8) {
        let mut found = false;
        for l in &mut self.lanes {
            if (l.intersection, l.approach, l.lane) == (intersection, approach, lane) {
                found = true;
                l.color = color;
            }
        }
        if !found {
            self.lanes.push(SpatLane {
                intersection,
                approach,
                lane,
                color,
            });
        }
    }
}

/// ApproachLane: a lane width in metres and its control points in metres.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ApproachLane {
    pub width: f64,
    pub control_points: Vec<[f64; 3]>,
}

/// SynApproachMessage: inside a [MapState], or alone as [Payload::Approach].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ApproachState {
    pub time: f64,
    pub lanes: Vec<ApproachLane>,
}

/// SynMAPMessage: intersections, each a list of approaches.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MapState {
    pub time: f64,
    pub intersections: Vec<Vec<ApproachState>>,
}

impl MapState {
    /// SynMAPMessage::AddLane. Blank intersections and approaches are added
    /// up to the requested indices. Returns the index of the new lane.
    pub fn add_lane(
        &mut self,
        intersection: usize,
        approach: usize,
        lane: ApproachLane,
    ) -> Option<usize> {
        if intersection >= MAX_ITEMS || approach >= MAX_ITEMS {
            return None;
        }
        if self.intersections.len() <= intersection {
            self.intersections.resize_with(intersection + 1, Vec::new);
        }
        let approaches = &mut self.intersections[intersection];
        if approaches.len() <= approach {
            approaches.resize_with(approach + 1, ApproachState::default);
        }
        let lanes = &mut approaches[approach].lanes;
        lanes.push(lane);
        Some(lanes.len() - 1)
    }
}

/// A MAP or SPAT message that is carried inside an environment message
/// together with its own keys.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Nested<T> {
    pub source: AgentKey,
    pub destination: AgentKey,
    pub state: T,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EnvironmentState {
    pub map: Nested<MapState>,
    pub spat: Nested<SpatState>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Payload {
    WheeledState(WheeledState),
    WheeledDescription(WheeledDescription),
    TrackedState(TrackedState),
    TrackedDescription(TrackedDescription),
    CopterState(CopterState),
    CopterDescription(CopterDescription),
    Environment(EnvironmentState),
    /// The factory accepts it and the C++ class then ignores it.
    EnvironmentDescription,
    Scm(ScmState),
    Spat(SpatState),
    Map(MapState),
    /// SynApproachMessage sent alone (Type_Approach_State).
    Approach(ApproachState),
    /// SynSimulationMessage: `quit` is `m_quit_sim`.
    Simulation {
        quit: bool,
    },
}

impl Payload {
    /// SynMessage::GetMessageType of a decoded message: the SynFlatBuffers::Type
    /// of its Message table, which SynMessageFactory sets (Agent_State 1,
    /// Agent_Description 2, SPAT_State 3, MAP_State 4, Terrain_State 5,
    /// Approach_State 6, Simulation_State 7). A C++ message built locally
    /// reports Type_NONE (0) until it is decoded; the Rust type always follows
    /// the payload.
    pub fn message_type(&self) -> u8 {
        match self {
            Payload::WheeledState(_)
            | Payload::TrackedState(_)
            | Payload::CopterState(_)
            | Payload::Environment(_) => AGENT_STATE,
            Payload::WheeledDescription(_)
            | Payload::TrackedDescription(_)
            | Payload::CopterDescription(_)
            | Payload::EnvironmentDescription => AGENT_DESCRIPTION,
            Payload::Spat(_) => SPAT_STATE,
            Payload::Map(_) => MAP_STATE,
            Payload::Scm(_) => TERRAIN_STATE,
            Payload::Approach(_) => APPROACH_STATE,
            Payload::Simulation { .. } => SIMULATION_STATE,
        }
    }
}

impl Payload {
    /// SynFlatBuffers::Agent::TypeTraits: the type of the payload in the union
    /// of an Agent State or Description, 0 (NONE) for a class outside it.
    pub fn agent_type(&self) -> u8 {
        match self {
            Payload::WheeledState(_) => WHEELED_STATE,
            Payload::WheeledDescription(_) => WHEELED_DESCRIPTION,
            Payload::TrackedState(_) => TRACKED_STATE,
            Payload::TrackedDescription(_) => TRACKED_DESCRIPTION,
            Payload::Environment(_) => ENVIRONMENT_STATE,
            Payload::EnvironmentDescription => ENVIRONMENT_DESCRIPTION,
            Payload::CopterState(_) => COPTER_STATE,
            Payload::CopterDescription(_) => COPTER_DESCRIPTION,
            _ => 0,
        }
    }

    /// SynFlatBuffers::Terrain::TypeTraits: 1 (SCM_State) for the SCM state, 0
    /// (NONE) for a class outside the union of a Terrain State.
    pub fn terrain_type(&self) -> u8 {
        match self {
            Payload::Scm(_) => SCM_STATE,
            _ => 0,
        }
    }
}

/// A `SynMessage` with its type field, which the C++ sets apart from the class of the message.
#[derive(Clone, Debug, PartialEq)]
pub struct TypedMessage {
    pub envelope: Envelope,
    message_type: u8,
}

impl TypedMessage {
    /// A message built locally: its type is NONE (0).
    pub fn new(envelope: Envelope) -> Self {
        Self {
            envelope,
            message_type: 0,
        }
    }

    /// A message from `SynMessageFactory`: the type of its payload.
    pub fn decoded(envelope: Envelope) -> Self {
        Self {
            message_type: envelope.payload.message_type(),
            envelope,
        }
    }

    /// `GetMessageType`.
    pub fn message_type(&self) -> u8 {
        self.message_type
    }

    /// `SetMessageType`. False, with the type unchanged, for a value that is not in `SynFlatBuffers::Type` (0 to 7).
    pub fn set_message_type(&mut self, message_type: u8) -> bool {
        let valid = message_type <= SIMULATION_STATE;
        if valid {
            self.message_type = message_type;
        }
        valid
    }

    /// The check of `SynChronoManager::ProcessReceivedMessages`: a message of the type Simulation_State gives its quit
    /// flag; other messages go to the agents. None also for another class with that type, where the C++ reads a null
    /// pointer (SynChronoManager.cpp:281).
    pub fn quit(&self) -> Option<bool> {
        match self.envelope.payload {
            Payload::Simulation { quit } if self.message_type == SIMULATION_STATE => Some(quit),
            _ => None,
        }
    }
}

/// SynMessageMap: messages by source node, then source agent.
pub type MessageMap = std::collections::BTreeMap<i32, std::collections::BTreeMap<i32, Envelope>>;

/// A [MessageMap] of a list: a later message of a source replaces an earlier one.
pub fn message_map(list: &[Envelope]) -> MessageMap {
    let mut map = MessageMap::new();
    for e in list {
        map.entry(e.source.node)
            .or_default()
            .insert(e.source.agent, e.clone());
    }
    map
}

/// One SynFlatBuffers::Message: a payload, the sender and the destination.
#[derive(Clone, Debug, PartialEq)]
pub struct Envelope {
    pub source: AgentKey,
    pub destination: AgentKey,
    pub payload: Payload,
}

// ---------------------------------------------------------------- encoding

fn vector3(b: &mut Builder, v: [f64; 3]) -> Offset {
    let start = b.start_table();
    b.add_f64(8, v[2], 0.);
    b.add_f64(6, v[1], 0.);
    b.add_f64(4, v[0], 0.);
    b.end_table(start)
}

fn quaternion(b: &mut Builder, q: [f64; 4]) -> Offset {
    let start = b.start_table();
    for (slot, value) in [(10, q[3]), (8, q[2]), (6, q[1]), (4, q[0])] {
        b.add_f64(slot, value, 0.);
    }
    b.end_table(start)
}

// SynPose::ToFlatBuffers
fn pose(b: &mut Builder, p: &Pose) -> Offset {
    let pos = vector3(b, p.pos);
    let rot = quaternion(b, p.rot);
    let pos_dt = vector3(b, p.pos_dt);
    let rot_dt = quaternion(b, p.rot_dt);
    let pos_dt2 = vector3(b, p.pos_dt2);
    let rot_dt2 = quaternion(b, p.rot_dt2);
    let start = b.start_table();
    for (slot, value) in [
        (14, rot_dt2),
        (12, pos_dt2),
        (10, rot_dt),
        (8, pos_dt),
        (6, rot),
        (4, pos),
    ] {
        b.add_offset(slot, value);
    }
    b.end_table(start)
}

fn poses(b: &mut Builder, list: &[Pose]) -> Vec<Offset> {
    list.iter().map(|p| pose(b, p)).collect()
}

fn agent_state(b: &mut Builder, tag: u8, body: Offset) -> Offset {
    let start = b.start_table();
    b.add_offset(6, body);
    b.add_u8(4, tag, 0);
    b.end_table(start)
}

fn agent_description(b: &mut Builder, tag: u8, body: Offset, json: Offset) -> Offset {
    let start = b.start_table();
    b.add_offset(8, json);
    b.add_offset(6, body);
    b.add_u8(4, tag, 0);
    b.end_table(start)
}

fn message(
    b: &mut Builder,
    tag: u8,
    body: Offset,
    source: AgentKey,
    destination: AgentKey,
) -> Offset {
    let start = b.start_table();
    b.add_struct(10, 4, &destination.bytes());
    b.add_struct(8, 4, &source.bytes());
    b.add_offset(6, body);
    b.add_u8(4, tag, 0);
    b.end_table(start)
}

fn strings(b: &mut Builder, list: &[&str]) -> Vec<Offset> {
    list.iter().map(|s| b.create_string(s)).collect()
}

fn spat_state(b: &mut Builder, s: &SpatState) -> Offset {
    let lanes: Vec<_> = s
        .lanes
        .iter()
        .map(|l| {
            let start = b.start_table();
            b.add_i32(8, l.lane, 0);
            b.add_i32(6, l.approach, 0);
            b.add_i32(4, l.intersection, 0);
            b.add_u8(10, l.color as u8, 0);
            b.end_table(start)
        })
        .collect();
    let lanes = b.create_vector_of_offsets(&lanes);
    let start = b.start_table();
    b.add_f64(4, s.time, 0.);
    b.add_offset(6, lanes);
    b.end_table(start)
}

fn approach_state(b: &mut Builder, a: &ApproachState) -> Offset {
    let mut lanes = Vec::with_capacity(a.lanes.len());
    for lane in &a.lanes {
        let points: Vec<_> = lane.control_points.iter().map(|&p| vector3(b, p)).collect();
        let points = b.create_vector_of_offsets(&points);
        let start = b.start_table();
        b.add_f64(4, lane.width, 0.);
        b.add_offset(6, points);
        lanes.push(b.end_table(start));
    }
    let lanes = b.create_vector_of_offsets(&lanes);
    let start = b.start_table();
    b.add_f64(4, a.time, 0.);
    b.add_offset(6, lanes);
    b.end_table(start)
}

fn map_state(b: &mut Builder, m: &MapState) -> Offset {
    let mut intersections = Vec::with_capacity(m.intersections.len());
    for approaches in &m.intersections {
        let list: Vec<_> = approaches.iter().map(|a| approach_state(b, a)).collect();
        let list = b.create_vector_of_offsets(&list);
        let start = b.start_table();
        b.add_offset(4, list);
        intersections.push(b.end_table(start));
    }
    let intersections = b.create_vector_of_offsets(&intersections);
    let start = b.start_table();
    b.add_f64(4, m.time, 0.);
    b.add_offset(6, intersections);
    b.end_table(start)
}

fn vehicle_state(b: &mut Builder, time: f64, chassis: Offset, lists: &[(u16, Offset)]) -> Offset {
    let start = b.start_table();
    b.add_f64(4, time, 0.);
    for &(slot, list) in lists {
        b.add_offset(slot, list);
    }
    b.add_offset(6, chassis);
    b.end_table(start)
}

fn encode_payload(b: &mut Builder, e: &Envelope) -> Option<Offset> {
    let (source, destination) = (e.source, e.destination);
    let agent = |b: &mut Builder, tag, body| {
        let state = agent_state(b, tag, body);
        message(b, AGENT_STATE, state, source, destination)
    };
    Some(match &e.payload {
        Payload::WheeledState(s) => {
            let chassis = pose(b, &s.chassis);
            let wheels = poses(b, &s.wheels);
            let wheels = b.create_vector_of_offsets(&wheels);
            let state = vehicle_state(b, s.time, chassis, &[(8, wheels)]);
            agent(b, WHEELED_STATE, state)
        }
        Payload::TrackedState(s) => {
            let chassis = pose(b, &s.chassis);
            let shoes = poses(b, &s.track_shoes);
            let sprockets = poses(b, &s.sprockets);
            let idlers = poses(b, &s.idlers);
            let wheels = poses(b, &s.road_wheels);
            let shoes = b.create_vector_of_offsets(&shoes);
            let sprockets = b.create_vector_of_offsets(&sprockets);
            let idlers = b.create_vector_of_offsets(&idlers);
            let wheels = b.create_vector_of_offsets(&wheels);
            let lists = [(14, wheels), (12, idlers), (10, sprockets), (8, shoes)];
            let state = vehicle_state(b, s.time, chassis, &lists);
            agent(b, TRACKED_STATE, state)
        }
        Payload::CopterState(s) => {
            let chassis = pose(b, &s.chassis);
            let props = poses(b, &s.propellers);
            let props = b.create_vector_of_offsets(&props);
            let state = vehicle_state(b, s.time, chassis, &[(8, props)]);
            agent(b, COPTER_STATE, state)
        }
        Payload::WheeledDescription(d) => {
            let json = b.create_string(&d.json);
            let body = if d.json.is_empty() {
                let s = strings(
                    b,
                    &[&d.chassis_vis_file, &d.wheel_vis_file, &d.tire_vis_file],
                );
                let start = b.start_table();
                b.add_i32(10, d.num_wheels, 0);
                b.add_offset(8, s[2]);
                b.add_offset(6, s[1]);
                b.add_offset(4, s[0]);
                b.end_table(start)
            } else {
                Offset::NULL
            };
            let description = agent_description(b, WHEELED_DESCRIPTION, body, json);
            message(b, AGENT_DESCRIPTION, description, source, destination)
        }
        Payload::TrackedDescription(d) => {
            let json = b.create_string(&d.json);
            let body = if d.json.is_empty() {
                let s = strings(
                    b,
                    &[
                        &d.chassis_vis_file,
                        &d.track_shoe_vis_file,
                        &d.left_sprocket_vis_file,
                        &d.right_sprocket_vis_file,
                        &d.left_idler_vis_file,
                        &d.right_idler_vis_file,
                        &d.left_road_wheel_vis_file,
                        &d.right_road_wheel_vis_file,
                    ],
                );
                let start = b.start_table();
                b.add_i32(26, d.num_road_wheels, 0);
                b.add_i32(24, d.num_idlers, 0);
                b.add_i32(22, d.num_sprockets, 0);
                b.add_i32(20, d.num_track_shoes, 0);
                for (i, off) in s.iter().enumerate().rev() {
                    b.add_offset(4 + 2 * i as u16, *off);
                }
                b.end_table(start)
            } else {
                Offset::NULL
            };
            let description = agent_description(b, TRACKED_DESCRIPTION, body, json);
            message(b, AGENT_DESCRIPTION, description, source, destination)
        }
        Payload::CopterDescription(d) => {
            let s = strings(b, &[&d.chassis_vis_file, &d.propeller_vis_file]);
            let start = b.start_table();
            b.add_i32(8, d.num_props, 0);
            b.add_offset(6, s[1]);
            b.add_offset(4, s[0]);
            let body = b.end_table(start);
            let description = agent_description(b, COPTER_DESCRIPTION, body, Offset::NULL);
            message(b, AGENT_DESCRIPTION, description, source, destination)
        }
        Payload::EnvironmentDescription => {
            let start = b.start_table();
            let body = b.end_table(start);
            let description = agent_description(b, ENVIRONMENT_DESCRIPTION, body, Offset::NULL);
            message(b, AGENT_DESCRIPTION, description, source, destination)
        }
        Payload::Environment(s) => {
            let map = map_state(b, &s.map.state);
            let map = message(b, MAP_STATE, map, s.map.source, s.map.destination);
            let spat = spat_state(b, &s.spat.state);
            let spat = message(b, SPAT_STATE, spat, s.spat.source, s.spat.destination);
            let start = b.start_table();
            b.add_offset(6, spat);
            b.add_offset(4, map);
            let state = b.end_table(start);
            agent(b, ENVIRONMENT_STATE, state)
        }
        Payload::Scm(s) => {
            if s.nodes.len() > MAX_ITEMS {
                return None;
            }
            let mut raw = Vec::with_capacity(16 * s.nodes.len());
            for n in &s.nodes {
                raw.extend(n.x.to_le_bytes());
                raw.extend(n.y.to_le_bytes());
                raw.extend(n.level.to_le_bytes());
            }
            let nodes = b.create_vector_of_structs(8, s.nodes.len(), &raw);
            let start = b.start_table();
            b.add_f64(4, s.time, 0.);
            b.add_offset(6, nodes);
            let scm = b.end_table(start);
            let start = b.start_table();
            b.add_offset(6, scm);
            b.add_u8(4, SCM_STATE, 0);
            let terrain = b.end_table(start);
            message(b, TERRAIN_STATE, terrain, source, destination)
        }
        Payload::Spat(s) => {
            let body = spat_state(b, s);
            message(b, SPAT_STATE, body, source, destination)
        }
        Payload::Map(m) => {
            let body = map_state(b, m);
            message(b, MAP_STATE, body, source, destination)
        }
        Payload::Approach(a) => {
            if a.lanes.len() > MAX_ITEMS
                || a.lanes.iter().any(|l| l.control_points.len() > MAX_ITEMS)
            {
                return None;
            }
            let body = approach_state(b, a);
            message(b, APPROACH_STATE, body, source, destination)
        }
        Payload::Simulation { quit } => {
            let start = b.start_table();
            b.add_bool(4, *quit);
            let body = b.end_table(start);
            message(b, SIMULATION_STATE, body, source, destination)
        }
    })
}

/// SynFlatBuffersManager::AddMessage for each envelope, then Finish with a
/// size prefix. The result is at most [MAX_BYTES] long.
pub fn encode_buffer(messages: &[Envelope]) -> Option<Vec<u8>> {
    let mut b = Builder::new();
    let list: Vec<_> = messages
        .iter()
        .map(|e| encode_payload(&mut b, e))
        .collect::<Option<_>>()?;
    let list = b.create_vector_of_offsets(&list);
    let start = b.start_table();
    b.add_offset(4, list);
    let root = b.end_table(start);
    b.finish_size_prefixed(root)
        .filter(|bytes| bytes.len() <= MAX_BYTES)
}

/// SynFlatBuffersManager: the builder of the outgoing buffer of a node.
///
/// Messages are added to one FlatBuffers builder, `finish` writes the buffer
/// table, and the builder keeps every finished buffer until `reset`, as the
/// C++ builder does. So a manager starts with the finished empty buffer of
/// its constructor, whose bytes stay at the end of the next buffer unless
/// `reset` comes first, and a second `finish` without `reset` lists the
/// earlier messages again. [encode_buffer] is the reset-add-finish of one
/// list. At most [MAX_BYTES] in the builder.
#[derive(Clone)]
pub struct FlatBuffersManager {
    builder: Builder,
    offsets: Vec<Offset>,
    outgoing: Vec<Envelope>,
    messages: Vec<Envelope>,
}

impl Default for FlatBuffersManager {
    fn default() -> Self {
        Self::new()
    }
}

impl FlatBuffersManager {
    /// The constructor: a finished, size-prefixed buffer of no message.
    pub fn new() -> Self {
        let mut manager = Self {
            builder: Builder::new(),
            offsets: Vec::new(),
            outgoing: Vec::new(),
            messages: Vec::new(),
        };
        manager.finish(true);
        manager
    }

    /// AddMessage: the message is built at once. False and no change for a
    /// message that cannot be encoded or that would take the builder past
    /// [MAX_BYTES].
    pub fn add_message(&mut self, message: &Envelope) -> bool {
        let mut alone = Builder::new();
        let Some(single) =
            encode_payload(&mut alone, message).and_then(|root| alone.finish(root, false))
        else {
            return false;
        };
        // The message needs at most its own bytes and their alignment.
        if self.builder.written() + single.len() + 8 > MAX_BYTES {
            return false;
        }
        let Some(offset) = encode_payload(&mut self.builder, message) else {
            return false;
        };
        self.offsets.push(offset);
        self.outgoing.push(message.clone());
        true
    }

    /// Finish: the buffer table of every message added since the last
    /// `reset`, size-prefixed or not. False and no change past [MAX_BYTES].
    pub fn finish(&mut self, size_prefixed: bool) -> bool {
        let mut b = self.builder.clone();
        let list = b.create_vector_of_offsets(&self.offsets);
        let start = b.start_table();
        b.add_offset(4, list);
        let root = b.end_table(start);
        match b.finish(root, size_prefixed) {
            Some(bytes) if bytes.len() <= MAX_BYTES => {
                self.builder = b;
                true
            }
            _ => false,
        }
    }

    /// Reset: an empty builder (GetSize 0) and no outgoing message.
    pub fn reset(&mut self) {
        self.builder = Builder::new();
        self.offsets.clear();
        self.outgoing.clear();
    }

    /// ToMessageBuffer and GetBufferPointer: a copy of the builder bytes,
    /// the finished buffer after `finish`. Between AddMessage and Finish the
    /// release C++ build gives the unfinished bytes too (its assertion that
    /// the builder is finished is compiled out).
    pub fn to_message_buffer(&self) -> Vec<u8> {
        self.builder.bytes()
    }

    /// GetSize: the byte count of the builder.
    pub fn size(&self) -> usize {
        self.builder.written()
    }

    /// GetFlatBufferMessageList: the messages added since the last `reset`;
    /// envelopes stand for the builder offsets.
    pub fn flatbuffer_messages(&self) -> &[Envelope] {
        &self.outgoing
    }

    /// GetMessages: a list kept for the caller. The C++ manager never fills
    /// it; [process_buffer](Self::process_buffer) appends to the list it is
    /// given.
    pub fn messages(&mut self) -> &mut Vec<Envelope> {
        &mut self.messages
    }

    /// ProcessBuffer: append the messages of a size-prefixed buffer to `out`.
    /// An error leaves `out` unchanged.
    pub fn process_buffer(&self, data: &[u8], out: &mut Vec<Envelope>) -> Result<(), MessageError> {
        out.extend(decode_buffer(data)?);
        Ok(())
    }
}

// ---------------------------------------------------------------- decoding

fn vec3(t: &Table, slot: u16) -> Option<[f64; 3]> {
    let v = t.table(slot)??;
    Some([v.f64_or(4, 0.)?, v.f64_or(6, 0.)?, v.f64_or(8, 0.)?])
}

fn quat(t: &Table, slot: u16) -> Option<[f64; 4]> {
    let q = t.table(slot)??;
    Some([
        q.f64_or(4, 0.)?,
        q.f64_or(6, 0.)?,
        q.f64_or(8, 0.)?,
        q.f64_or(10, 0.)?,
    ])
}

fn read_pose(t: &Table) -> Option<Pose> {
    Some(Pose {
        pos: vec3(t, 4)?,
        rot: quat(t, 6)?,
        pos_dt: vec3(t, 8)?,
        rot_dt: quat(t, 10)?,
        pos_dt2: vec3(t, 12)?,
        rot_dt2: quat(t, 14)?,
    })
}

// Elements of a vector of tables. An absent vector is empty.
fn each<'a, T>(t: &Table<'a>, slot: u16, read: impl Fn(&Table<'a>) -> Option<T>) -> Option<Vec<T>> {
    let Some(v) = t.vector(slot, 4, 4)? else {
        return Some(Vec::new());
    };
    if v.len > MAX_ITEMS {
        return None;
    }
    (0..v.len).map(|i| read(&t.element_table(v, i)?)).collect()
}

fn read_poses(t: &Table, slot: u16) -> Option<Vec<Pose>> {
    each(t, slot, read_pose)
}

fn text(t: &Table, slot: u16) -> Option<String> {
    Some(t.string(slot)?.unwrap_or_default().to_owned())
}

fn key(t: &Table, slot: u16) -> Option<AgentKey> {
    let raw = t.inline_struct(slot, 8, 4)??;
    Some(AgentKey::new(
        i32::from_le_bytes(raw[..4].try_into().ok()?),
        i32::from_le_bytes(raw[4..].try_into().ok()?),
    ))
}

fn read_spat(t: &Table) -> Option<SpatState> {
    Some(SpatState {
        time: t.f64_or(4, 0.)?,
        lanes: each(t, 6, |l| {
            Some(SpatLane {
                intersection: l.i32_or(4, 0)?,
                approach: l.i32_or(6, 0)?,
                lane: l.i32_or(8, 0)?,
                color: l.u8_or(10, 0)? as i8,
            })
        })?,
    })
}

fn read_approach(t: &Table) -> Option<ApproachState> {
    Some(ApproachState {
        time: t.f64_or(4, 0.)?,
        lanes: each(t, 6, |lane| {
            Some(ApproachLane {
                width: lane.f64_or(4, 0.)?,
                control_points: each(lane, 6, |p| {
                    Some([p.f64_or(4, 0.)?, p.f64_or(6, 0.)?, p.f64_or(8, 0.)?])
                })?,
            })
        })?,
    })
}

fn read_map(t: &Table) -> Option<MapState> {
    Some(MapState {
        time: t.f64_or(4, 0.)?,
        intersections: each(t, 6, |i| each(i, 4, read_approach))?,
    })
}

fn nested_map(t: &Table) -> Option<Nested<MapState>> {
    (t.u8_or(4, 0)? == MAP_STATE).then_some(())?;
    Some(Nested {
        source: key(t, 8)?,
        destination: key(t, 10)?,
        state: read_map(&t.table(6)??)?,
    })
}

fn nested_spat(t: &Table) -> Option<Nested<SpatState>> {
    (t.u8_or(4, 0)? == SPAT_STATE).then_some(())?;
    Some(Nested {
        source: key(t, 8)?,
        destination: key(t, 10)?,
        state: read_spat(&t.table(6)??)?,
    })
}

fn read_scm(t: &Table) -> Option<ScmState> {
    let nodes = match t.vector(6, 16, 8)? {
        None => Vec::new(),
        Some(v) if v.len <= MAX_ITEMS => (0..v.len)
            .map(|i| {
                let raw = t.element_bytes(v, 16, i)?;
                Some(NodeLevel {
                    x: i32::from_le_bytes(raw[..4].try_into().ok()?),
                    y: i32::from_le_bytes(raw[4..8].try_into().ok()?),
                    level: f64::from_le_bytes(raw[8..].try_into().ok()?),
                })
            })
            .collect::<Option<_>>()?,
        Some(_) => return None,
    };
    Some(ScmState {
        time: t.f64_or(4, 0.)?,
        nodes,
    })
}

/// The table of the type `sub` of the union of an Agent State or Description
/// table; `described` reads the JSON field that only a Description has.
fn read_agent(value: &Table, sub: u8, described: bool) -> Result<Payload, MessageError> {
    use MessageError::{Malformed as Bad, Unsupported};
    let json = if described {
        text(value, 8).ok_or(Bad)?
    } else {
        String::new()
    };
    let body = value.table(6).ok_or(Bad)?;
    Ok(match sub {
        WHEELED_STATE => {
            let body = body.ok_or(Bad)?;
            Payload::WheeledState(WheeledState {
                time: body.f64_or(4, 0.).ok_or(Bad)?,
                chassis: read_pose(&body.table(6).ok_or(Bad)?.ok_or(Bad)?).ok_or(Bad)?,
                wheels: read_poses(&body, 8).ok_or(Bad)?,
            })
        }
        TRACKED_STATE => {
            let body = body.ok_or(Bad)?;
            Payload::TrackedState(TrackedState {
                time: body.f64_or(4, 0.).ok_or(Bad)?,
                chassis: read_pose(&body.table(6).ok_or(Bad)?.ok_or(Bad)?).ok_or(Bad)?,
                track_shoes: read_poses(&body, 8).ok_or(Bad)?,
                sprockets: read_poses(&body, 10).ok_or(Bad)?,
                idlers: read_poses(&body, 12).ok_or(Bad)?,
                road_wheels: read_poses(&body, 14).ok_or(Bad)?,
            })
        }
        COPTER_STATE => {
            let body = body.ok_or(Bad)?;
            Payload::CopterState(CopterState {
                time: body.f64_or(4, 0.).ok_or(Bad)?,
                chassis: read_pose(&body.table(6).ok_or(Bad)?.ok_or(Bad)?).ok_or(Bad)?,
                propellers: read_poses(&body, 8).ok_or(Bad)?,
            })
        }
        ENVIRONMENT_STATE => {
            let body = body.ok_or(Bad)?;
            let map = body.table(4).ok_or(Bad)?.ok_or(Bad)?;
            let spat = body.table(6).ok_or(Bad)?.ok_or(Bad)?;
            Payload::Environment(EnvironmentState {
                map: nested_map(&map).ok_or(Bad)?,
                spat: nested_spat(&spat).ok_or(Bad)?,
            })
        }
        WHEELED_DESCRIPTION => {
            let mut d = WheeledDescription {
                json,
                ..Default::default()
            };
            if d.json.is_empty() {
                let t = body.ok_or(Bad)?;
                d.chassis_vis_file = text(&t, 4).ok_or(Bad)?;
                d.wheel_vis_file = text(&t, 6).ok_or(Bad)?;
                d.tire_vis_file = text(&t, 8).ok_or(Bad)?;
                d.num_wheels = t.i32_or(10, 0).ok_or(Bad)?;
            }
            Payload::WheeledDescription(d)
        }
        TRACKED_DESCRIPTION => {
            let mut d = TrackedDescription {
                json,
                ..Default::default()
            };
            if d.json.is_empty() {
                let t = body.ok_or(Bad)?;
                let files = [
                    &mut d.chassis_vis_file,
                    &mut d.track_shoe_vis_file,
                    &mut d.left_sprocket_vis_file,
                    &mut d.right_sprocket_vis_file,
                    &mut d.left_idler_vis_file,
                    &mut d.right_idler_vis_file,
                    &mut d.left_road_wheel_vis_file,
                    &mut d.right_road_wheel_vis_file,
                ];
                for (i, file) in files.into_iter().enumerate() {
                    *file = text(&t, 4 + 2 * i as u16).ok_or(Bad)?;
                }
                d.num_track_shoes = t.i32_or(20, 0).ok_or(Bad)?;
                d.num_sprockets = t.i32_or(22, 0).ok_or(Bad)?;
                d.num_idlers = t.i32_or(24, 0).ok_or(Bad)?;
                d.num_road_wheels = t.i32_or(26, 0).ok_or(Bad)?;
            }
            Payload::TrackedDescription(d)
        }
        COPTER_DESCRIPTION => {
            let t = body.ok_or(Bad)?;
            Payload::CopterDescription(CopterDescription {
                chassis_vis_file: text(&t, 4).ok_or(Bad)?,
                propeller_vis_file: text(&t, 6).ok_or(Bad)?,
                num_props: t.i32_or(8, 0).ok_or(Bad)?,
            })
        }
        ENVIRONMENT_DESCRIPTION => Payload::EnvironmentDescription,
        _ => return Err(Unsupported),
    })
}

fn decode_message(m: &Table, compiled_quirks: bool) -> Result<Envelope, MessageError> {
    use MessageError::{Malformed as Bad, Unsupported};
    let tag = m.u8_or(4, 0).ok_or(Bad)?;
    let source = key(m, 8).ok_or(Bad)?;
    let destination = key(m, 10).ok_or(Bad)?;
    let value = m.table(6).ok_or(Bad)?.ok_or(Bad)?;
    let payload = match tag {
        // SynMessageFactory takes a state type in a state and a description type in a description.
        AGENT_STATE | AGENT_DESCRIPTION => {
            let sub = value.u8_or(4, 0).ok_or(Bad)?;
            let states = [
                WHEELED_STATE,
                TRACKED_STATE,
                COPTER_STATE,
                ENVIRONMENT_STATE,
            ];
            if states.contains(&sub) != (tag == AGENT_STATE) {
                return Err(Unsupported);
            }
            read_agent(&value, sub, tag == AGENT_DESCRIPTION)?
        }
        SPAT_STATE => Payload::Spat(read_spat(&value).ok_or(Bad)?),
        MAP_STATE => Payload::Map(read_map(&value).ok_or(Bad)?),
        TERRAIN_STATE => {
            if value.u8_or(4, 0).ok_or(Bad)? != SCM_STATE {
                return Err(Unsupported);
            }
            let scm = value.table(6).ok_or(Bad)?.ok_or(Bad)?;
            Payload::Scm(read_scm(&scm).ok_or(Bad)?)
        }
        APPROACH_STATE if !compiled_quirks => Payload::Approach(read_approach(&value).ok_or(Bad)?),
        SIMULATION_STATE => Payload::Simulation {
            quit: value.u8_or(4, 0).ok_or(Bad)? != 0,
        },
        _ => return Err(Unsupported),
    };
    Ok(Envelope {
        source,
        destination,
        payload,
    })
}

/// SynFlatBuffersManager::ProcessBuffer: decode a size-prefixed buffer.
/// An unknown type is [MessageError::Unsupported], as the C++ factory throws.
/// A top-level Approach state decodes as SynApproachMessage::ConvertFromFlatBuffers
/// reads it; see [decode_buffer_with].
pub fn decode_buffer(data: &[u8]) -> Result<Vec<Envelope>, MessageError> {
    decode_buffer_with(data, false)
}

/// [decode_buffer]; with `compiled_quirks` a top-level Approach state is
/// [MessageError::Unsupported]: SynMessageFactory::GenerateMessage has no
/// branch for Type_Approach_State (SynMessageFactory.cpp:86) and throws,
/// although SynApproachMessage writes and reads that type.
pub fn decode_buffer_with(
    data: &[u8],
    compiled_quirks: bool,
) -> Result<Vec<Envelope>, MessageError> {
    message_tables(data, true)?
        .iter()
        .map(|m| decode_message(m, compiled_quirks))
        .collect()
}

/// [decode_buffer] of a buffer without the size in front (GetBuffer), as
/// [FlatBuffersManager::finish] writes it with `size_prefixed` false.
pub fn decode_plain_buffer(data: &[u8]) -> Result<Vec<Envelope>, MessageError> {
    message_tables(data, false)?
        .iter()
        .map(|m| decode_message(m, false))
        .collect()
}

/// The union of the Agent State or Agent Description of message `index` of a
/// size-prefixed buffer: `message_as_*` and `description_as_*`, which give the
/// table of the type that the buffer names. The schema lets a State hold a
/// description type and a Description a state type; [decode_buffer] refuses
/// both, as SynMessageFactory does, and this function reads them.
/// [MessageError::Unsupported] for another message or an unknown type.
pub fn agent_table(data: &[u8], index: usize) -> Result<Payload, MessageError> {
    use MessageError::{Malformed as Bad, Unsupported};
    let tables = message_tables(data, true)?;
    let m = tables.get(index).ok_or(Bad)?;
    let tag = m.u8_or(4, 0).ok_or(Bad)?;
    if tag != AGENT_STATE && tag != AGENT_DESCRIPTION {
        return Err(Unsupported);
    }
    let value = m.table(6).ok_or(Bad)?.ok_or(Bad)?;
    let sub = value.u8_or(4, 0).ok_or(Bad)?;
    read_agent(&value, sub, tag == AGENT_DESCRIPTION)
}

/// The Message tables of a buffer.
fn message_tables(data: &[u8], size_prefixed: bool) -> Result<Vec<Table<'_>>, MessageError> {
    // The check of the library, and no table used more than once: what a
    // buffer decodes to stays in proportion to its length.
    if data.len() > MAX_BYTES || !verify_within(data, size_prefixed, data.len()) {
        return Err(MessageError::Malformed);
    }
    let root = if size_prefixed {
        Table::root(data)
    } else {
        Table::plain_root(data)
    }
    .ok_or(MessageError::Malformed)?;
    let list = match root.vector(4, 4, 4).ok_or(MessageError::Malformed)? {
        None => return Ok(Vec::new()),
        Some(v) if v.len <= MAX_ITEMS => v,
        Some(_) => return Err(MessageError::Malformed),
    };
    (0..list.len)
        .map(|i| root.element_table(list, i).ok_or(MessageError::Malformed))
        .collect()
}
