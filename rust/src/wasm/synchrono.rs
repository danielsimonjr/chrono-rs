use super::geometry::{pose as frame_of, DATA, INPUT};
use crate::json::Value;
use crate::{
    curve::BezierCurve,
    kinematics::MovingFrame,
    math::{Frame, Quat, Vec3},
    synchrono::{
        agents::{scm_parameters, ScmTerrainAgent, StateAgent, TerrainLevels},
        decode_messages, encode_messages,
        environment::EnvironmentAgent,
        gps::{GpsCoord, GpsTools},
        lanes::{self, LaneHit, LaneMatch},
        manager::{Agent, Zombie, ZombieBudget},
        messages::{
            AgentKey, ApproachLane, Envelope, FlatBuffersManager, MapState, NodeLevel, Payload,
            SpatState, TypedMessage, WheelMotion, WheeledState,
        },
        multipath::{MultiPathAccDriver, MultiPathSteering},
        Message, VehicleState, WheeledChannel, WheeledReceiver,
    },
};
use std::cell::RefCell;

thread_local! {
    static RECEIVER: RefCell<Option<WheeledReceiver>> = const { RefCell::new(None) };
    static CHANNEL: RefCell<Option<WheeledChannel>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn syn_wheeled_init(node: u32, agent: u32, wheels: usize, heartbeat: f64) -> bool {
    let Some(channel) = WheeledChannel::new([node, agent], wheels, heartbeat) else {
        return false;
    };
    CHANNEL.with(|slot| slot.replace(Some(channel)));
    true
}

#[no_mangle]
pub extern "C" fn syn_wheeled_update(node: u32, agent: u32, time: f64) -> i32 {
    DATA.with_borrow(|data| {
        let state = read_state(data, [node, agent], time)?;
        CHANNEL.with_borrow_mut(|slot| slot.as_mut()?.synchronize(state))
    })
    .map_or(-1, i32::from)
}

fn pose(data: &mut Vec<f64>, frame: Frame) {
    let p = frame.position;
    let q = frame.rotation;
    data.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
}

#[no_mangle]
pub extern "C" fn syn_wheeled_latest() -> usize {
    CHANNEL
        .with_borrow(|slot| {
            let state = slot.as_ref()?.latest()?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                data.push(state.time);
                write_motion(data, state)?;
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_wheeled_pose(time: f64) -> usize {
    CHANNEL
        .with_borrow(|slot| {
            let sample = slot.as_ref()?.pose_at(time)?;
            Some(DATA.with_borrow_mut(|data| {
                data.clear();
                pose(data, sample.chassis);
                for wheel in sample.wheels {
                    pose(data, wheel);
                }
                data.len()
            }))
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_wheeled_next() -> f64 {
    CHANNEL
        .with_borrow(|slot| slot.as_ref()?.next_sync())
        .unwrap_or(f64::NAN)
}

#[no_mangle]
pub extern "C" fn syn_wheeled_disconnect() {
    CHANNEL.with_borrow_mut(|slot| {
        if let Some(channel) = slot {
            channel.disconnect();
        }
    });
}

#[no_mangle]
pub extern "C" fn syn_wheeled_reset() {
    CHANNEL.with_borrow_mut(|slot| {
        if let Some(channel) = slot {
            channel.reset();
        }
    });
}

fn read_state(data: &[f64], source: [u32; 2], time: f64) -> Option<VehicleState> {
    let (frames, rest) = data.as_chunks::<19>();
    if !rest.is_empty() || !(2..=257).contains(&frames.len()) {
        return None;
    }
    let mut frames = frames.iter().map(motion_of);
    let state = VehicleState {
        source,
        time,
        chassis: frames.next()?,
        wheels: frames.collect(),
    };
    Some(state)
}
fn write_motion(data: &mut Vec<f64>, state: &VehicleState) -> Option<()> {
    for m in std::iter::once(&state.chassis).chain(&state.wheels) {
        pose(data, m.frame);
        let rate = m.quaternion_rate()?;
        for (v, q) in [(m.velocity, rate.dt()), (m.acceleration, rate.dt2())] {
            data.extend([v.x, v.y, v.z, q.w, q.x, q.y, q.z]);
        }
        for v in [m.angular_velocity, m.angular_acceleration] {
            data.extend([v.x, v.y, v.z]);
        }
    }

    Some(())
}

#[no_mangle]
pub extern "C" fn syn_receiver_init(rank: usize, ranks: usize) -> bool {
    let Some(receiver) = WheeledReceiver::new(rank, ranks) else {
        return false;
    };
    RECEIVER.with(|slot| slot.replace(Some(receiver)));
    true
}

fn read_messages(mut data: &[f64]) -> Option<Vec<Message>> {
    let mut list = Vec::new();
    if data.len() > 4 * 512 + 19 * 4096 {
        return None;
    }
    while !data.is_empty() {
        let (&[n, a, t, w], rest) = data.split_first_chunk::<4>()?;
        data = rest;
        if n == -1. && a == -1. && t == 0. && w == 0. {
            list.push(Message::Quit);
        } else if n == -2. && a == -2. && t == 0. && w == 0. {
            list.push(Message::Continue);
        } else {
            let source = [n as u32, a as u32];
            let wheels = w as usize;
            if source.map(f64::from) != [n, a] || wheels as f64 != w || !(1..=256).contains(&wheels)
            {
                return None;
            }
            let (frames, rest) = data.split_at_checked((wheels + 1) * 19)?;
            list.push(Message::Wheeled(read_state(frames, source, t)?));
            data = rest;
        }
        if list.len() > 512 {
            return None;
        }
    }
    Some(list)
}

#[no_mangle]
pub extern "C" fn syn_encode() -> usize {
    let Some(bytes) = DATA.with_borrow(|data| encode_messages(&read_messages(data)?)) else {
        return 0;
    };
    let n = bytes.len();
    INPUT.with(|slot| slot.replace(bytes));
    n
}

#[no_mangle]
pub extern "C" fn syn_bytes() -> *const u8 {
    INPUT.with_borrow(|data| data.as_ptr())
}

fn write_state(data: &mut Vec<f64>, state: &VehicleState) -> Option<()> {
    data.extend(state.source.map(f64::from));
    data.extend([state.time, state.wheels.len() as f64]);
    write_motion(data, state)
}

#[no_mangle]
pub extern "C" fn syn_receive(exchange: bool) -> usize {
    let Some(messages) = INPUT.with_borrow(|bytes| {
        if !exchange {
            return decode_messages(bytes);
        }
        let mut packets = Vec::new();
        let mut rest = bytes.as_slice();
        while !rest.is_empty() {
            let (&prefix, _) = rest.split_first_chunk::<4>()?;
            let n = (u32::from_le_bytes(prefix) as usize).checked_add(4)?;
            let (packet, tail) = rest.split_at_checked(n)?;
            packets.push(packet);
            if packets.len() > 256 {
                return None;
            }
            rest = tail;
        }
        RECEIVER.with_borrow_mut(|slot| slot.as_mut()?.exchange(&packets))
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.push(messages.len() as f64);
        for message in &messages {
            match message {
                Message::Wheeled(state) => write_state(data, state)?,
                Message::Quit => data.extend([-1., -1., 0., 0.]),
                Message::Continue => data.extend([-2., -2., 0., 0.]),
            }
        }
        Some(data.len())
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_replica(node: u32, agent: u32) -> usize {
    RECEIVER
        .with_borrow(|slot| {
            let state = slot.as_ref()?.latest([node, agent])?;
            DATA.with_borrow_mut(|data| {
                data.clear();
                write_state(data, state)?;
                Some(data.len())
            })
        })
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_receiver_control(action: u32) -> bool {
    RECEIVER.with_borrow_mut(|slot| {
        let Some(receiver) = slot.as_mut() else {
            return false;
        };
        match action {
            0 => return receiver.connected(),
            1 => receiver.disconnect(),
            2 => receiver.reset(),
            _ => return false,
        }
        true
    })
}

thread_local! {
    static ENVIRONMENT: RefCell<Option<EnvironmentAgent>> = const { RefCell::new(None) };
}

/// A new SynEnvironmentAgent with no lanes and the default key.
#[no_mangle]
pub extern "C" fn syn_env_init() {
    ENVIRONMENT.with(|slot| slot.replace(Some(EnvironmentAgent::new())));
}

fn environment<T>(f: impl FnOnce(&mut EnvironmentAgent) -> Option<T>) -> Option<T> {
    ENVIRONMENT.with_borrow_mut(|slot| f(slot.as_mut()?))
}

/// AddLane with `points` control points (xyz) followed by the schedule in
/// the data buffer. Returns the lane index or -1.
#[no_mangle]
pub extern "C" fn syn_env_add_lane(
    intersection: u32,
    approach: u32,
    width: f64,
    color: i32,
    points: usize,
) -> i32 {
    DATA.with_borrow(|data| {
        let (xyz, schedule) = data.split_at_checked(points.checked_mul(3)?)?;
        let (chunks, []) = xyz.as_chunks::<3>() else {
            return None;
        };
        let lane = ApproachLane {
            width,
            control_points: chunks.to_vec(),
        };
        let color = i8::try_from(color).ok()?;
        let index = environment(|e| {
            e.add_lane(
                intersection as usize,
                approach as usize,
                lane,
                color,
                schedule.to_vec(),
            )
        })?;
        i32::try_from(index).ok()
    })
    .unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn syn_env_set_key(node: i32, agent: i32) -> bool {
    environment(|e| {
        Agent::set_key(e, AgentKey::new(node, agent));
        Some(())
    })
    .is_some()
}

/// GetKey and GetID of the agent: writes node, agent and id in the data
/// buffer and returns 3. The key starts at (0, 0), as SynAgent.h:45.
#[no_mangle]
pub extern "C" fn syn_env_key() -> usize {
    environment(|e| {
        let key = Agent::key(e);
        let values = [key.node, key.agent, Agent::id(e)].map(f64::from);
        Some(DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(values);
            data.len()
        }))
    })
    .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn syn_env_set_color(
    intersection: i32,
    approach: i32,
    lane: i32,
    color: i32,
) -> bool {
    environment(|e| {
        e.set_color(intersection, approach, lane, i8::try_from(color).ok()?)
            .then_some(())
    })
    .is_some()
}

#[no_mangle]
pub extern "C" fn syn_env_update(time: f64) -> bool {
    environment(|e| e.update_at(time).then_some(())).is_some()
}

/// Writes intersection, approach, lane, color, schedule position and change
/// time for every lane; returns the value count.
#[no_mangle]
pub extern "C" fn syn_env_lanes() -> usize {
    environment(|e| {
        Some(DATA.with_borrow_mut(|data| {
            data.clear();
            for l in e.lanes() {
                data.extend(
                    [l.intersection, l.approach, l.lane, i32::from(l.color)].map(f64::from),
                );
                data.extend([l.current as f64, l.time_to_change]);
            }
            data.len()
        }))
    })
    .unwrap_or(0)
}

/// The message of GatherMessages as a size-prefixed packet (`packet` true)
/// or as JSON text, in the byte buffer. Returns the byte count.
#[no_mangle]
pub extern "C" fn syn_env_message(packet: bool) -> usize {
    let Some(bytes) = environment(|e| {
        let list = [e.message()];
        if packet {
            crate::synchrono::messages::encode_buffer(&list)
        } else {
            Some(crate::synchrono::envelopes_to_json(&list).into_bytes())
        }
    }) else {
        return 0;
    };
    let n = bytes.len();
    INPUT.with(|slot| slot.replace(bytes));
    n
}

/// A SynChrono agent of the table: a vehicle or copter state agent or an
/// SCM terrain agent.
#[derive(Clone)]
pub(super) enum WasmAgent {
    State(Box<StateAgent>),
    Scm(ScmTerrainAgent),
}

impl WasmAgent {
    /// The agent of a description, or an SCM terrain agent for `None`.
    pub(super) fn open(description: Option<Payload>) -> Option<Self> {
        Some(match description {
            Some(d) => WasmAgent::State(Box::new(StateAgent::new(d)?)),
            None => WasmAgent::Scm(ScmTerrainAgent::new()),
        })
    }

    /// The estimated bytes under a manager, whose exchanges fill a terrain
    /// agent without a call: such an agent counts as full from the start.
    pub(super) fn reserved(&self) -> usize {
        match self {
            WasmAgent::Scm(_) => FULL_SCM.max(self.cost()),
            _ => self.cost(),
        }
    }

    /// Whether the terrain keeps within [MAX_SCM_NODES] with this message.
    fn takes(&self, message: &Envelope) -> bool {
        match (self, &message.payload) {
            (WasmAgent::Scm(scm), Payload::Scm(state)) => {
                scm.terrain().map_or(0, |t| t.len()) + state.nodes.len() <= MAX_SCM_NODES
            }
            _ => true,
        }
    }

    /// Whether the agent can register one more zombie.
    fn takes_zombie(&self) -> bool {
        match self {
            WasmAgent::Scm(scm) => scm.zombies().len() < MAX_SCM_ZOMBIES,
            _ => true,
        }
    }

    fn agent(&mut self) -> &mut dyn Agent {
        match self {
            WasmAgent::State(a) => a.as_mut(),
            WasmAgent::Scm(a) => a,
        }
    }

    /// The estimated bytes that the agent holds: four bytes for each byte
    /// of the JSON text of its two messages (a number takes 8 bytes in
    /// memory and as few as 1 in the text), [NODE_BYTES] for each SCM node
    /// of its terrain, its waiting changes and its message.
    pub(super) fn cost(&self) -> usize {
        let text = |p: &Payload| {
            Envelope {
                source: AgentKey::default(),
                destination: AgentKey::default(),
                payload: p.clone(),
            }
            .to_json()
            .to_text()
            .len()
        };
        match self {
            WasmAgent::State(a) => 4 * (text(a.description()) + text(a.state())),
            WasmAgent::Scm(a) => {
                let nodes = a.terrain().map_or(0, |t| t.len())
                    + a.pending().len()
                    + a.message().nodes.len()
                    + a.zombies().len();
                NODE_BYTES * nodes
            }
        }
    }
}

/// The agent under a manager: a message or a zombie past the limits of a
/// terrain agent is left out.
impl Agent for WasmAgent {
    fn set_key(&mut self, key: AgentKey) {
        self.agent().set_key(key);
    }
    fn key(&self) -> AgentKey {
        match self {
            WasmAgent::State(a) => a.key(),
            WasmAgent::Scm(a) => a.key(),
        }
    }
    fn update(&mut self) {
        self.agent().update();
    }
    fn gather_messages(&mut self, out: &mut Vec<Envelope>) {
        self.agent().gather_messages(out);
    }
    fn gather_description_messages(&mut self, out: &mut Vec<Envelope>) {
        self.agent().gather_description_messages(out);
    }
    fn process_message(&mut self, message: &Envelope) {
        if self.takes(message) {
            self.agent().process_message(message);
        }
    }
    fn register_zombie(&mut self, zombie: AgentKey) {
        if self.takes_zombie() {
            self.agent().register_zombie(zombie);
        }
    }
}

thread_local! {
    /// The agents with their [WasmAgent::cost].
    static AGENTS: RefCell<Vec<Option<(WasmAgent, usize)>>> = const { RefCell::new(Vec::new()) };
}

/// The estimated bytes that the agents of one instance may hold together,
/// so that the table stays far below the 96 MiB of one Wasm call.
pub(super) const AGENT_BUDGET: usize = 48 << 20;
/// The estimated bytes of one SCM node in a map or message (an entry of a
/// B-tree map takes about 22 bytes).
const NODE_BYTES: usize = 32;

/// Open agents at once.
pub(super) const MAX_AGENTS: usize = 256;
/// Nodes that an SCM agent keeps waiting or in its terrain.
const MAX_SCM_NODES: usize = 1 << 15;
/// The estimated bytes of an SCM agent with every node list full.
const FULL_SCM: usize = 3 * MAX_SCM_NODES * NODE_BYTES;
/// JSON text that an agent or manager call parses: its value tree stays
/// below about 40 MiB.
pub(super) const MAX_CALL_JSON: usize = 1 << 20;
/// Zombies that an SCM agent registers.
const MAX_SCM_ZOMBIES: usize = 4096;

pub(super) fn input_json() -> Option<Value> {
    INPUT.with_borrow(|bytes| {
        (bytes.len() <= MAX_CALL_JSON).then_some(())?;
        Value::parse(std::str::from_utf8(bytes).ok()?)
    })
}

fn json_key(v: &Value) -> Option<AgentKey> {
    let a = v.as_array()?;
    let id = |v: &Value| i32::try_from(v.as_i64()?).ok();
    (a.len() == 2).then(|| Some(AgentKey::new(id(&a[0])?, id(&a[1])?)))?
}

fn json_nodes(v: &Value) -> Option<Vec<NodeLevel>> {
    let list = v.as_array()?;
    (list.len() <= MAX_SCM_NODES).then_some(())?;
    list.iter()
        .map(|n| {
            let n = n.as_array()?;
            let id = |v: &Value| i32::try_from(v.as_i64()?).ok();
            let level = n.get(2)?.as_f64()?;
            (n.len() == 3 && level.is_finite()).then_some(())?;
            Some(NodeLevel {
                x: id(&n[0])?,
                y: id(&n[1])?,
                level,
            })
        })
        .collect()
}

fn levels_json<'a>(nodes: impl Iterator<Item = (&'a (i32, i32), &'a f64)>) -> Value {
    Value::Array(
        nodes
            .map(|(&(x, y), &level)| {
                Value::Array(vec![
                    Value::Float(x.into()),
                    Value::Float(y.into()),
                    Value::Float(level),
                ])
            })
            .collect(),
    )
}

pub(super) fn key_json(k: AgentKey) -> Value {
    Value::Array(vec![
        Value::Float(k.node.into()),
        Value::Float(k.agent.into()),
    ])
}

/// The AgentKey members of keys A (`a_node`, `a_agent`) and B as JSON in the
/// input buffer: `{ keyString, uniqueId, hash, equal, less, flatbuffersKey }`
/// for A, where `equal` and `less` are operator== and operator< against B
/// (unique ids), `uniqueId` is null where it passes 32 bits, `hash` is the
/// decimal text of operator() and `flatbuffersKey` the hexadecimal bytes of
/// GetFlatbuffersKey. Returns the byte count.
#[no_mangle]
pub extern "C" fn syn_agent_key(a_node: i32, a_agent: i32, b_node: i32, b_agent: i32) -> usize {
    let (a, b) = (
        AgentKey::new(a_node, a_agent),
        AgentKey::new(b_node, b_agent),
    );
    let hex: String = a
        .flatbuffers_key()
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect();
    let reply = Value::object(vec![
        ("keyString", Value::Str(a.key_string())),
        (
            "uniqueId",
            a.unique_id()
                .map_or(Value::Null, |id| Value::Float(id.into())),
        ),
        (
            "hash",
            a.unique_hash()
                .map_or(Value::Null, |h| Value::Str(h.to_string())),
        ),
        ("equal", Value::Bool(a.same_unique_id(&b))),
        (
            "less",
            Value::Bool(a.cmp_unique_id(&b) == std::cmp::Ordering::Less),
        ),
        ("flatbuffersKey", Value::Str(hex)),
    ])
    .to_text();
    let n = reply.len();
    INPUT.with(|slot| slot.replace(reply.into_bytes()));
    n
}

/// SynWheeledVehicleAgent, SynTrackedVehicleAgent and SynCopterAgent (KIND
/// 0: the description message in the input buffer as the JSON of
/// `synchrono::envelopes_to_json`, one envelope) or SynSCMTerrainAgent (KIND
/// 1). Returns the agent id, or -1 for a bad description or a full table.
#[no_mangle]
pub extern "C" fn syn_agent_open(kind: u32) -> i32 {
    let description = match kind {
        0 => match input_json().as_ref().and_then(Envelope::from_json) {
            Some(e) => Some(e.payload),
            None => return -1,
        },
        1 => None,
        _ => return -1,
    };
    let Some(agent) = WasmAgent::open(description) else {
        return -1;
    };
    let cost = agent.cost();
    AGENTS.with_borrow_mut(|table| {
        let used: usize = table.iter().flatten().map(|(_, c)| c).sum();
        if used + cost > AGENT_BUDGET {
            return -1;
        }
        let id = match table.iter().position(Option::is_none) {
            Some(free) => free,
            None if table.len() < MAX_AGENTS => {
                table.push(None);
                table.len() - 1
            }
            None => return -1,
        };
        table[id] = Some((agent, cost));
        id as i32
    })
}

/// A call OP on agent ID with its JSON argument in the input buffer; the JSON
/// reply replaces it. Returns the reply length, or -1 for a refused call,
/// which changes nothing.
///
/// 0 GetKey: `[node, agent]`; 1 SetKey `[node, agent]`; 2 Update; 3 the state
/// of a state agent (an envelope of the kind of its description); 4 the
/// nodes that a terrain step changed `[[x, y, level]]` (SCM); 5
/// GatherMessages and 6 GatherDescriptionMessages: a list of envelopes; 7
/// ProcessMessage (an envelope); 8 RegisterZombie `[node, agent]`; 9
/// SetTerrain (`null` or `[[x, y, level]]`, SCM); 10 the terrain (SCM); 11
/// the waiting changes (SCM); 12 the registered zombies (SCM); 13 close; 14
/// SCMParameters (SCM, agent unchanged): `"soft"`, `"mid"`, `"hard"` or the
/// eight values of SetParameters, giving the eight values of the soil; 15
/// SetZombieVisualizationFilesFromJSON (state agent, the vehicle JSON text as
/// a JSON string); 16 the state that SynWheeledVehicleAgent::Update reads from
/// a vehicle: `{ time, chassis, wheels }` with the motion of the chassis
/// reference frame (19 numbers: position, rotation wxyz, velocity, angular
/// velocity, acceleration and angular acceleration in parent axes) and of each
/// spindle, with the wheel offset (m) as a number 20.
#[no_mangle]
pub extern "C" fn syn_agent_call(id: u32, op: u32) -> isize {
    let arg = if matches!(op, 0 | 2 | 5 | 6 | 10..=13) {
        Some(Value::Null)
    } else {
        input_json()
    };
    let Some(arg) = arg else {
        return -1;
    };
    let reply = AGENTS.with_borrow_mut(|table| {
        let used: usize = table.iter().flatten().map(|(_, c)| c).sum();
        let slot = table.get_mut(id as usize)?;
        if op == 13 {
            return slot.take().map(|_| Value::Null);
        }
        let (agent, cost) = slot.as_mut()?;
        agent_step(op, agent, cost, AGENT_BUDGET - used, arg)
    });
    let Some(reply) = reply else {
        return -1;
    };
    let text = reply.to_text();
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n as isize
}

/// [agent_call] on an agent of `cost` estimated bytes in a set with room for
/// `free` more. A call that may change the agent works on a copy, which
/// replaces the agent only when it fits.
pub(super) fn agent_step(
    op: u32,
    agent: &mut WasmAgent,
    cost: &mut usize,
    free: usize,
    arg: Value,
) -> Option<Value> {
    if matches!(op, 0 | 10..=12 | 14) {
        return agent_call(op, agent, arg);
    }
    let mut trial = agent.clone();
    let reply = agent_call(op, &mut trial, arg)?;
    let trial_cost = trial.cost();
    (trial_cost <= *cost + free).then_some(())?;
    (*agent, *cost) = (trial, trial_cost);
    Some(reply)
}

/// A moving frame of 19 numbers: position, rotation wxyz, velocity, angular
/// velocity, acceleration and angular acceleration in parent axes.
fn motion_of(r: &[f64; 19]) -> MovingFrame {
    let v = |i: usize| Vec3::new(r[i], r[i + 1], r[i + 2]);
    MovingFrame {
        frame: Frame {
            position: v(0),
            rotation: Quat::new(r[3], r[4], r[5], r[6]),
        },
        velocity: v(7),
        angular_velocity: v(10),
        acceleration: v(13),
        angular_acceleration: v(16),
    }
}

/// The argument of the call 16 of an agent.
fn vehicle_state(arg: &Value) -> Option<WheeledState> {
    let numbers = |v: &Value| -> Option<Vec<f64>> {
        let list = v.as_array()?;
        (list.len() <= 20).then_some(())?;
        list.iter().map(Value::as_f64).collect()
    };
    let motion = |v: &[f64]| Some(motion_of(v.try_into().ok()?));
    let wheels = arg.get("wheels")?.as_array()?;
    (wheels.len() <= 256).then_some(())?;
    let wheel = |v: &Value| {
        let v = numbers(v)?;
        let (&offset, frame) = v.split_last()?;
        Some(WheelMotion {
            spindle: motion(frame)?,
            offset,
        })
    };
    WheeledState::from_vehicle(
        arg.get("time")?.as_f64()?,
        &motion(&numbers(arg.get("chassis")?)?)?,
        &wheels.iter().map(wheel).collect::<Option<Vec<_>>>()?,
    )
}

fn agent_call(op: u32, agent: &mut WasmAgent, arg: Value) -> Option<Value> {
    {
        let reply = match (op, agent) {
            (0, a) => key_json(a.agent().key()),
            (1, a) => {
                a.agent().set_key(json_key(&arg)?);
                Value::Null
            }
            (2, a) => {
                a.agent().update();
                Value::Null
            }
            (3, WasmAgent::State(a)) => {
                a.set_state(Envelope::from_json(&arg)?.payload)
                    .then_some(())?;
                Value::Null
            }
            (4, WasmAgent::Scm(a)) => {
                let nodes = json_nodes(&arg)?;
                (a.pending().len() + nodes.len() <= MAX_SCM_NODES).then_some(())?;
                a.record(&nodes).then_some(())?;
                Value::Null
            }
            (5 | 6, a) => {
                let mut out = Vec::new();
                if op == 5 {
                    a.agent().gather_messages(&mut out);
                } else {
                    a.agent().gather_description_messages(&mut out);
                }
                Value::Array(out.iter().map(Envelope::to_json).collect())
            }
            (7, a) => {
                let message = Envelope::from_json(&arg)?;
                a.takes(&message).then_some(())?;
                a.agent().process_message(&message);
                Value::Null
            }
            (8, a) => {
                let key = json_key(&arg)?;
                a.takes_zombie().then_some(())?;
                a.agent().register_zombie(key);
                Value::Null
            }
            (9, WasmAgent::Scm(a)) => {
                let terrain = match arg {
                    Value::Null => None,
                    v => Some(
                        json_nodes(&v)?
                            .iter()
                            .map(|n| ((n.x, n.y), n.level))
                            .collect::<TerrainLevels>(),
                    ),
                };
                a.set_terrain(terrain);
                Value::Null
            }
            (10, WasmAgent::Scm(a)) => a.terrain().map_or(Value::Null, |t| levels_json(t.iter())),
            (11, WasmAgent::Scm(a)) => levels_json(a.pending().iter()),
            (12, WasmAgent::Scm(a)) => {
                Value::Array(a.zombies().iter().map(|&k| key_json(k)).collect())
            }
            (14, WasmAgent::Scm(_)) => {
                let soil = match &arg {
                    Value::Str(name) if name == "soft" => scm_parameters::soft(),
                    Value::Str(name) if name == "mid" => scm_parameters::mid(),
                    Value::Str(name) if name == "hard" => scm_parameters::hard(),
                    v => {
                        let p = v
                            .as_array()?
                            .iter()
                            .map(Value::as_f64)
                            .collect::<Option<Vec<f64>>>()?;
                        (p.len() == 8 && p.iter().all(|x| x.is_finite())).then_some(())?;
                        scm_parameters::new(p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7])
                    }
                };
                let values = [
                    soil.k_phi,
                    soil.k_c,
                    soil.n,
                    soil.cohesion,
                    soil.friction_deg,
                    soil.janosi,
                    soil.elastic,
                    soil.damping,
                ];
                Value::Array(values.iter().map(|&x| Value::Float(x)).collect())
            }
            (15, WasmAgent::State(a)) => {
                let Value::Str(text) = &arg else {
                    return None;
                };
                a.set_zombie_visualization_files_from_json(text)
                    .then_some(())?;
                Value::Null
            }
            (16, WasmAgent::State(a)) => {
                a.set_state(Payload::WheeledState(vehicle_state(&arg)?))
                    .then_some(())?;
                Value::Null
            }
            _ => return None,
        };
        Some(reply)
    }
}

thread_local! {
    static ZOMBIES: RefCell<Vec<Zombie>> = const { RefCell::new(Vec::new()) };
}

fn input_packet() -> Option<Vec<crate::synchrono::messages::Envelope>> {
    INPUT.with_borrow(|bytes| crate::synchrono::messages::decode_buffer(bytes).ok())
}

/// Clears the zombies, then creates one for each description in the packet
/// of the input buffer, as SynChronoManager::Initialize does: a message
/// that the factory refuses, one that would pass the budget of the set
/// ([ZombieBudget]) and a source that already has a zombie are skipped.
/// Returns the zombie count, or -1 for a bad packet.
#[no_mangle]
pub extern "C" fn syn_zombies_create() -> i32 {
    let Some(list) = input_packet() else {
        return -1;
    };
    ZOMBIES.with_borrow_mut(|zombies| {
        zombies.clear();
        let mut used = ZombieBudget::default();
        let mut keys = std::collections::BTreeSet::new();
        for message in &list {
            let key = (message.source.node, message.source.agent);
            if !keys.contains(&key) {
                if let Ok(zombie) = Zombie::create_within(message, &mut used) {
                    keys.insert(key);
                    zombies.push(zombie);
                }
            }
        }
        i32::try_from(zombies.len()).unwrap_or(-1)
    })
}

/// SynChronoManager::DistributeMessages for the packet in the input buffer:
/// each message goes to the zombie of its source. Returns the number of
/// messages that changed a zombie, or -1 for a bad packet.
#[no_mangle]
pub extern "C" fn syn_zombies_synchronize() -> i32 {
    let Some(list) = input_packet() else {
        return -1;
    };
    ZOMBIES.with_borrow_mut(|zombies| {
        let mut changed = 0;
        let mut used = ZombieBudget::of(zombies);
        let index: std::collections::BTreeMap<(i32, i32), usize> = (zombies.iter().enumerate())
            .map(|(k, z)| ((z.key.node, z.key.agent), k))
            .collect();
        for message in &list {
            if let Some(&k) = index.get(&(message.source.node, message.source.agent)) {
                changed += i32::from(zombies[k].synchronize_within(message, &mut used));
            }
        }
        changed
    })
}

fn zombie_json(z: &Zombie) -> Value {
    let int = |v: i64| Value::Int(v);
    let floats = |v: &[f64]| Value::Array(v.iter().map(|&x| Value::Float(x)).collect());
    let frame = |f: crate::math::Frame| {
        let (p, q) = (f.position, f.rotation);
        floats(&[p.x, p.y, p.z, q.w, q.x, q.y, q.z])
    };
    let bodies = z.bodies.iter().map(|b| {
        let meshes = b
            .meshes
            .iter()
            .map(|m| Value::Array(vec![Value::Str(m.file.clone()), Value::Str(m.name.clone())]));
        Value::object(vec![
            ("part", Value::Str(format!("{:?}", b.part).to_lowercase())),
            ("index", int(b.index as i64)),
            ("meshes", Value::Array(meshes.collect())),
            ("mirrored", Value::Bool(b.mirrored)),
            (
                "comOffset",
                floats(&[b.com_offset.x, b.com_offset.y, b.com_offset.z]),
            ),
            ("reference", frame(b.reference)),
            ("com", frame(b.com)),
        ])
    });
    let nodes = z.nodes.iter().map(|(&(x, y), &level)| {
        Value::Array(vec![int(x.into()), int(y.into()), Value::Float(level)])
    });
    Value::object(vec![
        (
            "key",
            Value::Array(vec![int(z.key.node.into()), int(z.key.agent.into())]),
        ),
        ("kind", Value::Str(format!("{:?}", z.kind).to_lowercase())),
        ("bodies", Value::Array(bodies.collect())),
        ("nodes", Value::Array(nodes.collect())),
    ])
}

pub(super) fn zombies_json(zombies: &[Zombie]) -> Value {
    Value::Array(zombies.iter().map(zombie_json).collect())
}

/// The zombies as JSON text in the byte buffer; returns the byte count.
#[no_mangle]
pub extern "C" fn syn_zombies_json() -> usize {
    let text = ZOMBIES.with_borrow(|zombies| zombies_json(zombies).to_text());
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

thread_local! {
    static MULTIPATH: RefCell<Option<MultiPathSteering>> = const { RefCell::new(None) };
    static PENDING_PATHS: RefCell<Vec<BezierCurve>> = const { RefCell::new(Vec::new()) };
    static ACC: RefCell<Option<MultiPathAccDriver>> = const { RefCell::new(None) };
}

/// Knots that the paths of one instance hold together: the waiting paths and
/// those of the steering controller and of the ACC driver (about 70 bytes
/// each, 18 MiB in all, and a step of the ACC driver copies its paths).
const MAX_PATH_KNOTS: usize = 1 << 18;

/// The knots of every path of the instance.
fn path_knots() -> usize {
    let count = |paths: &[BezierCurve]| paths.iter().map(|p| p.points().len()).sum::<usize>();
    PENDING_PATHS.with_borrow(|p| count(p))
        + MULTIPATH.with_borrow(|c| c.as_ref().map_or(0, |c| count(c.paths())))
        + ACC.with_borrow(|d| d.as_ref().map_or(0, |d| count(d.paths())))
}

/// A path for ChMultiplePathSteeringController through the xyz points in the
/// data buffer (ChBezierCurve spline constructor). Before
/// `syn_multipath_init` it joins the paths of the next controller; after,
/// addPath (of the ACC driver once `syn_acc_init` took the paths). Returns
/// the path index, or -1 for bad input or a path that would take the paths
/// of the instance past [MAX_PATH_KNOTS].
#[no_mangle]
pub extern "C" fn syn_multipath_path(closed: bool) -> isize {
    let Some(path) = DATA.with_borrow(|data| {
        let (xyz, []) = data.as_chunks::<3>() else {
            return None;
        };
        if path_knots() + xyz.len() > MAX_PATH_KNOTS {
            return None;
        }
        BezierCurve::new(
            xyz.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect(),
            closed,
        )
    }) else {
        return -1;
    };
    if let Some(index) = ACC.with_borrow_mut(|acc| acc.as_mut().map(|d| d.add_path(path.clone()))) {
        return index as isize;
    }
    MULTIPATH.with_borrow_mut(|state| match state {
        Some(c) => c.add_path(path) as isize,
        None => PENDING_PATHS.with_borrow_mut(|paths| {
            paths.push(path);
            paths.len() as isize - 1
        }),
    })
}

/// A controller on the pending paths, tracking `lane`, with the look-ahead
/// distance (m) and PID gains. False, keeping the pending paths, for bad input.
#[no_mangle]
pub extern "C" fn syn_multipath_init(
    lane: usize,
    lookahead: f64,
    kp: f64,
    ki: f64,
    kd: f64,
    rear: bool,
) -> bool {
    let paths = PENDING_PATHS.with_borrow(Clone::clone);
    let Some(mut c) = MultiPathSteering::new(paths, lane) else {
        return false;
    };
    if !c.set_look_ahead_distance(lookahead) || !c.set_gains(kp, ki, kd) {
        return false;
    }
    c.set_rear_steering(rear);
    PENDING_PATHS.with_borrow_mut(Vec::clear);
    MULTIPATH.with(|state| state.replace(Some(c)));
    true
}

/// changePath (0), SetGains (1, from the three data values) or
/// SetLookAheadDistance (2, from the first data value). False for bad input.
#[no_mangle]
pub extern "C" fn syn_multipath_set(what: u32, lane: usize) -> bool {
    MULTIPATH.with_borrow_mut(|state| {
        let Some(c) = state.as_mut() else {
            return false;
        };
        DATA.with_borrow(|v| match (what, v.as_slice()) {
            (0, _) => c.change_path(lane),
            (1, &[kp, ki, kd]) => c.set_gains(kp, ki, kd),
            (2, &[d]) => c.set_look_ahead_distance(d),
            _ => false,
        })
    })
}

/// Reset at the pose (position, rotation wxyz) in the data buffer.
#[no_mangle]
pub extern "C" fn syn_multipath_reset() -> bool {
    MULTIPATH.with_borrow_mut(|state| {
        DATA.with_borrow(|v| {
            let Ok(frame) = v.as_slice().try_into() else {
                return false;
            };
            state
                .as_mut()
                .is_some_and(|c| c.reset(frame_of(frame)).is_some())
        })
    })
}

/// Advance by `step` seconds at the pose in the data buffer. Writes sentinel,
/// target, output, clamped steering, error, integral and derivative (11
/// values); returns the count, or 0 for bad input.
#[no_mangle]
pub extern "C" fn syn_multipath_advance(step: f64) -> usize {
    MULTIPATH.with_borrow_mut(|state| {
        DATA.with_borrow_mut(|v| {
            let Ok(frame) = v.as_slice().try_into() else {
                return 0;
            };
            let Some(c) = state.as_mut() else {
                return 0;
            };
            let Some(s) = c.advance(frame_of(frame), step) else {
                return 0;
            };
            let [e, i, d] = c.errors();
            v.clear();
            v.extend([
                s.sentinel.x,
                s.sentinel.y,
                s.sentinel.z,
                s.target.x,
                s.target.y,
                s.target.z,
                s.raw,
                s.steering,
                e,
                i,
                d,
            ]);
            v.len()
        })
    })
}

/// The vehicle reference frame of ten values: position, rotation wxyz and
/// velocity, in metres, and m/s, in parent axes.
fn moving_of(v: &[f64]) -> Option<MovingFrame> {
    let (pose, velocity) = v.split_first_chunk::<7>()?;
    let &[vx, vy, vz] = velocity else {
        return None;
    };
    Some(MovingFrame {
        frame: frame_of(*pose),
        velocity: Vec3::new(vx, vy, vz),
        ..Default::default()
    })
}

/// ChMultiPathFollowerACCDriver on the pending paths, tracking `lane`, named
/// by the text in the input buffer. The data buffer holds the look-ahead
/// distance, the steering gains (3), the speed gains (3), the desired speed,
/// following time and minimum distance, the current distance and the
/// reference frame (10, see `moving_of`). False, keeping the pending paths,
/// for bad input.
#[no_mangle]
pub extern "C" fn syn_acc_init(lane: usize) -> bool {
    let Some(name) = INPUT.with_borrow(|b| std::str::from_utf8(b).ok().map(str::to_owned)) else {
        return false;
    };
    let driver = DATA.with_borrow(|v| {
        let (&[lookahead, kp, ki, kd, skp, ski, skd, speed, gap, min, distance], rest) =
            v.split_first_chunk::<11>()?;
        let reference = moving_of(rest)?;
        let mut steering = MultiPathSteering::new(PENDING_PATHS.with_borrow(Clone::clone), lane)?;
        (steering.set_look_ahead_distance(lookahead) && steering.set_gains(kp, ki, kd))
            .then_some(())?;
        let control = crate::driver::AdaptiveSpeedController::new([skp, ski, skd])?;
        MultiPathAccDriver::new(
            steering, control, &name, speed, gap, min, distance, &reference,
        )
    });
    let Some(driver) = driver else {
        return false;
    };
    PENDING_PATHS.with_borrow_mut(Vec::clear);
    ACC.with(|state| state.replace(Some(driver)));
    true
}

/// A setting of the driver from the data buffer: SetDesiredSpeed (0),
/// SetDesiredFollowingTime (1), SetDesiredFollowingMinDistance (2),
/// SetCurrentDistance (3), SetThreshholdThrottle (4), changePath (5, the
/// lane), the steering gains (6, three values), the speed gains of
/// GetSpeedController (7, three values) or its compiled C++ distance scaling
/// (8: 1 on, 0 off). False and no change for bad input.
#[no_mangle]
pub extern "C" fn syn_acc_set(what: u32) -> bool {
    ACC.with_borrow_mut(|state| {
        let Some(d) = state.as_mut() else {
            return false;
        };
        DATA.with_borrow(|v| match (what, v.as_slice()) {
            (0, &[x]) => d.set_desired_speed(x),
            (1, &[x]) => d.set_desired_following_time(x),
            (2, &[x]) => d.set_desired_following_min_distance(x),
            (3, &[x]) => d.set_current_distance(x),
            (4, &[x]) => d.set_threshold_throttle(x),
            (5, &[x]) => {
                x.fract() == 0. && (0. ..=u32::MAX as f64).contains(&x) && d.change_path(x as usize)
            }
            (6, &[kp, ki, kd]) => d.steering_controller().set_gains(kp, ki, kd),
            (7, &[kp, ki, kd]) => d.speed_controller().set_gains(kp, ki, kd),
            (8, &[x]) if x == 0. || x == 1. => {
                d.speed_controller().set_compiled_quirks(x == 1.);
                true
            }
            _ => false,
        })
    })
}

/// Reset at the reference frame in the data buffer (10 values).
#[no_mangle]
pub extern "C" fn syn_acc_reset() -> bool {
    ACC.with_borrow_mut(|state| {
        DATA.with_borrow(|v| {
            let Some(reference) = moving_of(v) else {
                return false;
            };
            state
                .as_mut()
                .is_some_and(|d| d.reset(&reference).is_some())
        })
    })
}

/// Advance by `step` seconds at the vehicle time `time` (s, for the data log
/// of the speed controller) and the reference frame in the data buffer.
/// Writes the steering, throttle and braking; returns 3, or 0 for bad input.
#[no_mangle]
pub extern "C" fn syn_acc_advance(time: f64, step: f64) -> usize {
    ACC.with_borrow_mut(|state| {
        DATA.with_borrow_mut(|v| {
            let Some(reference) = moving_of(v) else {
                return 0;
            };
            let Some(u) = state
                .as_mut()
                .and_then(|d| d.advance(&reference, time, step))
            else {
                return 0;
            };
            v.clear();
            v.extend([u.steering, u.throttle, u.brake]);
            3
        })
    })
}

/// The data collection of the speed controller of the ACC driver (time,
/// target speed and forward speed of each step); see
/// `path_controller_collect`.
#[no_mangle]
pub extern "C" fn syn_acc_speed_collect(op: u32) -> i32 {
    ACC.with_borrow_mut(|s| {
        s.as_mut()
            .map(|d| super::controller::collect(&mut d.speed_controller().log, op))
    })
    .unwrap_or(-1)
}

/// The log text of the speed controller of the ACC driver; see
/// `path_controller_output`.
#[no_mangle]
pub extern "C" fn syn_acc_speed_output() -> usize {
    ACC.with_borrow_mut(|s| {
        s.as_mut()
            .map(|d| super::controller::log_text(&d.speed_controller().log))
    })
    .unwrap_or(0)
}

/// The desired speed, following time, minimum distance, current distance,
/// throttle threshold, the speed of the speed controller at its last step,
/// the lane and the path count (8 values in the data buffer), or 0.
#[no_mangle]
pub extern "C" fn syn_acc_settings() -> usize {
    ACC.with_borrow_mut(|state| {
        let Some(d) = state.as_mut() else {
            return 0;
        };
        let mut out = d.settings().to_vec();
        out.push(d.speed_controller().current_speed());
        out.push(d.steering_controller().lane() as f64);
        out.push(d.paths().len() as f64);
        DATA.with(|v| v.replace(out));
        8
    })
}

/// ExportPathPovray as a JSON array of include texts in the input buffer;
/// COMPILED_QUIRKS 1 gives only the last path, as the C++ file keeps it.
/// Returns the byte count, or 0.
#[no_mangle]
pub extern "C" fn syn_acc_povray(compiled_quirks: u32) -> usize {
    if compiled_quirks > 1 {
        return 0;
    }
    let Some(texts) =
        ACC.with_borrow(|state| state.as_ref()?.export_path_povray(compiled_quirks == 1))
    else {
        return 0;
    };
    let text = Value::Array(texts.into_iter().map(Value::Str).collect()).to_text();
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

/// GetPath: the control points of path `index` of the ACC driver (ACC 1) or
/// of the steering controller (0) as x, y, z in the data buffer. Returns the
/// value count, or 0.
#[no_mangle]
pub extern "C" fn syn_multipath_points(acc: u32, index: usize) -> usize {
    let points: Option<Vec<f64>> = match acc {
        0 => MULTIPATH.with_borrow(|s| {
            Some(
                s.as_ref()?
                    .paths()
                    .get(index)?
                    .points()
                    .flat_map(|p| [p.x, p.y, p.z])
                    .collect(),
            )
        }),
        1 => ACC.with_borrow(|s| {
            Some(
                s.as_ref()?
                    .paths()
                    .get(index)?
                    .points()
                    .flat_map(|p| [p.x, p.y, p.z])
                    .collect(),
            )
        }),
        _ => None,
    };
    let Some(points) = points else {
        return 0;
    };
    let n = points.len();
    DATA.with(|v| v.replace(points));
    n
}

thread_local! {
    static LOG: RefCell<crate::synchrono::log::SynLog> = RefCell::new(crate::synchrono::log::SynLog::new());
}

/// SetLogNodeID of the instance log.
#[no_mangle]
pub extern "C" fn syn_log_set(node_id: i32) {
    LOG.with_borrow_mut(|log| log.set_log_node_id(node_id));
}

/// The node id of the instance log, or NaN before `syn_log_set`.
#[no_mangle]
pub extern "C" fn syn_log_node_id() -> f64 {
    LOG.with_borrow(|log| log.node_id().map_or(f64::NAN, f64::from))
}

/// The prefix of SynLog() in the input buffer; returns its byte count.
#[no_mangle]
pub extern "C" fn syn_log_prefix() -> usize {
    let text = LOG.with_borrow(|log| log.prefix());
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

/// GPScoord::lat_rad and lon_rad of the (lat, lon) pairs in the data buffer,
/// which become the (lat_rad, lon_rad) pairs. Returns the value count, or 0.
#[no_mangle]
pub extern "C" fn syn_gps_radians() -> usize {
    DATA.with_borrow_mut(|data| {
        let (pairs, []) = data.as_chunks_mut::<2>() else {
            return 0;
        };
        for pair in pairs.iter_mut() {
            let g = GpsCoord::new(pair[0], pair[1], 0.);
            *pair = [g.lat_rad(), g.lon_rad()];
        }
        data.len()
    })
}

/// SynGPSTools::To3DCartesian on a terrain of height zero for the
/// (lat, lon) pairs in the data buffer, which becomes the (x, y) pairs.
/// Returns the value count, or 0 for bad input. JavaScript adds its terrain
/// height to z, as the C++ code does.
#[no_mangle]
pub extern "C" fn syn_gps_points(lat: f64, lon: f64, alt: f64) -> usize {
    gps_points(lat, lon, alt, false)
}

/// Historical unwrapped longitude projection for archived routes.
#[no_mangle]
pub extern "C" fn syn_gps_points_legacy(lat: f64, lon: f64, alt: f64) -> usize {
    gps_points(lat, lon, alt, true)
}

fn gps_points(lat: f64, lon: f64, alt: f64, legacy: bool) -> usize {
    let Some(tools) = GpsTools::new(GpsCoord::new(lat, lon, alt)) else {
        return 0;
    };
    let tools = tools.with_compiled_quirks(legacy);
    DATA.with_borrow_mut(|data| {
        let (pairs, []) = data.as_chunks::<2>() else {
            return 0;
        };
        let Some(xy) = pairs
            .iter()
            .map(|&[lat, lon]| tools.to_cartesian(GpsCoord::new(lat, lon, 0.), 0., &|_| 0.))
            .collect::<Option<Vec<_>>>()
        else {
            return 0;
        };
        data.clear();
        data.extend(xy.iter().flat_map(|p| [p.x, p.y]));
        data.len()
    })
}

/// The Bezier path of SynGPSTools::CurveFromGPS: through the xyz points in
/// the data buffer (`text` false), or read from the three- or nine-column
/// file text in the byte buffer (`text` true) with `closed`. Writes point,
/// in and out control points (9 values) per knot; returns the knot count or 0.
#[no_mangle]
pub extern "C" fn syn_gps_bezier(text: bool, closed: bool) -> usize {
    let curve = if text {
        INPUT.with_borrow(|bytes| BezierCurve::parse(std::str::from_utf8(bytes).ok()?, closed))
    } else {
        DATA.with_borrow(|data| {
            let (xyz, []) = data.as_chunks::<3>() else {
                return None;
            };
            BezierCurve::new(
                xyz.iter().map(|&[x, y, z]| Vec3::new(x, y, z)).collect(),
                closed,
            )
        })
    };
    let Some(curve) = curve else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        for knot in curve.knots() {
            data.extend(knot.iter().flat_map(|v| [v.x, v.y, v.z]));
        }
    });
    curve.knots().len()
}

/// The MAP and SPAT of the first map, SPAT or environment message of the
/// JSON envelope list in the input buffer.
fn lane_messages() -> Option<(Option<MapState>, Option<SpatState>)> {
    INPUT.with_borrow(|bytes| {
        let list = crate::synchrono::envelopes_from_json(std::str::from_utf8(bytes).ok()?)?;
        let (mut map, mut spat) = (None, None);
        for envelope in list {
            match envelope.payload {
                Payload::Map(m) => map = map.or(Some(m)),
                Payload::Spat(s) => spat = spat.or(Some(s)),
                Payload::Environment(e) => {
                    map = map.or(Some(e.map.state));
                    spat = spat.or(Some(e.spat.state));
                }
                _ => {}
            }
        }
        Some((map, spat))
    })
}

/// DistanceToLine; NaN for coincident points.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn syn_distance_to_line(
    px: f64,
    py: f64,
    pz: f64,
    ax: f64,
    ay: f64,
    az: f64,
    bx: f64,
    by: f64,
    bz: f64,
) -> f64 {
    let v = Vec3::new;
    lanes::distance_to_line(v(px, py, pz), v(ax, ay, az), v(bx, by, bz)).unwrap_or(f64::NAN)
}

/// IsInsideBox (kind 0), Barycentric (kind 1, writes u, v, w) or IsInsideQuad
/// (kind 2) on the points in the data buffer: position first, then the
/// corners, then the width for IsInsideBox. Returns 1 or 0 for the tests, 3
/// or 0 (degenerate) for Barycentric, and -1 for a bad call.
#[no_mangle]
pub extern "C" fn syn_lane_shape(kind: u32) -> i32 {
    DATA.with_borrow_mut(|data| {
        let p = |k: usize| Vec3::new(data[3 * k], data[3 * k + 1], data[3 * k + 2]);
        match (kind, data.len()) {
            (0, 10) => i32::from(lanes::is_inside_box(p(0), p(1), p(2), data[9])),
            (2, 15) => i32::from(lanes::is_inside_quad(p(0), p(1), p(2), p(3), p(4))),
            (1, 12) => match lanes::barycentric(p(0), p(1), p(2), p(3)) {
                Some(uvw) => {
                    data.clear();
                    data.extend(uvw);
                    3
                }
                None => 0,
            },
            _ => -1,
        }
    })
}

/// UpdateLaneInfoFromMAP, or UpdateInsideBoxFromApproachMessage when
/// `intersection` and `approach` are not negative, on the message in the
/// input buffer. Writes intersection, approach, lane and distance and
/// returns 4; returns 0 when no lane holds the point and -1 for a bad call.
#[no_mangle]
pub extern "C" fn syn_lane_find(
    x: f64,
    y: f64,
    z: f64,
    compiled_quirks: bool,
    intersection: i32,
    approach: i32,
) -> i32 {
    let Some((Some(map), _)) = lane_messages() else {
        return -1;
    };
    let rule = if compiled_quirks {
        LaneMatch::CompiledQuirks
    } else {
        LaneMatch::Documented
    };
    let p = Vec3::new(x, y, z);
    let hit = if intersection < 0 || approach < 0 {
        lanes::map_lane(&map, p, rule)
    } else {
        let Some(a) = map
            .intersections
            .get(intersection as usize)
            .and_then(|i| i.get(approach as usize))
        else {
            return -1;
        };
        lanes::approach_lane(a, p, rule).map(|(lane, distance)| LaneHit {
            intersection: intersection as usize,
            approach: approach as usize,
            lane,
            distance,
        })
    };
    let Some(h) = hit else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend([
            h.intersection as f64,
            h.approach as f64,
            h.lane as f64,
            h.distance,
        ]);
    });
    4
}

/// GetProximityToPointCloud on the (range, intensity) pairs in the data
/// buffer; NaN for an odd count.
#[no_mangle]
pub extern "C" fn syn_point_cloud_proximity(min_range: f64) -> f64 {
    DATA.with_borrow(|data| {
        let (pairs, []) = data.as_chunks::<2>() else {
            return f64::NAN;
        };
        // The pairs are read in place: the buffer can hold millions of them.
        lanes::proximity_to_pairs(pairs.iter().map(|&[r, i]| (r, i)), min_range)
    })
}

/// GetLaneColorFromMessage on the message in the input buffer: the color,
/// -2 when no lane matches (C++ returns RED) and -1 for a bad call.
#[no_mangle]
pub extern "C" fn syn_lane_color(intersection: i32, approach: i32, lane: i32) -> i32 {
    match lane_messages() {
        Some((_, Some(spat))) => {
            lanes::lane_color(&spat, intersection, approach, lane).map_or(-2, i32::from)
        }
        _ => -1,
    }
}

thread_local! {
    static FB_MANAGER: RefCell<FlatBuffersManager> = RefCell::new(FlatBuffersManager::new());
    /// Buffer bytes whose messages GetMessages holds.
    static FB_RECEIVED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// Buffer bytes whose messages the GetMessages list of the manager may hold.
const FB_RECEIVED_LIMIT: usize = crate::synchrono::messages::MAX_BYTES;

/// SynFlatBuffersManager call OP with its argument in the input buffer, which
/// takes the reply: 0 a new manager (the constructor); 1 AddMessage (one
/// envelope as JSON); 2 Finish (JSON `true` for the size prefix or `false`);
/// 3 Reset; 4 ToMessageBuffer (the bytes); 5 GetSize (the returned value,
/// no reply); 6 GetFlatBufferMessageList (JSON); 7 ProcessBuffer (the bytes
/// of a size-prefixed buffer; JSON of its messages, also appended to the
/// GetMessages list, which holds the messages of at most 2 MiB of
/// buffers); 8 GetMessages (JSON). JSON arguments are at most 1 MiB. Returns the reply length, or -1
/// for a refused call, which changes nothing.
#[no_mangle]
pub extern "C" fn syn_fb_call(op: u32) -> isize {
    let reply: Option<Vec<u8>> = FB_MANAGER.with_borrow_mut(|m| match op {
        0 => {
            *m = FlatBuffersManager::new();
            FB_RECEIVED.set(0);
            Some(Vec::new())
        }
        1 => {
            let message = input_json().as_ref().and_then(Envelope::from_json)?;
            m.add_message(&message).then(Vec::new)
        }
        2 => match input_json()? {
            Value::Bool(prefixed) => m.finish(prefixed).then(Vec::new),
            _ => None,
        },
        3 => {
            m.reset();
            Some(Vec::new())
        }
        4 => Some(m.to_message_buffer()),
        6 => Some(crate::synchrono::envelopes_to_json(m.flatbuffer_messages()).into_bytes()),
        7 => {
            let received = FB_RECEIVED.get() + INPUT.with_borrow(Vec::len);
            (received <= FB_RECEIVED_LIMIT).then_some(())?;
            let mut list = Vec::new();
            INPUT
                .with_borrow(|bytes| m.process_buffer(bytes, &mut list))
                .ok()?;
            FB_RECEIVED.set(received);
            let text = crate::synchrono::envelopes_to_json(&list).into_bytes();
            m.messages().extend(list);
            Some(text)
        }
        8 => Some(crate::synchrono::envelopes_to_json(m.messages()).into_bytes()),
        _ => None,
    });
    if op == 5 {
        return FB_MANAGER.with_borrow(|m| m.size() as isize);
    }
    let Some(reply) = reply else {
        return -1;
    };
    let n = reply.len();
    INPUT.with(|slot| slot.replace(reply));
    n as isize
}

/// The packet in the input buffer becomes its JSON text (see
/// `synchrono::messages_json`). Returns the byte count, or 0 for a bad packet.
/// COMPILED_QUIRKS 1 refuses a top-level Approach state as the C++ factory
/// does; any other value but 0 is refused.
#[no_mangle]
pub extern "C" fn syn_messages_to_json(compiled_quirks: u32) -> usize {
    if compiled_quirks > 1 {
        return 0;
    }
    let Some(text) = INPUT.with_borrow(|bytes| {
        let list =
            crate::synchrono::messages::decode_buffer_with(bytes, compiled_quirks == 1).ok()?;
        Some(crate::synchrono::envelopes_to_json(&list))
    }) else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

/// SetZombieVisualizationFilesFromJSON of a wheeled or tracked description:
/// the input buffer holds JSON `{ message, text }` with the vehicle JSON text,
/// and takes the JSON of the filled message. Returns the byte count, or 0.
#[no_mangle]
pub extern "C" fn syn_message_zombie_files() -> usize {
    let filled = input_json().and_then(|v| {
        let mut e = Envelope::from_json(v.get("message")?)?;
        let text = v.get("text")?.as_str()?;
        let ok = match &mut e.payload {
            Payload::WheeledDescription(d) => d.set_zombie_visualization_files_from_json(text),
            Payload::TrackedDescription(d) => d.set_zombie_visualization_files_from_json(text),
            _ => false,
        };
        ok.then(|| e.to_json().to_text())
    });
    let Some(text) = filled else {
        return 0;
    };
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

/// SynMessage::GetMessageType of the envelope (JSON) in the input buffer:
/// the SynFlatBuffers::Type that the factory gives a decoded message, or -1.
#[no_mangle]
pub extern "C" fn syn_message_type() -> i32 {
    input_json()
        .as_ref()
        .and_then(Envelope::from_json)
        .map_or(-1, |e| i32::from(e.payload.message_type()))
}

/// `SetMessageType` of the envelope (JSON) in the input buffer, after a decoder with `decoded` or a constructor, unless
/// `set` is negative. The type in the low byte, and in the next one the quit flag that the manager reads: 0 none, 1 clear,
/// 2 set. -1 for another type or no message.
#[no_mangle]
pub extern "C" fn syn_message_set_type(decoded: bool, set: i32) -> i32 {
    let typed = input_json()
        .as_ref()
        .and_then(Envelope::from_json)
        .and_then(|e| {
            let mut message = match decoded {
                true => TypedMessage::decoded(e),
                false => TypedMessage::new(e),
            };
            (set < 0 || u8::try_from(set).is_ok_and(|t| message.set_message_type(t)))
                .then_some(message)
        });
    typed.map_or(-1, |m| {
        let quit = m.quit().map_or(0, |quit| 1 + i32::from(quit));
        i32::from(m.message_type()) | quit << 8
    })
}

/// The packet in the input buffer as a SynMessageMap in JSON, `{ node: {
/// agent: message } }` (see `synchrono::messages::message_map`), the input
/// buffer taking the text. COMPILED_QUIRKS as `syn_messages_to_json`. Returns
/// the byte count, or 0 for a bad packet.
#[no_mangle]
pub extern "C" fn syn_messages_map(compiled_quirks: u32) -> usize {
    if compiled_quirks > 1 {
        return 0;
    }
    let Some(map) = INPUT.with_borrow(|bytes| {
        let list =
            crate::synchrono::messages::decode_buffer_with(bytes, compiled_quirks == 1).ok()?;
        Some(crate::synchrono::messages::message_map(&list))
    }) else {
        return 0;
    };
    let nodes: Vec<(String, Value)> = map
        .iter()
        .map(|(node, agents)| {
            let agents: Vec<(String, Value)> = agents
                .iter()
                .map(|(a, e)| (a.to_string(), e.to_json()))
                .collect();
            (
                node.to_string(),
                Value::object(
                    agents
                        .iter()
                        .map(|(k, v)| (k.as_str(), v.clone()))
                        .collect(),
                ),
            )
        })
        .collect();
    let text =
        Value::object(nodes.iter().map(|(k, v)| (k.as_str(), v.clone())).collect()).to_text();
    let n = text.len();
    INPUT.with(|slot| slot.replace(text.into_bytes()));
    n
}

/// The JSON text in the input buffer becomes a size-prefixed packet. Returns
/// the byte count, or 0 for text that is not a valid list of messages.
#[no_mangle]
pub extern "C" fn syn_messages_from_json() -> usize {
    let Some(packet) = INPUT.with_borrow(|bytes| {
        let list = crate::synchrono::envelopes_from_json(std::str::from_utf8(bytes).ok()?)?;
        crate::synchrono::messages::encode_buffer(&list)
    }) else {
        return 0;
    };
    let n = packet.len();
    INPUT.with(|slot| slot.replace(packet));
    n
}
