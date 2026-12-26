//! SynChronoManager for a page: the host moves the packets, so each exchange
//! is a call for the packet of this node and a call with the packets of the
//! others. One manager per instance.
use super::geometry::INPUT;
use super::synchrono::{
    agent_step, input_json, key_json, zombies_json, WasmAgent, MAX_AGENTS, MAX_CALL_JSON,
};
use crate::json::Value;
use crate::synchrono::{
    manager::{Communicator, ManagerError, SynChronoManager, Zombie, ZombieBudget},
    messages::{
        agent_table, decode_plain_buffer, AgentKey, Envelope, NodeLevel, WheeledDescription,
    },
    schema::{verify_buffer, verify_types, SchemaEnum},
};
use std::cell::RefCell;
use std::rc::Rc;

/// Marks that the host has a communicator; the host does its exchanges.
struct Host;

impl Communicator for Host {
    fn synchronize(&mut self, _packet: &[u8]) -> Result<Vec<Vec<u8>>, ManagerError> {
        Err(ManagerError::NoCommunicator)
    }
}

struct Node {
    manager: SynChronoManager<Host>,
    /// The agents of the manager with their reserved bytes.
    agents: Vec<(Rc<RefCell<WasmAgent>>, usize)>,
    /// The JSON bytes of the messages added since the last exchange.
    added: usize,
    /// The bytes that Initialize left for the next Synchronize, and those of
    /// them that `compiled_quirks` hands over again at each Initialize.
    waiting: usize,
    repeated: usize,
    compiled_quirks: bool,
    /// The exchange whose packets are awaited.
    pending: Option<u32>,
}

/// The reserved bytes of all agents, which leaves room for an exchange.
const BUDGET: usize = 36 << 20;
/// The bytes of all packets of one exchange.
const MAX_EXCHANGE: usize = 4 << 20;
/// Nodes of one exchange.
const MAX_NODES: u32 = 256;

thread_local! {
    static NODE: RefCell<Option<Node>> = const { RefCell::new(None) };
}

fn put(bytes: Vec<u8>) -> isize {
    let n = bytes.len();
    INPUT.with(|slot| slot.replace(bytes));
    n as isize
}

/// A manager for node NODE_ID of NUM_NODES, in place of the one before.
/// COMPILED_QUIRKS delivers the messages of the first exchange twice. False,
/// with the manager kept, for a node id that is negative or more than 256
/// nodes.
#[no_mangle]
pub extern "C" fn syn_manager_open(node_id: i32, num_nodes: i32, compiled_quirks: bool) -> bool {
    if node_id < 0 || !(1..=MAX_NODES as i32).contains(&num_nodes) {
        return false;
    }
    let mut manager = SynChronoManager::new(node_id, num_nodes, None);
    manager.set_compiled_quirks(compiled_quirks);
    NODE.with(|slot| {
        slot.replace(Some(Node {
            manager,
            agents: Vec::new(),
            added: 0,
            waiting: 0,
            repeated: 0,
            compiled_quirks,
            pending: None,
        }))
    });
    true
}

/// A call OP with its JSON argument in the input buffer, which takes the JSON
/// reply. Returns the reply length, or -1 for a refused call, which changes
/// nothing.
///
/// 0 the manager: `{ nodeId, numNodes, heartbeat, isOk, initialized,
/// communicatorInitialized, nextSync, skipped, agents, zombies, last, total }`
/// (the keys of the agents and of the zombies; the times of PrintStepStatistics
/// in seconds); 1 AddAgent (a description envelope or `"scm"`): its key, or
/// `false` after Initialize; 2 AddZombie (a description envelope whose source
/// is the key): `false` after Initialize; 3 SetHeartbeat (s); 4
/// SetCommunicator: `false` after Initialize; 5 UpdateAgents; 6
/// AddIncomingMessages (a list of envelopes); 7 the zombies, as
/// `syn_zombies_json`; 8 a call on an agent `[index, op, argument]` of
/// `syn_agent_call`, without SetKey and close; 9 the times of an exchange
/// `[update, gather, communication, processing]` in seconds; 10 the text of
/// PrintStepStatistics; 11 message INDEX of those that the last exchange
/// delivered to every agent, or `null` past the last one.
#[no_mangle]
pub extern "C" fn syn_manager_call(op: u32) -> isize {
    let arg = if matches!(op, 0 | 4 | 5 | 7 | 10) {
        Value::Null
    } else {
        match input_json() {
            Some(arg) => arg,
            None => return -1,
        }
    };
    NODE.with_borrow_mut(|slot| call(slot.as_mut()?, op, arg))
        .map_or(-1, |reply| put(reply.to_text().into_bytes()))
}

fn call(node: &mut Node, op: u32, arg: Value) -> Option<Value> {
    let m = &mut node.manager;
    Some(match op {
        0 => {
            let statistics = *m.statistics();
            let keys = |list: Vec<AgentKey>| Value::Array(list.into_iter().map(key_json).collect());
            let times = |t: [f64; 4]| Value::Array(t.iter().map(|&t| Value::Float(t)).collect());
            Value::object(vec![
                ("nodeId", Value::Float(m.node_id().into())),
                ("numNodes", Value::Float(m.num_nodes().into())),
                ("heartbeat", Value::Float(m.heartbeat())),
                ("isOk", Value::Bool(m.is_ok())),
                ("initialized", Value::Bool(m.is_initialized())),
                (
                    "communicatorInitialized",
                    Value::Bool(m.is_communicator_initialized()),
                ),
                ("nextSync", Value::Float(m.next_sync())),
                ("skipped", Value::Float(m.skipped() as f64)),
                ("agents", keys(m.agents().iter().map(|(k, _)| *k).collect())),
                ("zombies", keys(m.zombies().iter().map(|z| z.key).collect())),
                ("last", times(statistics.last)),
                ("total", times(statistics.total)),
            ])
        }
        1 => {
            let description = match &arg {
                Value::Str(kind) if kind == "scm" => None,
                v => Some(Envelope::from_json(v)?.payload),
            };
            let agent = WasmAgent::open(description)?;
            let cost = agent.reserved();
            let used: usize = node.agents.iter().map(|(_, c)| c).sum();
            (node.agents.len() < MAX_AGENTS && used + cost <= BUDGET).then_some(())?;
            let agent = Rc::new(RefCell::new(agent));
            match m.add_agent(Box::new(agent.clone())) {
                Some(key) => {
                    node.agents.push((agent, cost));
                    key_json(key)
                }
                None => Value::Bool(false),
            }
        }
        2 => {
            let mut used = ZombieBudget::of(m.zombies());
            let zombie = Zombie::create_within(&Envelope::from_json(&arg)?, &mut used).ok()?;
            Value::Bool(m.add_zombie(zombie))
        }
        3 => {
            let heartbeat = arg.as_f64()?;
            (heartbeat.is_finite() && heartbeat >= 0.).then_some(())?;
            m.set_heartbeat(heartbeat);
            Value::Null
        }
        4 => Value::Bool(m.set_communicator(Host)),
        5 => {
            m.update_agents();
            Value::Null
        }
        6 => {
            let bytes = INPUT.with_borrow(Vec::len);
            (node.added + bytes <= MAX_CALL_JSON).then_some(())?;
            let list = arg.as_array()?.iter().map(Envelope::from_json);
            m.add_incoming_messages(list.collect::<Option<_>>()?);
            node.added += bytes;
            Value::Null
        }
        7 => zombies_json(m.zombies()),
        8 => {
            let Value::Array(mut parts) = arg else {
                return None;
            };
            let (argument, op) = (parts.pop()?, parts.pop()?.as_i64()?);
            let index = usize::try_from(parts.pop()?.as_i64()?).ok()?;
            let op = u32::try_from(op).ok()?;
            (parts.is_empty() && !matches!(op, 1 | 13)).then_some(())?;
            let used: usize = node.agents.iter().map(|(_, c)| c).sum();
            let (agent, cost) = node.agents.get_mut(index)?;
            let reply = agent_step(op, &mut agent.borrow_mut(), cost, BUDGET - used, argument)?;
            *cost = agent.borrow().reserved();
            reply
        }
        9 => {
            let times: Vec<f64> = (arg.as_array()?.iter())
                .map(Value::as_f64)
                .collect::<Option<_>>()?;
            m.record_times(times.try_into().ok()?).then_some(())?;
            Value::Null
        }
        10 => Value::Str(m.statistics().text()),
        11 => {
            let index = usize::try_from(arg.as_i64()?).ok()?;
            (m.delivered().get(index)).map_or(Value::Null, Envelope::to_json)
        }
        _ => return None,
    })
}

/// Whether the exchange at TIME (s) is due: a heartbeat has passed and the
/// manager has a communicator.
#[no_mangle]
pub extern "C" fn syn_manager_due(time: f64) -> bool {
    time.is_finite()
        && NODE.with_borrow(|slot| slot.as_ref().is_some_and(|n| n.manager.is_due(time)))
}

/// The packet of this node for an exchange: KIND 0 Initialize, 1 Synchronize,
/// 2 QuitSimulation. Returns its length in the input buffer (0 for no
/// message), or -1 without a communicator, for a quit after a quit, or for
/// messages past 2 MiB. As GatherMessages, a Synchronize packet, a refused one
/// too, takes the changes that the SCM agents had recorded.
#[no_mangle]
pub extern "C" fn syn_manager_packet(kind: u32) -> isize {
    NODE.with_borrow_mut(|slot| {
        let node = slot.as_mut()?;
        let m = &mut node.manager;
        m.is_due(f64::INFINITY).then_some(())?;
        let packet = match kind {
            0 => m.description_packet().ok()?,
            1 => m.state_packet().ok()?,
            2 => m.quit_packet().ok()??,
            _ => return None,
        };
        node.pending = Some(kind);
        Some(packet)
    })
    .map_or(-1, put)
}

/// The packets of the other nodes for the exchange KIND of
/// `syn_manager_packet`, in rank order in the input buffer: for each its
/// length (u32, little endian) and its bytes. Returns the zombie count, or -1
/// with the manager unchanged for another exchange, a bad packet, more than
/// 256 packets or more than 4 MiB, for a repeated Initialize together with
/// what the earlier ones left for the next Synchronize.
#[no_mangle]
pub extern "C" fn syn_manager_deliver(kind: u32) -> i32 {
    let packets = INPUT.with_borrow(|bytes| {
        (bytes.len() <= MAX_EXCHANGE).then_some(())?;
        let (mut rest, mut packets) = (bytes.as_slice(), Vec::new());
        while !rest.is_empty() {
            let (size, tail) = rest.split_first_chunk::<4>()?;
            let (packet, tail) = tail.split_at_checked(u32::from_le_bytes(*size) as usize)?;
            (packets.len() < MAX_NODES as usize).then_some(())?;
            packets.push(packet.to_vec());
            rest = tail;
        }
        Some(packets)
    });
    let zombies = packets.and_then(|packets| {
        NODE.with_borrow_mut(|slot| {
            let node = slot.as_mut()?;
            (node.pending == Some(kind)).then_some(())?;
            let m = &mut node.manager;
            match kind {
                0 => {
                    let bytes = node.added + packets.iter().map(Vec::len).sum::<usize>();
                    let repeated = node.repeated + bytes;
                    let waiting = node.waiting + repeated;
                    (node.waiting == 0 || waiting <= MAX_EXCHANGE).then_some(())?;
                    m.finish_initialize(&packets).ok()?;
                    node.waiting = waiting;
                    if node.compiled_quirks {
                        node.repeated = repeated;
                    }
                }
                1 => {
                    m.finish_synchronize(&packets).ok()?;
                    (node.waiting, node.repeated) = (0, 0);
                }
                // QuitSimulation does not read what the other nodes send.
                _ => m.finish_quit(),
            }
            if kind < 2 {
                node.added = 0;
            }
            node.pending = None;
            i32::try_from(m.zombies().len()).ok()
        })
    });
    zombies.unwrap_or(-1)
}

/// The enumerations of the schema as JSON in the input buffer: `{ message,
/// agent, terrain, color }`, each the names of the values from 0, and the
/// defaults `{ nodeLevel, wheels }` of a node level and of the wheel count.
/// Returns the length.
#[no_mangle]
pub extern "C" fn syn_schema() -> usize {
    let names = |e: SchemaEnum| {
        Value::Array(
            e.values()
                .map(|v| Value::Str(e.name(v).to_owned()))
                .collect(),
        )
    };
    let level = NodeLevel::default();
    let text = Value::object(vec![
        ("message", names(SchemaEnum::Message)),
        ("agent", names(SchemaEnum::Agent)),
        ("terrain", names(SchemaEnum::Terrain)),
        ("color", names(SchemaEnum::Color)),
        (
            "nodeLevel",
            Value::Array(vec![
                Value::Float(level.x.into()),
                Value::Float(level.y.into()),
                Value::Float(level.level),
            ]),
        ),
        (
            "wheels",
            Value::Float(WheeledDescription::default().num_wheels.into()),
        ),
    ])
    .to_text();
    put(text.into_bytes()) as usize
}

/// The check of the buffer in the input buffer: WHAT 0
/// VerifySizePrefixedBufferBuffer, 1 VerifyBufferBuffer, 2, 3 and 4
/// VerifyTypeVector of the message, agent and terrain union.
#[no_mangle]
pub extern "C" fn syn_schema_verify(what: u32) -> bool {
    INPUT.with_borrow(|bytes| match what {
        0 | 1 => verify_buffer(bytes, what == 0),
        2 => verify_types(bytes, SchemaEnum::Message),
        3 => verify_types(bytes, SchemaEnum::Agent),
        4 => verify_types(bytes, SchemaEnum::Terrain),
        _ => false,
    })
}

/// The packet without a size in the input buffer (GetBuffer) as JSON. Returns
/// the length, or 0 for a bad packet.
#[no_mangle]
pub extern "C" fn syn_plain_to_json() -> usize {
    match INPUT.with_borrow(|bytes| decode_plain_buffer(bytes)) {
        Ok(list) => put(crate::synchrono::envelopes_to_json(&list).into_bytes()) as usize,
        Err(_) => 0,
    }
}

/// `message_as_*` and `description_as_*` of message INDEX of the packet in the
/// input buffer: the envelope of the table in the union of an Agent State or
/// Description, with its type in the union, as JSON `{ type, message }`.
/// Returns the length, or 0.
#[no_mangle]
pub extern "C" fn syn_agent_table(index: usize) -> usize {
    match INPUT.with_borrow(|bytes| agent_table(bytes, index)) {
        Ok(payload) => {
            let kind = payload.agent_type();
            let message = Envelope {
                source: AgentKey::default(),
                destination: AgentKey::default(),
                payload,
            };
            let reply = Value::object(vec![
                ("type", Value::Float(kind.into())),
                ("message", message.to_json()),
            ]);
            put(reply.to_text().into_bytes()) as usize
        }
        Err(_) => 0,
    }
}
