//! Wasm exports of [crate::net::Node]: a table of nodes that JavaScript drives
//! with frames and a clock. Input goes through the shared INPUT buffer
//! (`input_buffer`) and output comes back in the same buffer (`net_bytes`).
//! The JavaScript side (web/chrono-net.mjs) moves frames between a node and a
//! Web Worker port, a WebSocket relay or a WebRTC data channel.
use super::geometry::INPUT;
use crate::net::{Channel, Config, Event, NetError, Node, Qos};
use std::cell::RefCell;

const MAX_NODES: usize = 64;

/// Largest channel capacity of a node in Wasm, in each direction, and its
/// default: the waiting frames and samples stay inside the Wasm memory, and
/// a poll copies them once more.
pub const WASM_CAPACITY: usize = 24 << 20;

thread_local! {
    static NODES: RefCell<Vec<Option<Node>>> = const { RefCell::new(Vec::new()) };
}

fn code(e: NetError) -> i32 {
    -match e {
        NetError::Frame => 1,
        NetError::TooLarge => 2,
        NetError::Protocol => 3,
        NetError::UnknownPeer => 4,
        NetError::NotAdmitted => 5,
        NetError::NotReady => 6,
        NetError::Busy => 7,
        NetError::Joining => 8,
        NetError::Closed => 9,
        NetError::Timeout => 10,
    }
}

pub(super) fn with<T>(id: u32, f: impl FnOnce(&mut Node) -> T) -> Option<T> {
    NODES.with_borrow_mut(|nodes| nodes.get_mut(id.checked_sub(1)? as usize)?.as_mut().map(f))
}

fn input<T>(f: impl FnOnce(&[u8]) -> T) -> T {
    INPUT.with_borrow(|bytes| f(bytes))
}

fn output(bytes: Vec<u8>) -> usize {
    let len = bytes.len();
    INPUT.with(|slot| slot.replace(bytes));
    len
}

/// Create a node. INPUT holds the founders as little-endian u32 values.
/// Zero for a time keeps its default. Returns the node id, or 0.
#[no_mangle]
pub extern "C" fn net_open(rank: u32, keepalive_ms: u32, timeout_ms: u32, max_frame: u32) -> u32 {
    let founders: Vec<u32> = input(|b| {
        b.as_chunks::<4>()
            .0
            .iter()
            .map(|c| u32::from_le_bytes(*c))
            .collect()
    });
    let mut config = Config::new(rank, founders);
    config.out_capacity = WASM_CAPACITY;
    config.in_capacity = WASM_CAPACITY;
    if keepalive_ms > 0 {
        config.keepalive_ms = keepalive_ms.into();
    }
    if timeout_ms > 0 {
        config.timeout_ms = timeout_ms.into();
    }
    if max_frame > 0 {
        config.max_frame = max_frame as usize;
    }
    let Some(node) = Node::new(config) else {
        return 0;
    };
    NODES.with_borrow_mut(|nodes| {
        let slot = match nodes.iter().position(Option::is_none) {
            Some(i) => i,
            None if nodes.len() < MAX_NODES => {
                nodes.push(None);
                nodes.len() - 1
            }
            None => return 0,
        };
        nodes[slot] = Some(node);
        slot as u32 + 1
    })
}

#[no_mangle]
pub extern "C" fn net_close(id: u32) {
    NODES.with_borrow_mut(|nodes| {
        if let Some(slot) = id.checked_sub(1).and_then(|i| nodes.get_mut(i as usize)) {
            *slot = None;
        }
    });
}

#[no_mangle]
pub extern "C" fn net_bytes() -> *const u8 {
    INPUT.with_borrow(|data| data.as_ptr())
}

#[no_mangle]
pub extern "C" fn net_peer_up(id: u32, peer: u32, now: f64) -> bool {
    with(id, |n| n.peer_up(peer, now as u64)).is_some()
}

#[no_mangle]
pub extern "C" fn net_peer_down(id: u32, peer: u32, now: f64) -> bool {
    with(id, |n| n.peer_down(peer, now as u64)).is_some()
}

/// A frame from `from`; the frame is in INPUT. Returns 0 or a negative error code.
#[no_mangle]
pub extern "C" fn net_frame(id: u32, from: u32, now: f64) -> i32 {
    let result = with(id, |n| input(|b| n.handle(from, b, now as u64)));
    match result {
        Some(Ok(())) => 0,
        Some(Err(e)) => code(e),
        None => code(NetError::Closed),
    }
}

#[no_mangle]
pub extern "C" fn net_tick(id: u32, now: f64) -> bool {
    with(id, |n| n.tick(now as u64)).is_some()
}

#[no_mangle]
pub extern "C" fn net_join(id: u32) -> bool {
    with(id, Node::join).is_some()
}

#[no_mangle]
pub extern "C" fn net_admitted(id: u32) -> bool {
    with(id, |n| n.admitted()).unwrap_or(false)
}

/// The next frame to send: `[to u32][channel u8][bytes]` in INPUT. Returns its
/// length, or 0 when nothing waits.
#[no_mangle]
pub extern "C" fn net_transmit(id: u32) -> usize {
    let Some(Some(t)) = with(id, Node::poll_transmit) else {
        return 0;
    };
    let mut out = t.to.to_le_bytes().to_vec();
    out.push(u8::from(t.channel == Channel::BestEffort));
    out.extend(t.bytes);
    output(out)
}

/// The next peer whose connection the node wants closed, or -1.
#[no_mangle]
pub extern "C" fn net_next_close(id: u32) -> f64 {
    with(id, Node::poll_close).flatten().map_or(-1., f64::from)
}

/// The next event in INPUT, or 0. Kinds: 0 peer joined `[peer]`, 1 peer left
/// `[peer]`, 2 admitted, 3 message `[from][bytes]`, 4 topic
/// `[from][flags u8: reliable 1, latched 2][depth u16][topic len u16][type len u16][topic][type][bytes]`.
#[no_mangle]
pub extern "C" fn net_event(id: u32) -> usize {
    let Some(Some(event)) = with(id, Node::poll_event) else {
        return 0;
    };
    let mut out = Vec::new();
    match event {
        Event::PeerJoined(p) => {
            out.push(0);
            out.extend(p.to_le_bytes());
        }
        Event::PeerLeft(p) => {
            out.push(1);
            out.extend(p.to_le_bytes());
        }
        Event::Admitted => out.push(2),
        Event::Message { from, bytes } => {
            out.push(3);
            out.extend(from.to_le_bytes());
            out.extend(bytes);
        }
        Event::Topic(s) => {
            out.push(4);
            out.extend(s.from.to_le_bytes());
            out.push(u8::from(s.qos.reliable) | u8::from(s.qos.latched) << 1);
            out.extend(s.qos.depth.to_le_bytes());
            out.extend((s.topic.len() as u16).to_le_bytes());
            out.extend((s.type_name.len() as u16).to_le_bytes());
            out.extend(s.topic.as_bytes());
            out.extend(s.type_name.as_bytes());
            out.extend(s.bytes);
        }
    }
    output(out)
}

/// Start a round with the payload in INPUT. Returns the round index or a negative error code.
#[no_mangle]
pub extern "C" fn net_start_round(id: u32) -> f64 {
    match with(id, |n| input(|b| n.start_round(b))) {
        Some(Ok(index)) => index as f64,
        Some(Err(e)) => f64::from(code(e)),
        None => f64::from(code(NetError::Closed)),
    }
}

/// A finished round in INPUT: `[index u64][count u32]` and for each packet
/// `[rank u32][len u32][bytes]`. Returns the length, or 0.
#[no_mangle]
pub extern "C" fn net_round(id: u32) -> usize {
    let Some(Some(round)) = with(id, Node::poll_round) else {
        return 0;
    };
    let mut out = round.index.to_le_bytes().to_vec();
    out.extend((round.packets.len() as u32).to_le_bytes());
    for (rank, bytes) in round.packets {
        out.extend(rank.to_le_bytes());
        out.extend((bytes.len() as u32).to_le_bytes());
        out.extend(bytes);
    }
    output(out)
}

/// Send the message in INPUT to one peer. Returns 0 or a negative error code.
#[no_mangle]
pub extern "C" fn net_send(id: u32, to: u32) -> i32 {
    match with(id, |n| input(|b| n.send(to, b))) {
        Some(Ok(())) => 0,
        Some(Err(e)) => code(e),
        None => code(NetError::Closed),
    }
}

/// Send the message in INPUT to every peer. Returns the peer count or a negative error code.
#[no_mangle]
pub extern "C" fn net_broadcast(id: u32) -> i32 {
    match with(id, |n| input(|b| n.broadcast(b))) {
        Some(Ok(count)) => count as i32,
        Some(Err(e)) => code(e),
        None => code(NetError::Closed),
    }
}

/// Publish on a topic. INPUT: `[topic len u16][type len u16][topic][type][bytes]`.
/// `flags`: reliable 1, latched 2. Returns the subscriber count or a negative error code.
#[no_mangle]
pub extern "C" fn net_publish(id: u32, flags: u32, depth: u32) -> i32 {
    let qos = Qos {
        reliable: flags & 1 != 0,
        latched: flags & 2 != 0,
        depth: depth.min(u32::from(u16::MAX)) as u16,
    };
    let result = with(id, |n| {
        input(|b| {
            let lens = (b.get(..2)?, b.get(2..4)?);
            let topic_len = usize::from(u16::from_le_bytes([lens.0[0], lens.0[1]]));
            let type_len = usize::from(u16::from_le_bytes([lens.1[0], lens.1[1]]));
            let topic = std::str::from_utf8(b.get(4..4 + topic_len)?).ok()?;
            let type_name =
                std::str::from_utf8(b.get(4 + topic_len..4 + topic_len + type_len)?).ok()?;
            let payload = b.get(4 + topic_len + type_len..)?;
            Some(n.publish(topic, type_name, qos, payload))
        })
    });
    match result {
        Some(Some(Ok(count))) => count as i32,
        Some(Some(Err(e))) => code(e),
        Some(None) => code(NetError::Frame),
        None => code(NetError::Closed),
    }
}

/// Subscribe to the topic in INPUT (UTF-8) with a queue depth.
#[no_mangle]
pub extern "C" fn net_subscribe(id: u32, depth: u32) -> i32 {
    let depth = depth.min(u32::from(u16::MAX)) as u16;
    let result = with(id, |n| {
        input(|b| std::str::from_utf8(b).ok().map(|t| n.subscribe(t, depth)))
    });
    match result {
        Some(Some(Ok(()))) => 0,
        Some(Some(Err(e))) => code(e),
        Some(None) => code(NetError::Frame),
        None => code(NetError::Closed),
    }
}

#[no_mangle]
pub extern "C" fn net_unsubscribe(id: u32) -> bool {
    with(id, |n| {
        input(|b| std::str::from_utf8(b).map(|t| n.unsubscribe(t)).is_ok())
    })
    .unwrap_or(false)
}

/// Subscribers of the topic in INPUT, or -1.
#[no_mangle]
pub extern "C" fn net_subscribers(id: u32) -> i32 {
    with(id, |n| {
        input(|b| {
            std::str::from_utf8(b)
                .ok()
                .map(|t| n.subscriber_count(t) as i32)
        })
    })
    .flatten()
    .unwrap_or(-1)
}

/// The members of the group (kind 0) or the connected peers (kind 1) as u32 values in INPUT.
#[no_mangle]
pub extern "C" fn net_list(id: u32, kind: u32) -> usize {
    let list = with(id, |n| if kind == 0 { n.members() } else { n.peers() }).unwrap_or_default();
    output(list.into_iter().flat_map(u32::to_le_bytes).collect())
}

#[no_mangle]
pub extern "C" fn net_dropped(id: u32) -> f64 {
    with(id, |n| n.dropped() as f64).unwrap_or(-1.)
}

/// Node::set_channel_capacity (ChROSBridge::SetChannelCapacity) in bytes,
/// each at most [WASM_CAPACITY]. Returns 0, or the negative error code with
/// the limits unchanged.
#[no_mangle]
pub extern "C" fn net_set_capacity(id: u32, sim_to_node: f64, node_to_sim: f64) -> i32 {
    let limit = |v: f64| (v >= 0. && v <= WASM_CAPACITY as f64).then_some(v as usize);
    let (Some(out), Some(inbound)) = (limit(sim_to_node), limit(node_to_sim)) else {
        return code(NetError::TooLarge);
    };
    match with(id, |n| n.set_channel_capacity(out, inbound)) {
        Some(Ok(())) => 0,
        Some(Err(e)) => code(e),
        None => code(NetError::Closed),
    }
}

/// Node::channel_capacity: sim to node (which 0) or node to sim (1), or -1.
#[no_mangle]
pub extern "C" fn net_capacity(id: u32, which: u32) -> f64 {
    with(id, |n| {
        let (out, inbound) = n.channel_capacity();
        (if which == 0 { out } else { inbound }) as f64
    })
    .unwrap_or(-1.)
}
