//! Size-prefixed broadcast subset of SynFlatBuffers.fbs, Agent.fbs,
//! Utils.fbs and Simulation.fbs. The wire format uses little-endian
//! offsets, signed quaternion derivatives and inline int32 agent keys.
use super::{valid_source, MovingFrame, VehicleState};
use crate::{
    math::{Frame, Quat, Vec3},
    quaternion_rate::QuaternionRate,
};
use std::collections::BTreeMap;

const MAX_BYTES: usize = 2 * 1024 * 1024;
const MAX_MESSAGES: usize = 512;
const MAX_FRAMES: usize = 4096;
const AGENT_STATE: u8 = 1;
const WHEELED_STATE: u8 = 1;
const SIMULATION_STATE: u8 = 7;
const BROADCAST: [u32; 2] = [u32::MAX; 2];

#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    Wheeled(VehicleState),
    Quit,
}

// Build forward, patching relative offsets after appending each child.
// Vtables are local to their objects. The reader also supports shared
// vtables before or after the object, as emitted by FlatBufferBuilder.
struct Writer(Vec<u8>);

impl Writer {
    fn pad(&mut self) {
        self.0.resize(self.0.len().next_multiple_of(8), 0);
    }
    fn put(&mut self, at: usize, n: u32) {
        self.0[at..at + 4].copy_from_slice(&n.to_le_bytes());
    }
    fn link(&mut self, at: usize, target: usize) {
        self.put(at, (target - at) as u32);
    }
    fn table(&mut self, at: usize, fields: &[u16], size: u16) -> usize {
        let vt = self.0.len();
        let length = 4 + fields.len() as u16 * 2;
        for v in [length, size].iter().chain(fields) {
            self.0.extend(v.to_le_bytes());
        }
        self.pad();
        let pos = self.0.len();
        self.0.resize(pos + usize::from(size), 0);
        self.put(pos, (pos - vt) as u32);
        self.link(at, pos);
        pos
    }
    fn vector(&mut self, at: usize, len: usize) -> usize {
        let pos = self.0.len();
        self.0.extend((len as u32).to_le_bytes());
        self.0.resize(pos + 4 + 4 * len, 0);
        self.link(at, pos);
        pos + 4
    }
    fn double(&mut self, at: usize, value: f64) {
        self.0[at..at + 8].copy_from_slice(&value.to_le_bytes());
    }
    fn pose(&mut self, at: usize, f: &MovingFrame) -> Option<()> {
        if !f.is_finite() {
            return None;
        }
        let rate = f.quaternion_rate()?;
        let p = self.table(at, &[4, 8, 12, 16, 20, 24], 28);
        for (i, (v, q)) in [
            (f.frame.position, rate.rotation()),
            (f.velocity, rate.dt()),
            (f.acceleration, rate.dt2()),
        ]
        .into_iter()
        .enumerate()
        {
            let vec = self.table(p + 4 + i * 8, &[8, 16, 24], 32);
            for (j, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                self.double(vec + 8 + j * 8, x);
            }
            let quat = self.table(p + 8 + i * 8, &[8, 16, 24, 32], 40);
            for (j, x) in [q.w, q.x, q.y, q.z].into_iter().enumerate() {
                self.double(quat + 8 + j * 8, x);
            }
        }
        Some(())
    }
}

/// Serialize an ordered batch of broadcasts, including an empty heartbeat.
/// Limit each packet to 512 messages and 4096 total chassis and wheel frames.
pub fn encode_messages(messages: &[Message]) -> Option<Vec<u8>> {
    if messages.len() > MAX_MESSAGES {
        return None;
    }
    let mut out = Writer(vec![0; 8]);
    let root = out.table(4, &[4], 8);
    let list = out.vector(root + 4, messages.len());
    let mut frames = 0;
    for (i, m) in messages.iter().enumerate() {
        let p = out.table(list + i * 4, &[4, 8, 12, 20], 28);
        let source = match m {
            Message::Quit => {
                out.0[p + 4] = SIMULATION_STATE;
                let sim = out.table(p + 8, &[4], 8);
                out.0[sim + 4] = 1;
                BROADCAST
            }
            Message::Wheeled(s) => {
                if !valid_source(s.source)
                    || !s.time.is_finite()
                    || s.time < 0.
                    || !(1..=256).contains(&s.wheels.len())
                {
                    return None;
                }
                frames += 1 + s.wheels.len();
                if frames > MAX_FRAMES {
                    return None;
                }
                out.0[p + 4] = AGENT_STATE;
                let agent = out.table(p + 8, &[4, 8], 12);
                out.0[agent + 4] = WHEELED_STATE;
                let state = out.table(agent + 8, &[8, 16, 20], 24);
                out.double(state + 8, s.time);
                out.pose(state + 16, &s.chassis)?;
                let wheels = out.vector(state + 20, s.wheels.len());
                for (j, w) in s.wheels.iter().enumerate() {
                    out.pose(wheels + 4 * j, w)?;
                }
                s.source
            }
        };
        for (i, id) in source.into_iter().chain(BROADCAST).enumerate() {
            out.put(p + 12 + 4 * i, id);
        }
    }
    out.pad();
    out.put(0, (out.0.len() - 4) as u32);
    (out.0.len() <= MAX_BYTES).then_some(out.0)
}

fn bytes<const N: usize>(buffer: &[u8], at: usize) -> Option<[u8; N]> {
    buffer.get(at..)?.get(..N)?.try_into().ok()
}

fn offset(buffer: &[u8], at: usize) -> Option<usize> {
    let delta = u32::from_le_bytes(bytes(buffer, at)?) as usize;
    let pos = at.checked_add(delta)?;
    (delta >= 4 && pos.is_multiple_of(4) && pos < buffer.len()).then_some(pos)
}

struct Table<'a> {
    data: &'a [u8],
    at: usize,
    size: usize,
    fields: &'a [u8],
}

impl<'a> Table<'a> {
    fn read(data: &'a [u8], link: usize) -> Option<Self> {
        let at = offset(data, link)?;
        let distance = i32::from_le_bytes(bytes(data, at)?);
        let vt = usize::try_from(at as i64 - i64::from(distance)).ok()?;
        let len = usize::from(u16::from_le_bytes(bytes(data, vt)?));
        let size = usize::from(u16::from_le_bytes(bytes(data, vt + 2)?));
        if !vt.is_multiple_of(2)
            || len < 4
            || !len.is_multiple_of(2)
            || size < 4
            || size > data.len() - at
            || (vt < at + size && at < vt + len)
        {
            return None;
        }
        Some(Self {
            data,
            at,
            size,
            fields: data.get(vt + 4..vt + len)?,
        })
    }
    // Absent scalars default to zero. Present out-of-bounds fields are
    // errors, including when they point into an adjacent valid object.
    fn field(&self, id: usize, width: usize, align: usize) -> Option<usize> {
        if 2 * id >= self.fields.len() {
            return Some(0);
        }
        let off = usize::from(u16::from_le_bytes(bytes(self.fields, id * 2)?));
        if off == 0 {
            return Some(0);
        }
        let pos = self.at + off;
        (off >= 4 && off + width <= self.size && pos.is_multiple_of(align)).then_some(pos)
    }
    fn required(&self, id: usize, width: usize, align: usize) -> Option<usize> {
        self.field(id, width, align).filter(|p| *p != 0)
    }
    fn tag(&self) -> Option<u8> {
        Some(self.data[self.required(0, 1, 1)?])
    }
    fn child(&self, id: usize) -> Option<Self> {
        Self::read(self.data, self.required(id, 4, 4)?)
    }
    fn key(&self, id: usize) -> Option<[u32; 2]> {
        let pos = self.required(id, 8, 4)?;
        Some([
            u32::from_le_bytes(bytes(self.data, pos)?),
            u32::from_le_bytes(bytes(self.data, pos + 4)?),
        ])
    }
    fn vector(&self, id: usize, limit: usize) -> Option<std::ops::Range<usize>> {
        let pos = offset(self.data, self.required(id, 4, 4)?)?;
        let len = u32::from_le_bytes(bytes(self.data, pos)?) as usize;
        if len > limit || pos + 4 + 4 * len > self.data.len() {
            return None;
        }
        Some(pos + 4..pos + 4 + 4 * len)
    }
    fn number(&self, id: usize) -> Option<f64> {
        let pos = self.field(id, 8, 8)?;
        if pos == 0 {
            return Some(0.);
        }
        let value = f64::from_le_bytes(bytes(self.data, pos)?);
        value.is_finite().then_some(value)
    }
    fn vec3(&self, id: usize) -> Option<Vec3> {
        let v = self.child(id)?;
        Some(Vec3::new(v.number(0)?, v.number(1)?, v.number(2)?))
    }
    fn quat(&self, id: usize) -> Option<Quat> {
        let q = self.child(id)?;
        Some(Quat::new(
            q.number(0)?,
            q.number(1)?,
            q.number(2)?,
            q.number(3)?,
        ))
    }
    fn pose(&self) -> Option<MovingFrame> {
        let rotation = self.quat(1)?;
        let rate = QuaternionRate::from_derivatives(rotation, self.quat(3)?, self.quat(5)?)?;
        let (angular_velocity, angular_acceleration) = rate.parent();
        let frame = MovingFrame {
            frame: Frame {
                position: self.vec3(0)?,
                rotation,
            },
            velocity: self.vec3(2)?,
            acceleration: self.vec3(4)?,
            angular_velocity,
            angular_acceleration,
        };
        // Ensure decoded motion can be returned through the same quaternion
        // derivative interface before any receiver state is committed.
        frame.quaternion_rate()?;
        Some(frame)
    }
}

/// Decode a size-prefixed buffer (up to 2 MiB). Reject unknown message
/// variants, directed destinations and invalid frame motion as a unit.
pub fn decode_messages(data: &[u8]) -> Option<Vec<Message>> {
    if !(8..=MAX_BYTES).contains(&data.len())
        || u32::from_le_bytes(bytes(data, 0)?) as usize != data.len() - 4
    {
        return None;
    }
    let root = Table::read(data, 4)?;
    let mut result = Vec::new();
    let mut frames = 0;
    for link in root.vector(0, MAX_MESSAGES)?.step_by(4) {
        let message = Table::read(data, link)?;
        let source = message.key(2)?;
        if message.key(3)? != BROADCAST {
            return None;
        }
        let value = message.child(1)?;
        let item = match message.tag()? {
            SIMULATION_STATE if source == BROADCAST && value.tag()? == 1 => Message::Quit,
            AGENT_STATE if valid_source(source) && value.tag()? == WHEELED_STATE => {
                let state = value.child(1)?;
                let time = state.number(0)?;
                let links = state.vector(2, 256)?;
                if time < 0. || links.is_empty() {
                    return None;
                }
                frames += 1 + links.len() / 4;
                if frames > MAX_FRAMES {
                    return None;
                }
                let chassis = state.child(1)?.pose()?;
                let wheels = links
                    .step_by(4)
                    .map(|at| Table::read(data, at)?.pose())
                    .collect::<Option<_>>()?;
                Message::Wheeled(VehicleState {
                    source,
                    time,
                    chassis,
                    wheels,
                })
            }
            _ => return None,
        };
        result.push(item);
    }
    Some(result)
}

/// In-process receive side of the MPI all-gather, with ordered ownership
/// checks. A batch contains one packet per rank, including the local one.
/// Received states remain visible until superseded or disconnected.
#[derive(Debug, Clone)]
pub struct WheeledReceiver {
    rank: usize,
    ranks: usize,
    active: bool,
    latest: BTreeMap<[u32; 2], VehicleState>,
}

impl WheeledReceiver {
    pub fn new(rank: usize, ranks: usize) -> Option<Self> {
        (rank < ranks && ranks <= 256).then(|| Self {
            rank,
            ranks,
            active: true,
            latest: BTreeMap::new(),
        })
    }

    /// Validate the complete collective before changing any replica.
    /// Rank order, then packet order, with no echo to the sender. The
    /// local receiver rejects stale states and wheel count changes to
    /// preserve each remote owner’s history. A quit from
    /// any rank clears all replicas and requires reset before reuse.
    /// Limit each batch and the retained set to 512 messages and 4096 frames.
    pub fn exchange(&mut self, packets: &[&[u8]]) -> Option<Vec<Message>> {
        if !self.active || packets.len() != self.ranks {
            return None;
        }
        let mut latest: BTreeMap<_, _> = self
            .latest
            .iter()
            .map(|(&k, s)| (k, (s.time, s.wheels.len())))
            .collect();
        let mut result = Vec::new();
        let mut quit = false;
        let mut frames = 0;
        let mut messages = 0;
        let mut bytes = 0;
        for (rank, &packet) in packets.iter().enumerate() {
            bytes = packet.len().checked_add(bytes)?;
            if bytes > 8 * MAX_BYTES {
                return None;
            }
            let decoded = decode_messages(packet)?;
            messages += decoded.len();
            if messages > MAX_MESSAGES {
                return None;
            }
            for message in decoded {
                match &message {
                    Message::Quit => quit = true,
                    Message::Wheeled(state) => {
                        frames += 1 + state.wheels.len();
                        if frames > MAX_FRAMES || state.source[0] as usize != rank {
                            return None;
                        }
                        if rank != self.rank {
                            if let Some((t, n)) =
                                latest.insert(state.source, (state.time, state.wheels.len()))
                            {
                                if state.time <= t || n != state.wheels.len() {
                                    return None;
                                }
                            }
                        }
                    }
                }
                if rank != self.rank {
                    result.push(message);
                }
            }
        }
        if latest.len() > MAX_MESSAGES
            || latest.values().map(|(_, n)| n + 1).sum::<usize>() > MAX_FRAMES
        {
            return None;
        }
        if quit {
            self.disconnect();
        } else {
            for message in &result {
                if let Message::Wheeled(state) = message {
                    self.latest.insert(state.source, state.clone());
                }
            }
        }
        Some(result)
    }

    pub fn latest(&self, key: [u32; 2]) -> Option<&VehicleState> {
        self.latest.get(&key)
    }
    pub fn connected(&self) -> bool {
        self.active
    }
    pub fn disconnect(&mut self) {
        self.active = false;
        self.latest.clear();
    }
    pub fn reset(&mut self) {
        self.latest.clear();
        self.active = true;
    }
}
