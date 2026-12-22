//! Size-prefixed broadcast subset of SynFlatBuffers: wheeled vehicle states
//! and simulation messages with the broadcast destination. [super::messages]
//! holds the full message set. The builder in [super::fb] writes the same
//! bytes as the C++ FlatBufferBuilder.
use super::{
    messages::{
        decode_buffer, encode_buffer, AgentKey, Envelope, Payload, Pose, WheeledState, MAX_BYTES,
    },
    valid_source, VehicleState,
};
use std::collections::BTreeMap;

const MAX_MESSAGES: usize = 512;
const MAX_FRAMES: usize = 4096;

#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    Wheeled(VehicleState),
    /// SynSimulationMessage with `m_quit_sim` set.
    Quit,
    /// SynSimulationMessage with `m_quit_sim` clear.
    Continue,
}

/// Serialize an ordered batch of broadcasts, including an empty heartbeat.
/// Limit each packet to 512 messages and 4096 total chassis and wheel frames.
pub fn encode_messages(messages: &[Message]) -> Option<Vec<u8>> {
    if messages.len() > MAX_MESSAGES {
        return None;
    }
    let mut frames = 0;
    let mut list = Vec::with_capacity(messages.len());
    for message in messages {
        let envelope = match message {
            Message::Quit | Message::Continue => Envelope {
                source: AgentKey::default(),
                destination: AgentKey::default(),
                payload: Payload::Simulation {
                    quit: matches!(message, Message::Quit),
                },
            },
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
                Envelope {
                    source: AgentKey::new(s.source[0] as i32, s.source[1] as i32),
                    destination: AgentKey::default(),
                    payload: Payload::WheeledState(WheeledState {
                        time: s.time,
                        chassis: Pose::from_moving(&s.chassis)?,
                        wheels: s
                            .wheels
                            .iter()
                            .map(Pose::from_moving)
                            .collect::<Option<_>>()?,
                    }),
                }
            }
        };
        list.push(envelope);
    }
    encode_buffer(&list)
}

/// Decode a size-prefixed buffer (up to 2 MiB). Reject unknown message
/// variants, directed destinations and invalid frame motion as a unit.
pub fn decode_messages(data: &[u8]) -> Option<Vec<Message>> {
    if !(8..=MAX_BYTES).contains(&data.len()) {
        return None;
    }
    let envelopes = decode_buffer(data).ok()?;
    if envelopes.len() > MAX_MESSAGES {
        return None;
    }
    let mut frames = 0;
    let mut result = Vec::with_capacity(envelopes.len());
    for e in envelopes {
        if e.destination != AgentKey::default() {
            return None;
        }
        result.push(match e.payload {
            Payload::Simulation { quit } if e.source == AgentKey::default() => {
                if quit {
                    Message::Quit
                } else {
                    Message::Continue
                }
            }
            Payload::WheeledState(s) => {
                let source = [
                    u32::try_from(e.source.node).ok()?,
                    u32::try_from(e.source.agent).ok()?,
                ];
                if !valid_source(source)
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
                Message::Wheeled(VehicleState {
                    source,
                    time: s.time,
                    chassis: s.chassis.to_moving()?,
                    wheels: s
                        .wheels
                        .iter()
                        .map(Pose::to_moving)
                        .collect::<Option<_>>()?,
                })
            }
            _ => return None,
        });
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
                    Message::Continue => {}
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
