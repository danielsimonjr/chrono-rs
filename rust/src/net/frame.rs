//! Frames that two [super::Node]s exchange, and the split and join of frames
//! that are larger than a link accepts (a WebRTC data channel message should
//! stay below 16 KiB). All integers are little-endian.

use std::collections::BTreeMap;

pub type PeerId = u32;

/// What a link must provide for a frame. `Reliable` is an ordered channel
/// with retransmission. `BestEffort` is an unordered channel without
/// retransmission, which may lose frames. A link that has only one kind of
/// channel sends both on it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    Reliable,
    BestEffort,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NetError {
    /// A frame that does not follow the frame format.
    Frame,
    /// A message or frame beyond a configured limit.
    TooLarge,
    /// A frame that is valid but breaks the protocol (wrong order, wrong state).
    Protocol,
    UnknownPeer,
    /// This node is not part of the group yet.
    NotAdmitted,
    /// A founding member has not connected yet.
    NotReady,
    /// A round is already running, or results wait to be taken.
    Busy,
    /// A new member is being admitted: starting rounds is paused.
    Joining,
    Closed,
    Timeout,
}

pub(crate) const HELLO: u8 = 1;
pub(crate) const PING: u8 = 2;
pub(crate) const DATA: u8 = 3;
pub(crate) const ROUND: u8 = 4;
pub(crate) const JOIN: u8 = 5;
pub(crate) const WELCOME: u8 = 6;
pub(crate) const COMMIT: u8 = 7;
pub(crate) const BUSY: u8 = 8;
pub(crate) const SUBSCRIBE: u8 = 9;
pub(crate) const UNSUBSCRIBE: u8 = 10;
pub(crate) const TOPIC: u8 = 11;
pub(crate) const FRAGMENT: u8 = 12;
pub(crate) const CANCEL: u8 = 13;
pub(crate) const NOT_MEMBER: u8 = 14;
pub(crate) const VERSION: u8 = 1;
const FRAGMENT_HEADER: usize = 9;

pub(crate) fn u64_at(bytes: &[u8], at: usize) -> Option<u64> {
    Some(u64::from_le_bytes(bytes.get(at..at + 8)?.try_into().ok()?))
}

pub(crate) fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

pub(crate) fn u16_at(bytes: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_le_bytes(bytes.get(at..at + 2)?.try_into().ok()?))
}

/// Splits a frame into fragments of at most `max_frame` bytes.
#[derive(Debug, Default)]
pub struct Splitter {
    next: u32,
}

impl Splitter {
    /// The frame itself when it fits. A fragment is
    /// `[FRAGMENT, id u32, index u16, count u16, chunk]`.
    pub fn split(&mut self, frame: Vec<u8>, max_frame: usize) -> Option<Vec<Vec<u8>>> {
        if frame.len() <= max_frame {
            return Some(vec![frame]);
        }
        let chunk = max_frame.checked_sub(FRAGMENT_HEADER).filter(|c| *c > 0)?;
        let count = u16::try_from(frame.len().div_ceil(chunk)).ok()?;
        let id = self.next;
        self.next = self.next.wrapping_add(1);
        Some(
            frame
                .chunks(chunk)
                .enumerate()
                .map(|(index, part)| {
                    let mut out = Vec::with_capacity(FRAGMENT_HEADER + part.len());
                    out.push(FRAGMENT);
                    out.extend(id.to_le_bytes());
                    out.extend((index as u16).to_le_bytes());
                    out.extend(count.to_le_bytes());
                    out.extend(part);
                    out
                })
                .collect(),
        )
    }
}

#[derive(Debug)]
struct Partial {
    chunks: Vec<Option<Vec<u8>>>,
    have: usize,
    bytes: usize,
    born: u64,
}

/// Joins fragments again. Memory is bounded: at most `max_partial`
/// unfinished messages for each peer and `max_message` bytes for each of them.
/// A fragment may arrive in any order and more than once.
#[derive(Debug)]
pub struct Joiner {
    partial: BTreeMap<(PeerId, u32), Partial>,
    max_partial: usize,
    max_message: usize,
}

impl Joiner {
    pub fn new(max_partial: usize, max_message: usize) -> Self {
        Self {
            partial: BTreeMap::new(),
            max_partial,
            max_message,
        }
    }

    /// `fragment` includes the leading FRAGMENT byte. The joined frame is
    /// returned with the last fragment.
    pub fn push(
        &mut self,
        from: PeerId,
        fragment: &[u8],
        now: u64,
    ) -> Result<Option<Vec<u8>>, NetError> {
        if fragment.first() != Some(&FRAGMENT) {
            return Err(NetError::Frame);
        }
        let id = u32_at(fragment, 1).ok_or(NetError::Frame)?;
        let index = usize::from(u16_at(fragment, 5).ok_or(NetError::Frame)?);
        let count = usize::from(u16_at(fragment, 7).ok_or(NetError::Frame)?);
        let chunk = &fragment[FRAGMENT_HEADER..];
        if count < 2 || index >= count || chunk.is_empty() {
            return Err(NetError::Frame);
        }
        let key = (from, id);
        if !self.partial.contains_key(&key) {
            let own: Vec<_> = self.partial.range((from, 0)..=(from, u32::MAX)).collect();
            if own.len() >= self.max_partial {
                // Evict the oldest unfinished message of this peer.
                let oldest = own.iter().min_by_key(|(_, p)| p.born).map(|(k, _)| **k);
                if let Some(oldest) = oldest {
                    self.partial.remove(&oldest);
                }
            }
            self.partial.insert(
                key,
                Partial {
                    chunks: vec![None; count],
                    have: 0,
                    bytes: 0,
                    born: now,
                },
            );
        }
        let partial = self.partial.get_mut(&key).ok_or(NetError::Protocol)?;
        if partial.chunks.len() != count {
            self.partial.remove(&key);
            return Err(NetError::Protocol);
        }
        if partial.chunks[index].is_none() {
            partial.bytes += chunk.len();
            if partial.bytes > self.max_message {
                self.partial.remove(&key);
                return Err(NetError::TooLarge);
            }
            partial.chunks[index] = Some(chunk.to_vec());
            partial.have += 1;
        }
        if partial.have < count {
            return Ok(None);
        }
        let done = self.partial.remove(&key).ok_or(NetError::Protocol)?;
        let joined: Vec<u8> = done.chunks.into_iter().flatten().flatten().collect();
        if joined.first() == Some(&FRAGMENT) {
            return Err(NetError::Frame);
        }
        Ok(Some(joined))
    }

    /// Drop unfinished messages older than `ttl_ms`. A best-effort channel
    /// loses fragments, so these messages never complete.
    pub fn expire(&mut self, now: u64, ttl_ms: u64) {
        self.partial
            .retain(|_, p| now.saturating_sub(p.born) <= ttl_ms);
    }

    pub fn drop_peer(&mut self, peer: PeerId) {
        self.partial.retain(|(from, _), _| *from != peer);
    }

    pub fn pending(&self) -> usize {
        self.partial.len()
    }
}
