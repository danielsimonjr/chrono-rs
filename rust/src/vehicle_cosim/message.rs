//! Point-to-point messages of the vehicle co-simulation, with the semantics of
//! the `MPI_Send`/`MPI_Recv` calls in `ChVehicleCosim*Node.cpp`: a message has
//! a source rank, a destination rank, a tag (0 during initialization, the step
//! number during synchronization), an MPI datatype and a little-endian payload.
//! Sends are buffered. A receive names its source and tag, and messages from one
//! source with one tag arrive in the order in which they were sent (MPI's
//! non-overtaking rule).

use super::{CosimError, Rank};
use std::collections::VecDeque;

/// The MPI datatypes that the co-simulation uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Datatype {
    /// `MPI_INT`, 4 bytes.
    Int,
    /// `MPI_FLOAT`, 4 bytes.
    Float,
    /// `MPI_DOUBLE`, 8 bytes.
    Double,
    /// `MPI_CHAR`, 1 byte.
    Char,
}

impl Datatype {
    pub fn size(self) -> usize {
        match self {
            Self::Int | Self::Float => 4,
            Self::Double => 8,
            Self::Char => 1,
        }
    }

    /// Code on the wire and in the recorded traces: 0 int, 1 float, 2 double, 3 char.
    pub fn code(self) -> u8 {
        match self {
            Self::Int => 0,
            Self::Float => 1,
            Self::Double => 2,
            Self::Char => 3,
        }
    }

    pub fn from_code(code: u8) -> Option<Self> {
        Some(match code {
            0 => Self::Int,
            1 => Self::Float,
            2 => Self::Double,
            3 => Self::Char,
            _ => return None,
        })
    }
}

/// One message with its envelope.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message {
    pub source: Rank,
    pub dest: Rank,
    pub tag: i32,
    pub datatype: Datatype,
    /// Little-endian elements, `count * datatype.size()` bytes.
    pub bytes: Vec<u8>,
}

impl Message {
    pub fn doubles(source: Rank, dest: Rank, tag: i32, values: &[f64]) -> Self {
        let bytes = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        Self {
            source,
            dest,
            tag,
            datatype: Datatype::Double,
            bytes,
        }
    }

    pub fn ints(source: Rank, dest: Rank, tag: i32, values: &[i32]) -> Self {
        let bytes = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        Self {
            source,
            dest,
            tag,
            datatype: Datatype::Int,
            bytes,
        }
    }

    pub fn floats(source: Rank, dest: Rank, tag: i32, values: &[f32]) -> Self {
        let bytes = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        Self {
            source,
            dest,
            tag,
            datatype: Datatype::Float,
            bytes,
        }
    }

    pub fn chars(source: Rank, dest: Rank, tag: i32, values: &[u8]) -> Self {
        Self {
            source,
            dest,
            tag,
            datatype: Datatype::Char,
            bytes: values.to_vec(),
        }
    }

    /// Number of elements (`MPI_Get_count`).
    pub fn count(&self) -> usize {
        self.bytes.len() / self.datatype.size()
    }

    fn words<const N: usize>(&self) -> impl Iterator<Item = [u8; N]> + '_ {
        self.bytes
            .chunks_exact(N)
            .map(|c| c.try_into().unwrap_or([0; N]))
    }

    pub fn as_doubles(&self) -> Option<Vec<f64>> {
        (self.datatype == Datatype::Double).then(|| self.words().map(f64::from_le_bytes).collect())
    }

    pub fn as_ints(&self) -> Option<Vec<i32>> {
        (self.datatype == Datatype::Int).then(|| self.words().map(i32::from_le_bytes).collect())
    }

    pub fn as_floats(&self) -> Option<Vec<f32>> {
        (self.datatype == Datatype::Float).then(|| self.words().map(f32::from_le_bytes).collect())
    }

    /// Frame for a [crate::net::Node] link: tag (i32), datatype code, payload.
    /// The link supplies the source and the destination.
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(5 + self.bytes.len());
        out.extend(self.tag.to_le_bytes());
        out.push(self.datatype.code());
        out.extend(&self.bytes);
        out
    }

    /// `None` for a frame shorter than its header, an unknown datatype or a
    /// payload that is not a whole number of elements.
    pub fn decode(source: Rank, dest: Rank, frame: &[u8]) -> Option<Self> {
        let tag = i32::from_le_bytes(frame.get(..4)?.try_into().ok()?);
        let datatype = Datatype::from_code(*frame.get(4)?)?;
        let bytes = frame[5..].to_vec();
        bytes.len().is_multiple_of(datatype.size()).then_some(Self {
            source,
            dest,
            tag,
            datatype,
            bytes,
        })
    }
}

/// Element count expected by a receive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Count {
    Exact(usize),
    /// Any count, as after `MPI_Probe` and `MPI_Get_count`.
    Probe,
}

/// A posted receive: `MPI_Recv(buf, count, datatype, source, tag, ...)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Want {
    pub source: Rank,
    pub tag: i32,
    pub datatype: Datatype,
    pub count: Count,
}

impl Want {
    pub fn new(source: Rank, tag: i32, datatype: Datatype, count: usize) -> Self {
        Self {
            source,
            tag,
            datatype,
            count: Count::Exact(count),
        }
    }

    /// Check a message that matched by source and tag. A datatype or count
    /// that differs from the posted receive is a protocol error.
    pub fn check(&self, m: &Message) -> Result<(), CosimError> {
        let count_ok = match self.count {
            Count::Exact(n) => m.count() == n,
            Count::Probe => true,
        };
        if m.source != self.source || m.tag != self.tag || m.datatype != self.datatype || !count_ok
        {
            return Err(CosimError::Mismatch {
                want: *self,
                source: m.source,
                tag: m.tag,
                datatype: m.datatype,
                count: m.count(),
            });
        }
        Ok(())
    }
}

/// Messages that arrived before their receive was posted.
#[derive(Clone, Debug, Default)]
pub struct Mailbox {
    queue: VecDeque<Message>,
}

impl Mailbox {
    pub fn push(&mut self, m: Message) {
        self.queue.push_back(m);
    }

    /// The oldest message from the wanted source with the wanted tag.
    pub fn take(&mut self, want: &Want) -> Option<Message> {
        let at = self
            .queue
            .iter()
            .position(|m| m.source == want.source && m.tag == want.tag)?;
        self.queue.remove(at)
    }

    pub fn len(&self) -> usize {
        self.queue.len()
    }

    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }
}
