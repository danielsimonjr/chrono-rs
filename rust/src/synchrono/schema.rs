//! The SynFlatBuffers schema as data: the names and ranges of its enumerations
//! and a check of a whole buffer, as `SynFlatBuffers_generated.h` has them.
//!
//! [verify_buffer] and [verify_types] accept and refuse the same bytes as the
//! generated `Verify` functions with a `flatbuffers::Verifier` of the pinned
//! library (depth 64, 1,000,000 tables, alignment checked). The check covers
//! the offsets, sizes and strings of every field; it does not read values, so
//! an unknown union type passes, as in C++. The decoder of
//! [super::messages] is stricter: it refuses such a type and a missing table.

/// An enumeration of the schema.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SchemaEnum {
    /// SynFlatBuffers::Type, the class of a message.
    Message,
    /// SynFlatBuffers::Agent::Type.
    Agent,
    /// SynFlatBuffers::Terrain::Type.
    Terrain,
    /// SynFlatBuffers::SPAT::Color.
    Color,
}

impl SchemaEnum {
    /// EnumNamesType and EnumNamesColor: the name of each value, from 0
    /// (`Type_MIN`, `Color_MIN`) to the last (`Type_MAX`, `Color_MAX`).
    pub const fn names(self) -> &'static [&'static str] {
        match self {
            Self::Message => &[
                "NONE",
                "Agent_State",
                "Agent_Description",
                "SPAT_State",
                "MAP_State",
                "Terrain_State",
                "Approach_State",
                "Simulation_State",
            ],
            Self::Agent => &[
                "NONE",
                "WheeledVehicle_State",
                "WheeledVehicle_Description",
                "TrackedVehicle_State",
                "TrackedVehicle_Description",
                "Environment_State",
                "Environment_Description",
                "Copter_State",
                "Copter_Description",
            ],
            Self::Terrain => &["NONE", "SCM_State"],
            Self::Color => &["Green", "Yellow", "Red"],
        }
    }

    /// EnumValuesType and EnumValuesColor: every value, in order. The first
    /// and the last are the MIN and MAX of the enumeration.
    pub fn values(self) -> std::ops::RangeInclusive<i32> {
        0..=self.names().len() as i32 - 1
    }

    /// EnumNameType and EnumNameColor: the name of `value`, empty outside the
    /// range.
    pub fn name(self, value: i32) -> &'static str {
        let names = self.names();
        (usize::try_from(value).ok())
            .and_then(|k| names.get(k).copied())
            .unwrap_or("")
    }
}

/// One field of a table: what `Verify` checks at its slot.
enum Field {
    /// A number or structure of this many bytes inside the table.
    Inline(usize),
    Text,
    Table(&'static Schema),
    Tables(&'static Schema),
    /// A vector of structures of this many bytes.
    Structs(usize),
    /// A union whose type is the byte at the slot given.
    Union(u16, &'static Union),
}

/// The fields of a table by slot (`VT_*`).
type Schema = [(u16, Field)];
/// The table of each union type; `None` for NONE.
type Union = [Option<&'static Schema>];

use Field::{Inline, Structs, Table, Tables, Text};

static VECTOR: [(u16, Field); 3] = [(4, Inline(8)), (6, Inline(8)), (8, Inline(8))];
static QUATERNION: [(u16, Field); 4] = [
    (4, Inline(8)),
    (6, Inline(8)),
    (8, Inline(8)),
    (10, Inline(8)),
];
static POSE: [(u16, Field); 6] = [
    (4, Table(&VECTOR)),
    (6, Table(&QUATERNION)),
    (8, Table(&VECTOR)),
    (10, Table(&QUATERNION)),
    (12, Table(&VECTOR)),
    (14, Table(&QUATERNION)),
];
static SPAT_LANE: [(u16, Field); 4] = [
    (4, Inline(4)),
    (6, Inline(4)),
    (8, Inline(4)),
    (10, Inline(1)),
];
static SPAT: [(u16, Field); 2] = [(4, Inline(8)), (6, Tables(&SPAT_LANE))];
static APPROACH_LANE: [(u16, Field); 2] = [(4, Inline(8)), (6, Tables(&VECTOR))];
static APPROACH: [(u16, Field); 2] = [(4, Inline(8)), (6, Tables(&APPROACH_LANE))];
static INTERSECTION: [(u16, Field); 1] = [(4, Tables(&APPROACH))];
static MAP: [(u16, Field); 2] = [(4, Inline(8)), (6, Tables(&INTERSECTION))];
/// The states of the wheeled vehicle and of the copter.
static VEHICLE: [(u16, Field); 3] = [(4, Inline(8)), (6, Table(&POSE)), (8, Tables(&POSE))];
static WHEELED_DESCRIPTION: [(u16, Field); 4] = [(4, Text), (6, Text), (8, Text), (10, Inline(4))];
static TRACKED: [(u16, Field); 6] = [
    (4, Inline(8)),
    (6, Table(&POSE)),
    (8, Tables(&POSE)),
    (10, Tables(&POSE)),
    (12, Tables(&POSE)),
    (14, Tables(&POSE)),
];
static TRACKED_DESCRIPTION: [(u16, Field); 12] = [
    (4, Text),
    (6, Text),
    (8, Text),
    (10, Text),
    (12, Text),
    (14, Text),
    (16, Text),
    (18, Text),
    (20, Inline(4)),
    (22, Inline(4)),
    (24, Inline(4)),
    (26, Inline(4)),
];
static ENVIRONMENT: [(u16, Field); 2] = [(4, Table(&MESSAGE)), (6, Table(&MESSAGE))];
static COPTER_DESCRIPTION: [(u16, Field); 3] = [(4, Text), (6, Text), (8, Inline(4))];
static AGENT_TYPES: [Option<&Schema>; 9] = [
    None,
    Some(&VEHICLE),
    Some(&WHEELED_DESCRIPTION),
    Some(&TRACKED),
    Some(&TRACKED_DESCRIPTION),
    Some(&ENVIRONMENT),
    Some(&[]),
    Some(&VEHICLE),
    Some(&COPTER_DESCRIPTION),
];
static AGENT_STATE: [(u16, Field); 2] = [(4, Inline(1)), (6, Field::Union(4, &AGENT_TYPES))];
static AGENT_DESCRIPTION: [(u16, Field); 3] = [
    (4, Inline(1)),
    (6, Field::Union(4, &AGENT_TYPES)),
    (8, Text),
];
static SCM: [(u16, Field); 2] = [(4, Inline(8)), (6, Structs(16))];
static TERRAIN_TYPES: [Option<&Schema>; 2] = [None, Some(&SCM)];
static TERRAIN: [(u16, Field); 2] = [(4, Inline(1)), (6, Field::Union(4, &TERRAIN_TYPES))];
static SIMULATION: [(u16, Field); 1] = [(4, Inline(1))];
static MESSAGE_TYPES: [Option<&Schema>; 8] = [
    None,
    Some(&AGENT_STATE),
    Some(&AGENT_DESCRIPTION),
    Some(&SPAT),
    Some(&MAP),
    Some(&TERRAIN),
    Some(&APPROACH),
    Some(&SIMULATION),
];
static MESSAGE: [(u16, Field); 4] = [
    (4, Inline(1)),
    (6, Field::Union(4, &MESSAGE_TYPES)),
    (8, Inline(8)),
    (10, Inline(8)),
];
static BUFFER: [(u16, Field); 1] = [(4, Tables(&MESSAGE))];

/// `flatbuffers::Verifier`. Positions count from the start of the buffer.
struct Verifier<'a> {
    data: &'a [u8],
    depth: u32,
    tables: u32,
    /// The bytes of the tables, vectors and strings read, each one as often as
    /// an offset leads to it, and how many are accepted.
    visited: usize,
    limit: usize,
}

impl<'a> Verifier<'a> {
    const MAX_DEPTH: u32 = 64;
    const MAX_TABLES: u32 = 1_000_000;
    const MAX_BUFFER: usize = i32::MAX as usize;

    fn new(data: &'a [u8], limit: usize) -> Self {
        Self {
            data,
            depth: 0,
            tables: 0,
            visited: 0,
            limit,
        }
    }

    /// Verify(elem, elem_len): a range that takes the whole buffer fails too.
    fn range(&self, at: usize, len: usize) -> Option<()> {
        (len < self.data.len() && at <= self.data.len() - len).then_some(())
    }

    fn visit(&mut self, bytes: usize) -> Option<()> {
        self.visited = self.visited.saturating_add(bytes);
        (self.visited <= self.limit).then_some(())
    }

    fn read<const N: usize>(&self, at: usize) -> Option<[u8; N]> {
        self.range(at, N)?;
        self.data[at..at + N].try_into().ok()
    }

    /// VerifyOffset: where the offset stored at `at` leads.
    fn offset(&self, at: usize) -> Option<usize> {
        at.is_multiple_of(4).then_some(())?;
        let o = u32::from_le_bytes(self.read(at)?) as usize;
        (o != 0 && o <= Self::MAX_BUFFER).then_some(())?;
        self.range(at + o, 1)?;
        Some(at + o)
    }

    /// VerifyVectorOrString: the end and the count of the vector at `at`.
    fn vector(&mut self, at: usize, element: usize) -> Option<(usize, usize)> {
        at.is_multiple_of(4).then_some(())?;
        let count = u32::from_le_bytes(self.read(at)?) as usize;
        (count < Self::MAX_BUFFER / element).then_some(())?;
        let bytes = 4 + element * count;
        self.range(at, bytes)?;
        self.visit(bytes)?;
        Some((at + bytes, count))
    }

    /// VerifyTableStart, every field of the schema and EndTable.
    fn table(&mut self, at: usize, schema: &Schema) -> Option<()> {
        at.is_multiple_of(4).then_some(())?;
        let distance = i64::from(i32::from_le_bytes(self.read(at)?));
        self.depth += 1;
        self.tables += 1;
        (self.depth <= Self::MAX_DEPTH && self.tables <= Self::MAX_TABLES).then_some(())?;
        let vtable = usize::try_from(at as i64 - distance).ok()?;
        vtable.is_multiple_of(2).then_some(())?;
        let size = u16::from_le_bytes(self.read(vtable)?);
        size.is_multiple_of(2).then_some(())?;
        self.range(vtable, usize::from(size))?;
        // The table size of the vtable, of which only a budget depends.
        let bytes = match self.data.get(vtable + 2..vtable + 4) {
            Some(&[a, b]) if size >= 4 => usize::from(u16::from_le_bytes([a, b])),
            _ => 0,
        };
        self.visit(bytes.max(4))?;
        // GetOptionalFieldOffset: None for a field that the table leaves out.
        let place = |data: &[u8], slot: u16| -> Option<usize> {
            (slot < size).then_some(())?;
            let k = vtable + usize::from(slot);
            let off = u16::from_le_bytes([data[k], data[k + 1]]);
            (off != 0).then(|| at + usize::from(off))
        };
        for (slot, field) in schema {
            let Some(place_of) = place(self.data, *slot) else {
                continue;
            };
            if let Inline(width) = field {
                self.range(place_of, *width)?;
                continue;
            }
            let target = self.offset(place_of)?;
            match field {
                Inline(_) => {}
                Text => {
                    let (end, _) = self.vector(target, 1)?;
                    (self.read::<1>(end)? == [0]).then_some(())?;
                }
                Table(schema) => self.table(target, schema)?,
                Tables(schema) => {
                    let (_, count) = self.vector(target, 4)?;
                    for k in 0..count {
                        self.element(target + 4 + 4 * k, schema)?;
                    }
                }
                Structs(width) => {
                    self.vector(target, *width)?;
                }
                Field::Union(type_slot, union) => {
                    let kind = place(self.data, *type_slot).map_or(0, |k| self.data[k]);
                    self.union(target, kind, union)?;
                }
            }
        }
        self.depth -= 1;
        Some(())
    }

    /// Element of a vector of offsets, whose offset is not checked by itself.
    fn element(&mut self, at: usize, schema: &Schema) -> Option<()> {
        let o = u32::from_le_bytes(self.data[at..at + 4].try_into().ok()?);
        // Saturating: a usize of 32 bits must not wrap back into the buffer.
        self.table(at.saturating_add(o as usize), schema)
    }

    /// VerifyType: NONE and a type outside the union pass.
    fn union(&mut self, at: usize, kind: u8, union: &Union) -> Option<()> {
        match union.get(usize::from(kind)) {
            Some(Some(schema)) => self.table(at, schema),
            _ => Some(()),
        }
    }
}

/// VerifySizePrefixedBufferBuffer (`size_prefixed`) or VerifyBufferBuffer:
/// whether `data` is a whole SynFlatBuffers::Buffer.
pub fn verify_buffer(data: &[u8], size_prefixed: bool) -> bool {
    verify_within(data, size_prefixed, usize::MAX)
}

/// [verify_buffer] of a buffer whose offsets lead to at most `limit` bytes, a
/// table counted each time that an offset leads to it. The library writes each
/// table once, so its buffers stay within their own length; a buffer that uses
/// one table many times would take far more memory once decoded.
pub(super) fn verify_within(data: &[u8], size_prefixed: bool, limit: usize) -> bool {
    let mut v = Verifier::new(data, limit);
    let start = if size_prefixed { 4 } else { 0 };
    let check = || {
        if size_prefixed {
            let size = u32::from_le_bytes(v.read(0)?) as usize;
            (size == data.len() - 4).then_some(())?;
        }
        let root = v.offset(start)?;
        v.table(root, &BUFFER)
    };
    data.len() < Verifier::MAX_BUFFER && { check }().is_some()
}

/// VerifyTypeVector of the union [SchemaEnum::Message], [SchemaEnum::Agent] or
/// [SchemaEnum::Terrain]: one check of each table of a vector of union values
/// against the type beside it. The vectors are the fields 4 (types, one byte
/// each) and 6 (values) of the root table of a size-prefixed buffer. Both may
/// be absent together; else they have the same count. False also for
/// [SchemaEnum::Color], which is no union.
pub fn verify_types(data: &[u8], union: SchemaEnum) -> bool {
    let union: &Union = match union {
        SchemaEnum::Message => &MESSAGE_TYPES,
        SchemaEnum::Agent => &AGENT_TYPES,
        SchemaEnum::Terrain => &TERRAIN_TYPES,
        SchemaEnum::Color => return false,
    };
    let Some(root) = super::fb::Table::root(data) else {
        return false;
    };
    let (Some(types), Some(values)) = (root.vector(4, 1, 1), root.vector(6, 4, 4)) else {
        return false;
    };
    let (types, values) = match (types, values) {
        (None, None) => return true,
        (Some(t), Some(v)) if t.len == v.len => (t, v),
        _ => return false,
    };
    let mut verifier = Verifier::new(data, usize::MAX);
    (0..values.len).all(|k| {
        let at = values.start + 4 * k;
        let Ok(o) = data[at..at + 4].try_into().map(u32::from_le_bytes) else {
            return false;
        };
        (verifier.union(at.saturating_add(o as usize), data[types.start + k], union)).is_some()
    })
}
