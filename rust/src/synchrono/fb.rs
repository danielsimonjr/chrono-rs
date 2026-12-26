//! FlatBuffers wire primitives for the SynFlatBuffers schema: a port of the
//! back-to-front `flatbuffers::FlatBufferBuilder` of the C++ third-party copy
//! and a bounds-checked table reader. The builder places padding, vtables and
//! offsets by the same rules (vtable sharing, omitted default scalars,
//! alignment to the widest element), so the bytes equal those of the C++
//! classes. Slots are vtable offsets (`4 + 2 * field index`), as `VT_*` in
//! `SynFlatBuffers_generated.h`. All multi-byte values are little-endian.

/// Distance of a finished object from the END of the buffer, like
/// `flatbuffers::Offset<T>`. Zero is the null offset that `add_offset` skips.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Offset(u32);

impl Offset {
    pub const NULL: Self = Self(0);
}

const MAX_BUFFER: usize = 1 << 30;

fn padding(size: usize, align: usize) -> usize {
    (!size).wrapping_add(1) & (align - 1)
}

/// Builds one size-prefixed buffer. Create every child object before the
/// table that refers to it, as `flatc` generated code does.
#[derive(Clone, Debug)]
pub struct Builder {
    // Bytes in reverse order: `rev[0]` is the last byte of the buffer.
    rev: Vec<u8>,
    min_align: usize,
    fields: Vec<(u32, u16)>,
    max_slot: u16,
    vtables: Vec<u32>,
    failed: bool,
}

impl Default for Builder {
    fn default() -> Self {
        Self::new()
    }
}

impl Builder {
    pub fn new() -> Self {
        Self {
            rev: Vec::new(),
            min_align: 1,
            fields: Vec::new(),
            max_slot: 0,
            vtables: Vec::new(),
            failed: false,
        }
    }

    fn size(&self) -> u32 {
        self.rev.len() as u32
    }

    /// The byte count written so far (FlatBufferBuilder::GetSize).
    pub fn written(&self) -> usize {
        self.rev.len()
    }

    /// The bytes written so far, in buffer order (GetBufferPointer and
    /// GetSize; finished or not).
    pub fn bytes(&self) -> Vec<u8> {
        self.rev.iter().rev().copied().collect()
    }

    fn fill(&mut self, n: usize) {
        if self.rev.len() + n > MAX_BUFFER {
            self.failed = true;
        } else {
            self.rev.resize(self.rev.len() + n, 0);
        }
    }

    // The bytes appear in the given order in the final buffer.
    fn push(&mut self, bytes: &[u8]) {
        if self.rev.len() + bytes.len() > MAX_BUFFER {
            self.failed = true;
        } else {
            self.rev.extend(bytes.iter().rev());
        }
    }

    fn align(&mut self, size: usize) {
        self.min_align = self.min_align.max(size);
        self.fill(padding(self.rev.len(), size));
    }

    fn pre_align(&mut self, len: usize, alignment: usize) {
        if len == 0 {
            return;
        }
        self.min_align = self.min_align.max(alignment);
        self.fill(padding(self.rev.len() + len, alignment));
    }

    fn element(&mut self, bytes: &[u8]) -> u32 {
        self.align(bytes.len());
        self.push(bytes);
        self.size()
    }

    // Overwrite bytes that start `off` from the end of the buffer.
    fn write_at(&mut self, off: u32, bytes: &[u8]) {
        let off = off as usize;
        for (i, b) in bytes.iter().enumerate() {
            self.rev[off - 1 - i] = *b;
        }
    }

    fn read_at(&self, off: u32, len: usize) -> Vec<u8> {
        let off = off as usize;
        (0..len).map(|i| self.rev[off - 1 - i]).collect()
    }

    fn track(&mut self, slot: u16, off: u32) {
        self.fields.push((off, slot));
        self.max_slot = self.max_slot.max(slot);
    }

    pub fn start_table(&mut self) -> u32 {
        self.fields.clear();
        self.max_slot = 0;
        self.size()
    }

    /// Scalars equal to their default are omitted, as `AddElement` does.
    pub fn add_f64(&mut self, slot: u16, value: f64, default: f64) {
        if value != default {
            let off = self.element(&value.to_le_bytes());
            self.track(slot, off);
        }
    }

    pub fn add_i32(&mut self, slot: u16, value: i32, default: i32) {
        if value != default {
            let off = self.element(&value.to_le_bytes());
            self.track(slot, off);
        }
    }

    pub fn add_u8(&mut self, slot: u16, value: u8, default: u8) {
        if value != default {
            let off = self.element(&[value]);
            self.track(slot, off);
        }
    }

    pub fn add_bool(&mut self, slot: u16, value: bool) {
        self.add_u8(slot, u8::from(value), 0);
    }

    pub fn add_offset(&mut self, slot: u16, target: Offset) {
        if target == Offset::NULL {
            return;
        }
        self.align(4);
        let relative = self.size() - target.0 + 4;
        let off = self.element(&relative.to_le_bytes());
        self.track(slot, off);
    }

    /// Inline struct with the given alignment, written as it lies in memory.
    pub fn add_struct(&mut self, slot: u16, align: usize, bytes: &[u8]) {
        self.align(align);
        self.push(bytes);
        let off = self.size();
        self.track(slot, off);
    }

    pub fn end_table(&mut self, start: u32) -> Offset {
        let loc = self.element(&0i32.to_le_bytes());
        let table_slots = (self.max_slot + 2).max(4);
        self.fill(usize::from(table_slots));
        let mut vt = vec![0u8; usize::from(table_slots)];
        vt[..2].copy_from_slice(&table_slots.to_le_bytes());
        vt[2..4].copy_from_slice(&((loc - start) as u16).to_le_bytes());
        for &(off, slot) in &self.fields {
            let at = usize::from(slot);
            vt[at..at + 2].copy_from_slice(&((loc - off) as u16).to_le_bytes());
        }
        self.fields.clear();
        self.max_slot = 0;
        if self.failed {
            return Offset::NULL;
        }
        let vt_off = self.size();
        self.write_at(vt_off, &vt);
        // Compare the size word first: a shorter old vtable has no more bytes.
        let shared = self
            .vtables
            .iter()
            .copied()
            .find(|&old| self.read_at(old, 2) == vt[..2] && self.read_at(old, vt.len()) == vt);
        let use_off = match shared {
            Some(old) => {
                let extra = (vt_off - loc) as usize;
                self.rev.truncate(self.rev.len() - extra);
                old
            }
            None => {
                self.vtables.push(vt_off);
                vt_off
            }
        };
        self.write_at(loc, &(use_off as i32 - loc as i32).to_le_bytes());
        Offset(loc)
    }

    pub fn create_string(&mut self, text: &str) -> Offset {
        self.pre_align(text.len() + 1, 4);
        self.fill(1);
        self.push(text.as_bytes());
        Offset(self.element(&(text.len() as u32).to_le_bytes()))
    }

    pub fn create_vector_of_offsets(&mut self, items: &[Offset]) -> Offset {
        self.pre_align(4 * items.len(), 4);
        for item in items.iter().rev() {
            self.align(4);
            let relative = self.size() - item.0 + 4;
            self.element(&relative.to_le_bytes());
        }
        Offset(self.element(&(items.len() as u32).to_le_bytes()))
    }

    /// Vector of fixed-size structs, `bytes` holding them in order.
    pub fn create_vector_of_structs(&mut self, align: usize, count: usize, bytes: &[u8]) -> Offset {
        self.pre_align(bytes.len(), 4);
        self.pre_align(bytes.len(), align);
        self.push(bytes);
        Offset(self.element(&(count as u32).to_le_bytes()))
    }

    /// `FinishSizePrefixed`: the result starts with the byte count that follows.
    pub fn finish_size_prefixed(mut self, root: Offset) -> Option<Vec<u8>> {
        self.finish(root, true)
    }

    /// `Finish` (`size_prefixed`: `FinishSizePrefixed`) keeping the builder,
    /// as FlatBufferBuilder does: objects built later go in front of the
    /// finished bytes, which stay in the buffer, and the vtables written so
    /// far are no longer shared (`clear_scratch`). Returns the whole buffer.
    pub fn finish(&mut self, root: Offset, size_prefixed: bool) -> Option<Vec<u8>> {
        self.pre_align(if size_prefixed { 8 } else { 4 }, self.min_align);
        self.align(4);
        let relative = self.size() - root.0 + 4;
        self.element(&relative.to_le_bytes());
        if size_prefixed {
            let size = self.size();
            self.element(&size.to_le_bytes());
        }
        self.vtables.clear();
        if self.failed {
            return None;
        }
        Some(self.rev.iter().rev().copied().collect())
    }
}

fn bytes<const N: usize>(buffer: &[u8], at: usize) -> Option<[u8; N]> {
    buffer.get(at..)?.get(..N)?.try_into().ok()
}

/// A table inside a buffer. Every access checks bounds, alignment and
/// the vtable, so a malformed buffer yields `None` and never panics.
/// Access methods return `Option<Option<T>>`: the outer `None` is
/// a malformed buffer and the inner `None` is an absent field.
#[derive(Clone, Copy, Debug)]
pub struct Table<'a> {
    data: &'a [u8],
    at: usize,
    size: usize,
    fields: &'a [u8],
}

/// Position and length of a vector.
#[derive(Clone, Copy, Debug)]
pub struct Vector {
    pub start: usize,
    pub len: usize,
}

impl<'a> Table<'a> {
    /// The root of a size-prefixed buffer.
    pub fn root(data: &'a [u8]) -> Option<Self> {
        if u32::from_le_bytes(bytes(data, 0)?) as usize != data.len().checked_sub(4)? {
            return None;
        }
        Self::follow(data, 4)
    }

    /// The root of a buffer without a size prefix.
    pub fn plain_root(data: &'a [u8]) -> Option<Self> {
        Self::follow(data, 0)
    }

    // Follow the unsigned offset stored at `link` to a table.
    fn follow(data: &'a [u8], link: usize) -> Option<Self> {
        let at = Self::target(data, link)?;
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

    fn target(data: &[u8], link: usize) -> Option<usize> {
        let delta = u32::from_le_bytes(bytes(data, link)?) as usize;
        let pos = link.checked_add(delta)?;
        (delta >= 4 && pos.is_multiple_of(4) && pos < data.len()).then_some(pos)
    }

    fn place(&self, slot: u16, width: usize, align: usize) -> Option<Option<usize>> {
        let id = usize::from(slot - 4) / 2;
        if 2 * id >= self.fields.len() {
            return Some(None);
        }
        let off = usize::from(u16::from_le_bytes(bytes(self.fields, id * 2)?));
        if off == 0 {
            return Some(None);
        }
        let pos = self.at + off;
        (off >= 4 && off + width <= self.size && pos.is_multiple_of(align)).then_some(Some(pos))
    }

    pub fn f64_or(&self, slot: u16, default: f64) -> Option<f64> {
        match self.place(slot, 8, 8)? {
            None => Some(default),
            Some(pos) => Some(f64::from_le_bytes(bytes(self.data, pos)?)),
        }
    }

    pub fn i32_or(&self, slot: u16, default: i32) -> Option<i32> {
        match self.place(slot, 4, 4)? {
            None => Some(default),
            Some(pos) => Some(i32::from_le_bytes(bytes(self.data, pos)?)),
        }
    }

    pub fn u8_or(&self, slot: u16, default: u8) -> Option<u8> {
        match self.place(slot, 1, 1)? {
            None => Some(default),
            Some(pos) => Some(self.data[pos]),
        }
    }

    pub fn table(&self, slot: u16) -> Option<Option<Table<'a>>> {
        match self.place(slot, 4, 4)? {
            None => Some(None),
            Some(pos) => Some(Some(Self::follow(self.data, pos)?)),
        }
    }

    /// A struct stored inline in the table (for example `AgentKey`).
    pub fn inline_struct(&self, slot: u16, size: usize, align: usize) -> Option<Option<&'a [u8]>> {
        match self.place(slot, size, align)? {
            None => Some(None),
            Some(pos) => Some(Some(self.data.get(pos..pos + size)?)),
        }
    }

    pub fn vector(&self, slot: u16, element: usize, align: usize) -> Option<Option<Vector>> {
        let Some(pos) = self.place(slot, 4, 4)? else {
            return Some(None);
        };
        let at = Self::target(self.data, pos)?;
        let len = u32::from_le_bytes(bytes(self.data, at)?) as usize;
        let start = at + 4;
        let end = len.checked_mul(element)?.checked_add(start)?;
        (end <= self.data.len() && start.is_multiple_of(align))
            .then_some(Some(Vector { start, len }))
    }

    pub fn string(&self, slot: u16) -> Option<Option<&'a str>> {
        let Some(v) = self.vector(slot, 1, 1)? else {
            return Some(None);
        };
        // The terminator after the last character is part of the format.
        (*self.data.get(v.start + v.len)? == 0).then_some(())?;
        let text = std::str::from_utf8(&self.data[v.start..v.start + v.len]).ok()?;
        Some(Some(text))
    }

    /// Table `index` of a vector of offsets.
    pub fn element_table(&self, v: Vector, index: usize) -> Option<Table<'a>> {
        (index < v.len).then_some(())?;
        Self::follow(self.data, v.start + 4 * index)
    }

    /// The bytes of struct `index` in a vector of fixed-size structs.
    pub fn element_bytes(&self, v: Vector, size: usize, index: usize) -> Option<&'a [u8]> {
        (index < v.len).then_some(())?;
        self.data.get(v.start + size * index..)?.get(..size)
    }
}
