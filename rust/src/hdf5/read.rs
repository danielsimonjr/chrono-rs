//! HDF5 reader for untrusted bytes (File Format Specification 3.0).
//!
//! Every count, offset and length read from the file is checked against the file
//! length before it is used, allocations are bounded, and cyclic structures (header
//! continuations, B-tree siblings, group links) stop at fixed limits. Structures
//! outside the supported subset give [Error::Unsupported] with the structure's name.
use super::inflate::inflate;
use super::{Error, Result};
use std::cell::{Cell, RefCell};
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

/// Largest decoded dataset, in bytes, and largest element count times 8, so that its
/// conversion to `f64` is bounded too (16 MiB). One read of a hostile file then stays
/// well below the 96 MiB that a WebAssembly call may use.
pub const MAX_DATA: usize = 1 << 24;
/// Largest ratio of DEFLATE output to input (RFC 1951 length codes: 258 bytes per 2 bits).
const DEFLATE_RATIO: usize = 1032;
const MAX_DEPTH: usize = 32;
const MAX_MESSAGES: usize = 1 << 16;
const MAX_RANK: usize = 32;

/// Jenkins lookup3 `hashlittle` with seed 0: the checksum of version 2 structures.
pub(crate) fn lookup3(key: &[u8]) -> u32 {
    let mut a = 0xdeadbeefu32.wrapping_add(key.len() as u32);
    let (mut b, mut c) = (a, a);
    let word = |s: &[u8]| -> u32 {
        let mut w = [0u8; 4];
        w[..s.len()].copy_from_slice(s);
        u32::from_le_bytes(w)
    };
    let mut rest = key;
    while rest.len() > 12 {
        a = a.wrapping_add(word(&rest[0..4]));
        b = b.wrapping_add(word(&rest[4..8]));
        c = c.wrapping_add(word(&rest[8..12]));
        a = a.wrapping_sub(c) ^ c.rotate_left(4);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ a.rotate_left(6);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ b.rotate_left(8);
        b = b.wrapping_add(a);
        a = a.wrapping_sub(c) ^ c.rotate_left(16);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ a.rotate_left(19);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ b.rotate_left(4);
        b = b.wrapping_add(a);
        rest = &rest[12..];
    }
    if rest.is_empty() {
        return c;
    }
    a = a.wrapping_add(word(&rest[..rest.len().min(4)]));
    if rest.len() > 4 {
        b = b.wrapping_add(word(&rest[4..rest.len().min(8)]));
    }
    if rest.len() > 8 {
        c = c.wrapping_add(word(&rest[8..]));
    }
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(14));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(11));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(25));
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(16));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(4));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(14));
    c ^= b;
    c.wrapping_sub(b.rotate_left(24))
}

#[derive(Clone, Copy)]
struct Cursor<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Cursor<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(n).ok_or(Error::Truncated)?;
        let s = self.data.get(self.pos..end).ok_or(Error::Truncated)?;
        self.pos = end;
        Ok(s)
    }
    fn skip(&mut self, n: usize) -> Result<()> {
        self.take(n).map(|_| ())
    }
    fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }
    fn u16(&mut self) -> Result<u16> {
        Ok(self.uint(2)? as u16)
    }
    fn u32(&mut self) -> Result<u32> {
        Ok(self.uint(4)? as u32)
    }
    /// Little-endian unsigned integer of 1 to 8 bytes.
    fn uint(&mut self, n: usize) -> Result<u64> {
        let s = self.take(n)?;
        Ok(s.iter().rev().fold(0u64, |v, &b| v << 8 | u64::from(b)))
    }
    fn remaining(&self) -> usize {
        self.data.len() - self.pos
    }
    fn align8(&mut self, start: usize) -> Result<()> {
        let pad = (8 - (self.pos - start) % 8) % 8;
        self.skip(pad)
    }
}

fn to_usize(v: u64) -> Result<usize> {
    usize::try_from(v).map_err(|_| Error::Limit("value exceeds the address space"))
}

fn cstr(bytes: &[u8]) -> String {
    let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    String::from_utf8_lossy(&bytes[..end]).into_owned()
}

/// Padding of a string datatype.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StringPadding {
    NullTerminate,
    NullPad,
    SpacePad,
}

/// Element type of a dataset or attribute.
#[derive(Clone, Debug, PartialEq)]
pub enum Datatype {
    /// Two's complement or unsigned integer of 1, 2, 4 or 8 bytes.
    Integer {
        size: usize,
        signed: bool,
        big_endian: bool,
    },
    /// IEEE 754 binary32 or binary64.
    Float { size: usize, big_endian: bool },
    /// Fixed-length string of `size` bytes.
    String {
        size: usize,
        padding: StringPadding,
        utf8: bool,
    },
    /// Variable-length string stored in a global heap.
    VarString { padding: StringPadding, utf8: bool },
    /// Record of named members at byte offsets.
    Compound { size: usize, members: Vec<Member> },
}

/// Member of a compound datatype.
#[derive(Clone, Debug, PartialEq)]
pub struct Member {
    pub name: String,
    pub offset: usize,
    pub datatype: Datatype,
}

impl Datatype {
    /// Bytes of one element in the file (16 for a variable-length string reference with
    /// 8-byte offsets).
    pub fn size(&self, offset_size: usize) -> usize {
        match self {
            Self::Integer { size, .. } | Self::Float { size, .. } | Self::String { size, .. } => {
                *size
            }
            Self::VarString { .. } => 8 + offset_size,
            Self::Compound { size, .. } => *size,
        }
    }

    fn parse(c: &mut Cursor, offset_size: usize, depth: usize) -> Result<Self> {
        if depth > 8 {
            return Err(Error::Unsupported("compound nesting deeper than 8"));
        }
        let head = c.u8()?;
        let (class, version) = (head & 0x0f, head >> 4);
        let bits = c.take(3)?;
        let flags = u32::from(bits[0]) | u32::from(bits[1]) << 8 | u32::from(bits[2]) << 16;
        let size = to_usize(u64::from(c.u32()?))?;
        if size == 0 && class != 9 {
            return Err(Error::Format("datatype of size 0"));
        }
        match class {
            0 => {
                let (bit_offset, precision) = (c.u16()?, c.u16()?);
                if ![1, 2, 4, 8].contains(&size)
                    || bit_offset != 0
                    || usize::from(precision) != 8 * size
                {
                    return Err(Error::Unsupported("integer with padding bits"));
                }
                Ok(Self::Integer {
                    size,
                    signed: flags & 8 != 0,
                    big_endian: flags & 1 != 0,
                })
            }
            1 => {
                if flags & 0x40 != 0 {
                    return Err(Error::Unsupported("VAX floating-point byte order"));
                }
                let p = c.take(12)?;
                let field = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
                let ieee = match size {
                    4 => (0, 32, 23, 8, 0, 23, 127),
                    8 => (0, 64, 52, 11, 0, 52, 1023),
                    _ => {
                        return Err(Error::Unsupported(
                            "floating point other than 32 or 64 bits",
                        ))
                    }
                };
                let bias = u32::from_le_bytes([p[8], p[9], p[10], p[11]]);
                let layout = (field(0), field(2), p[4], p[5], p[6], p[7], bias);
                let expected = (
                    ieee.0,
                    ieee.1,
                    ieee.2 as u8,
                    ieee.3 as u8,
                    ieee.4 as u8,
                    ieee.5 as u8,
                    ieee.6,
                );
                // Bits 8 to 15 hold the sign bit location: the top bit in IEEE 754.
                let sign = (flags >> 8) & 0xff;
                if layout != expected || (flags >> 4) & 3 != 2 || sign != u32::from(ieee.1) - 1 {
                    return Err(Error::Unsupported("non-IEEE floating-point layout"));
                }
                Ok(Self::Float {
                    size,
                    big_endian: flags & 1 != 0,
                })
            }
            3 => Ok(Self::String {
                size,
                padding: padding(flags & 0xf)?,
                utf8: charset(flags >> 4 & 0xf)?,
            }),
            6 => {
                let count = flags & 0xffff;
                if count == 0 {
                    return Err(Error::Format("compound without members"));
                }
                let mut members = Vec::new();
                for _ in 0..count {
                    let start = c.pos;
                    let name = if version == 3 {
                        let rest = &c.data[c.pos..];
                        let n = rest.iter().position(|&b| b == 0).ok_or(Error::Truncated)?;
                        let name = cstr(c.take(n + 1)?);
                        name
                    } else {
                        let rest = &c.data[c.pos..];
                        let n = rest.iter().position(|&b| b == 0).ok_or(Error::Truncated)?;
                        let name = cstr(c.take(n + 1)?);
                        c.align8(start)?;
                        name
                    };
                    let offset = match version {
                        1 | 2 => c.u32()? as usize,
                        3 => {
                            let width = (1..=8)
                                .find(|&w| w == 8 || size >> (8 * w) == 0)
                                .unwrap_or(8);
                            to_usize(c.uint(width)?)?
                        }
                        _ => return Err(Error::Unsupported("compound datatype version")),
                    };
                    if version == 1 {
                        let rank = c.u8()?;
                        c.skip(3 + 4 + 4 + 16)?;
                        if rank != 0 {
                            return Err(Error::Unsupported("array member of a compound"));
                        }
                    }
                    let datatype = Self::parse(c, offset_size, depth + 1)?;
                    let end = offset
                        .checked_add(datatype.size(offset_size))
                        .ok_or(Error::Truncated)?;
                    if end > size {
                        return Err(Error::Format("compound member outside its record"));
                    }
                    members
                        .try_reserve(1)
                        .map_err(|_| Error::Limit("compound members"))?;
                    members.push(Member {
                        name,
                        offset,
                        datatype,
                    });
                }
                Ok(Self::Compound { size, members })
            }
            9 => {
                if flags & 0xf != 1 {
                    return Err(Error::Unsupported("variable-length sequence"));
                }
                let base = Self::parse(c, offset_size, depth + 1)?;
                if !matches!(
                    base,
                    Self::Integer { size: 1, .. } | Self::String { size: 1, .. }
                ) {
                    return Err(Error::Format("variable-length string of wide characters"));
                }
                Ok(Self::VarString {
                    padding: padding(flags >> 4 & 0xf)?,
                    utf8: charset(flags >> 8 & 0xf)?,
                })
            }
            2 => Err(Error::Unsupported("time datatype")),
            4 => Err(Error::Unsupported("bitfield datatype")),
            5 => Err(Error::Unsupported("opaque datatype")),
            7 => Err(Error::Unsupported("reference datatype")),
            8 => Err(Error::Unsupported("enumeration datatype")),
            10 => Err(Error::Unsupported("array datatype")),
            _ => Err(Error::Unsupported("unknown datatype class")),
        }
    }
}

fn padding(v: u32) -> Result<StringPadding> {
    match v {
        0 => Ok(StringPadding::NullTerminate),
        1 => Ok(StringPadding::NullPad),
        2 => Ok(StringPadding::SpacePad),
        _ => Err(Error::Format("string padding")),
    }
}

fn charset(v: u32) -> Result<bool> {
    match v {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(Error::Format("character set")),
    }
}

/// Decoded elements of a dataset or attribute: raw bytes in the file's byte order.
#[derive(Clone, Debug, PartialEq)]
pub struct Value {
    pub datatype: Datatype,
    /// Dimension sizes; empty for a scalar.
    pub shape: Vec<u64>,
    pub bytes: Vec<u8>,
    offset_size: usize,
}

fn element_count(shape: &[u64]) -> Result<usize> {
    shape
        .iter()
        .try_fold(1usize, |n, &d| n.checked_mul(to_usize(d).ok()?))
        .ok_or(Error::Limit("element count"))
}

impl Value {
    /// Number of elements: the product of the dimensions, 1 for a scalar.
    pub fn len(&self) -> usize {
        element_count(&self.shape).unwrap_or(0)
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Integer or floating-point elements converted to `f64`, as HDF5 converts to
    /// `NATIVE_DOUBLE` (64-bit integers round to nearest).
    pub fn to_f64(&self) -> Result<Vec<f64>> {
        let size = self.datatype.size(self.offset_size);
        let mut out = Vec::new();
        out.try_reserve_exact(self.len())
            .map_err(|_| Error::Limit("allocation"))?;
        for e in self.bytes.chunks_exact(size) {
            out.push(number(&self.datatype, e)?);
        }
        Ok(out)
    }

    /// Integer elements; floating-point elements are refused, and so is an unsigned
    /// 64-bit value above `i64::MAX`.
    pub fn to_i64(&self) -> Result<Vec<i64>> {
        let Datatype::Integer {
            size,
            signed,
            big_endian,
        } = self.datatype
        else {
            return Err(Error::Type("expected an integer datatype"));
        };
        self.bytes
            .chunks_exact(size)
            .map(|e| {
                i64::try_from(integer(e, signed, big_endian))
                    .map_err(|_| Error::Limit("integer above i64::MAX"))
            })
            .collect()
    }

    /// One member of a compound value, as a value of the member's type.
    pub fn field(&self, name: &str) -> Result<Value> {
        let Datatype::Compound { size, members } = &self.datatype else {
            return Err(Error::Type("expected a compound datatype"));
        };
        let m = members
            .iter()
            .find(|m| m.name == name)
            .ok_or_else(|| Error::NotFound(name.to_owned()))?;
        let width = m.datatype.size(self.offset_size);
        let mut bytes = Vec::new();
        bytes
            .try_reserve_exact(self.len() * width)
            .map_err(|_| Error::Limit("allocation"))?;
        for record in self.bytes.chunks_exact(*size) {
            bytes.extend_from_slice(&record[m.offset..m.offset + width]);
        }
        Ok(Value {
            datatype: m.datatype.clone(),
            shape: self.shape.clone(),
            bytes,
            offset_size: self.offset_size,
        })
    }
}

fn integer(e: &[u8], signed: bool, big_endian: bool) -> i128 {
    let mut v: u64 = 0;
    let mut push = |b: u8| v = v << 8 | u64::from(b);
    if big_endian {
        e.iter().for_each(|&b| push(b));
    } else {
        e.iter().rev().for_each(|&b| push(b));
    }
    let bits = 8 * e.len() as u32;
    if signed && bits < 64 && v >> (bits - 1) & 1 == 1 {
        i128::from(v) - (1i128 << bits)
    } else if signed {
        i128::from(v as i64)
    } else {
        i128::from(v)
    }
}

fn number(t: &Datatype, e: &[u8]) -> Result<f64> {
    match *t {
        Datatype::Integer {
            signed, big_endian, ..
        } => Ok(integer(e, signed, big_endian) as f64),
        Datatype::Float {
            size: 4,
            big_endian,
        } => {
            let b = [e[0], e[1], e[2], e[3]];
            Ok(f64::from(if big_endian {
                f32::from_be_bytes(b)
            } else {
                f32::from_le_bytes(b)
            }))
        }
        Datatype::Float { big_endian, .. } => {
            let b: [u8; 8] = e.try_into().map_err(|_| Error::Truncated)?;
            Ok(if big_endian {
                f64::from_be_bytes(b)
            } else {
                f64::from_le_bytes(b)
            })
        }
        _ => Err(Error::Type("expected a numeric datatype")),
    }
}

/// Named attribute of a group or dataset.
#[derive(Clone, Debug, PartialEq)]
pub struct Attribute {
    pub name: String,
    pub value: Value,
}

#[derive(Clone, Debug, PartialEq)]
enum ChunkIndex {
    BTree(u64),
    Single {
        address: u64,
        filtered_size: Option<u64>,
        mask: u32,
    },
    Implicit(u64),
    FixedArray(u64),
}

#[derive(Clone, Debug, PartialEq)]
enum Layout {
    Compact(Vec<u8>),
    Contiguous { address: u64, size: u64 },
    Chunked { dims: Vec<u64>, index: ChunkIndex },
}

/// Filter of a chunked dataset's pipeline.
#[derive(Clone, Debug, PartialEq)]
pub struct Filter {
    /// 1 deflate, 2 shuffle; other identifiers are refused when data is read.
    pub id: u16,
    pub optional: bool,
    pub values: Vec<u32>,
}

/// Dataset object header: shape, type, storage and attributes. [File::read] decodes it.
#[derive(Clone, Debug, PartialEq)]
pub struct Dataset {
    pub shape: Vec<u64>,
    pub datatype: Datatype,
    pub filters: Vec<Filter>,
    pub attributes: Vec<Attribute>,
    layout: Layout,
}

impl Dataset {
    /// Chunk dimensions, or `None` for contiguous and compact storage.
    pub fn chunks(&self) -> Option<&[u64]> {
        match &self.layout {
            Layout::Chunked { dims, .. } => Some(dims),
            _ => None,
        }
    }

    pub fn attribute(&self, name: &str) -> Option<&Value> {
        self.attributes
            .iter()
            .find(|a| a.name == name)
            .map(|a| &a.value)
    }
}

/// Group object header: links in storage order and attributes.
#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    /// Link names with object header addresses.
    pub links: Vec<(String, u64)>,
    pub attributes: Vec<Attribute>,
}

impl Group {
    pub fn attribute(&self, name: &str) -> Option<&Value> {
        self.attributes
            .iter()
            .find(|a| a.name == name)
            .map(|a| &a.value)
    }
}

/// An object reached by a hard link.
#[derive(Clone, Debug, PartialEq)]
pub enum Object {
    Group(Group),
    Dataset(Dataset),
}

struct Message<'a> {
    kind: u16,
    flags: u8,
    data: &'a [u8],
}

/// An HDF5 file held in memory. Superblock versions 0 to 3 with 2-, 4- or 8-byte offsets.
pub struct File<'a> {
    bytes: &'a [u8],
    base: usize,
    offset_size: usize,
    length_size: usize,
    root: u64,
    superblock_version: u8,
    /// Global heap collections indexed so far, and their total size.
    heaps: RefCell<HashMap<u64, Rc<HeapObjects<'a>>>>,
    indexed: Cell<usize>,
}

type HeapObjects<'a> = HashMap<u32, &'a [u8]>;

const SIGNATURE: [u8; 8] = [0x89, b'H', b'D', b'F', b'\r', b'\n', 0x1a, b'\n'];

impl<'a> File<'a> {
    /// Find and check the superblock at offset 0, 512, 1024, 2048, ...
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let mut at = 0usize;
        let start = loop {
            if bytes.get(at..at + 8) == Some(&SIGNATURE) {
                break at;
            }
            at = if at == 0 {
                512
            } else {
                at.checked_mul(2).ok_or(Error::Signature("superblock"))?
            };
            if at + 8 > bytes.len() {
                return Err(Error::Signature("superblock"));
            }
        };
        let mut c = Cursor::new(bytes);
        c.pos = start + 8;
        let version = c.u8()?;
        let (offset_size, length_size, base, root);
        match version {
            0 | 1 => {
                c.skip(3)?;
                let shared = c.u8()?;
                offset_size = usize::from(c.u8()?);
                length_size = usize::from(c.u8()?);
                c.skip(1)?;
                let (leaf_k, internal_k) = (c.u16()?, c.u16()?);
                c.skip(4)?;
                if version == 1 {
                    c.skip(4)?;
                }
                check_sizes(offset_size, length_size)?;
                if shared != 0 || leaf_k == 0 || internal_k == 0 {
                    return Err(Error::Format("superblock version 0 fields"));
                }
                base = c.uint(offset_size)?;
                c.skip(3 * offset_size)?;
                c.skip(offset_size)?;
                root = c.uint(offset_size)?;
            }
            2 | 3 => {
                offset_size = usize::from(c.u8()?);
                length_size = usize::from(c.u8()?);
                c.skip(1)?;
                check_sizes(offset_size, length_size)?;
                base = c.uint(offset_size)?;
                let extension = c.uint(offset_size)?;
                c.skip(offset_size)?;
                root = c.uint(offset_size)?;
                let sum = c.u32()?;
                if lookup3(&bytes[start..c.pos - 4]) != sum {
                    return Err(Error::Checksum("superblock"));
                }
                if extension != undefined(offset_size) {
                    return Err(Error::Unsupported("superblock extension"));
                }
            }
            _ => return Err(Error::Unsupported("superblock version above 3")),
        }
        let base = to_usize(base)?;
        if base > bytes.len() {
            return Err(Error::Truncated);
        }
        Ok(Self {
            bytes,
            base,
            offset_size,
            length_size,
            root,
            superblock_version: version,
            heaps: RefCell::default(),
            indexed: Cell::new(0),
        })
    }

    pub fn superblock_version(&self) -> u8 {
        self.superblock_version
    }

    fn at(&self, address: u64) -> Result<Cursor<'a>> {
        if address == undefined(self.offset_size) {
            return Err(Error::Format("undefined address"));
        }
        let pos = self
            .base
            .checked_add(to_usize(address)?)
            .ok_or(Error::Truncated)?;
        if pos >= self.bytes.len() {
            return Err(Error::Truncated);
        }
        Ok(Cursor {
            data: self.bytes,
            pos,
        })
    }

    fn slice(&self, address: u64, len: u64) -> Result<&'a [u8]> {
        let mut c = self.at(address)?;
        c.take(to_usize(len)?)
    }

    fn offset(&self, c: &mut Cursor) -> Result<u64> {
        c.uint(self.offset_size)
    }

    fn length(&self, c: &mut Cursor) -> Result<u64> {
        c.uint(self.length_size)
    }

    fn messages(&self, address: u64) -> Result<Vec<Message<'a>>> {
        let mut c = self.at(address)?;
        let mut out = Vec::new();
        let mut blocks: Vec<(u64, u64)> = Vec::new();
        let mut seen = HashSet::new();
        let v2 = c.data.get(c.pos..c.pos + 4) == Some(b"OHDR");
        let push = |m: Message<'a>,
                    blocks: &mut Vec<(u64, u64)>,
                    out: &mut Vec<Message<'a>>|
         -> Result<()> {
            if out.len() >= MAX_MESSAGES {
                return Err(Error::Limit("object header messages"));
            }
            if m.kind == 0x10 {
                let mut d = Cursor::new(m.data);
                blocks.push((self.offset(&mut d)?, self.length(&mut d)?));
            } else {
                out.push(m);
            }
            Ok(())
        };
        let creation_order;
        if v2 {
            let start = c.pos;
            c.skip(4)?;
            if c.u8()? != 2 {
                return Err(Error::Unsupported("object header version"));
            }
            let flags = c.u8()?;
            creation_order = flags & 4 != 0;
            if flags & 0x20 != 0 {
                c.skip(16)?;
            }
            if flags & 0x10 != 0 {
                c.skip(4)?;
            }
            let size = to_usize(c.uint(1 << (flags & 3))?)?;
            let body = c.take(size)?;
            let sum = c.u32()?;
            if lookup3(&c.data[start..c.pos - 4]) != sum {
                return Err(Error::Checksum("object header"));
            }
            for m in messages_v2(body, creation_order)? {
                push(m, &mut blocks, &mut out)?;
            }
        } else {
            if c.u8()? != 1 {
                return Err(Error::Unsupported("object header version"));
            }
            c.skip(1 + 2 + 4)?;
            let size = c.u32()?;
            c.skip(4)?;
            creation_order = false;
            let body = c.take(to_usize(u64::from(size))?)?;
            for m in messages_v1(body)? {
                push(m, &mut blocks, &mut out)?;
            }
        }
        // Continuation blocks do not overlap, so together they fit in the file. Without
        // this bound, blocks that list each other's tails make the work quadratic.
        let mut continued = 0u64;
        let mut next = 0;
        while let Some(&(addr, len)) = blocks.get(next) {
            next += 1;
            if !seen.insert(addr) || seen.len() > 4096 {
                return Err(Error::Format("object header continuation cycle"));
            }
            continued = continued.saturating_add(len);
            if continued > self.bytes.len() as u64 {
                return Err(Error::Format("object header continuations overlap"));
            }
            let block = self.slice(addr, len)?;
            let found = if v2 {
                if block.len() < 8 || &block[..4] != b"OCHK" {
                    return Err(Error::Signature("OCHK"));
                }
                let (body, sum) = block.split_at(block.len() - 4);
                if lookup3(body).to_le_bytes() != sum {
                    return Err(Error::Checksum("object header continuation"));
                }
                messages_v2(&body[4..], creation_order)?
            } else {
                messages_v1(block)?
            };
            for m in found {
                push(m, &mut blocks, &mut out)?;
            }
        }
        Ok(out)
    }

    /// The object at a path such as `/body1/properties/cg`. Hard links only.
    pub fn get(&self, path: &str) -> Result<Object> {
        let mut address = self.root;
        let mut object = self.object(address)?;
        for (depth, part) in path.split('/').filter(|p| !p.is_empty()).enumerate() {
            if depth >= 64 {
                return Err(Error::Limit("path depth"));
            }
            let Object::Group(group) = &object else {
                return Err(Error::Type("path component is not a group"));
            };
            address = group
                .links
                .iter()
                .find(|(name, _)| name == part)
                .map(|(_, a)| *a)
                .ok_or_else(|| Error::NotFound(path.to_owned()))?;
            object = self.object(address)?;
        }
        Ok(object)
    }

    pub fn group(&self, path: &str) -> Result<Group> {
        match self.get(path)? {
            Object::Group(g) => Ok(g),
            Object::Dataset(_) => Err(Error::Type("expected a group")),
        }
    }

    pub fn dataset(&self, path: &str) -> Result<Dataset> {
        match self.get(path)? {
            Object::Dataset(d) => Ok(d),
            Object::Group(_) => Err(Error::Type("expected a dataset")),
        }
    }

    /// Decode the object header at a file address.
    pub fn object(&self, address: u64) -> Result<Object> {
        let messages = self.messages(address)?;
        let mut attributes = Vec::new();
        let (mut shape, mut datatype, mut layout, mut filters) = (None, None, None, Vec::new());
        let mut links = Vec::new();
        let mut group = false;
        for m in &messages {
            let mut c = Cursor::new(m.data);
            if m.flags & 2 != 0 && matches!(m.kind, 1 | 3 | 0xb | 0xc) {
                return Err(Error::Unsupported("shared object header message"));
            }
            match m.kind {
                0x01 => shape = Some(dataspace(&mut c, self.length_size)?),
                0x03 => datatype = Some(Datatype::parse(&mut c, self.offset_size, 0)?),
                0x08 => layout = Some(self.layout(&mut c)?),
                0x0b => filters = pipeline(&mut c)?,
                0x0c => attributes.push(self.attribute(&mut c)?),
                0x11 => {
                    group = true;
                    let (tree, heap) = (self.offset(&mut c)?, self.offset(&mut c)?);
                    self.symbol_table(tree, heap, &mut links)?;
                }
                0x02 => {
                    group = true;
                    c.skip(1)?;
                    let flags = c.u8()?;
                    if flags & 1 != 0 {
                        c.skip(8)?;
                    }
                    if self.offset(&mut c)? != undefined(self.offset_size) {
                        return Err(Error::Unsupported("dense link storage"));
                    }
                }
                0x06 => {
                    group = true;
                    links.push(self.link(&mut c)?);
                }
                0x15 => {
                    c.skip(1)?;
                    let flags = c.u8()?;
                    if flags & 1 != 0 {
                        c.skip(2)?;
                    }
                    if self.offset(&mut c)? != undefined(self.offset_size) {
                        return Err(Error::Unsupported("dense attribute storage"));
                    }
                }
                0x0a => group = true,
                // Fill value, modification times, comment, reference count and
                // B-tree K values do not change the decoded data.
                0x04 | 0x05 | 0x0d | 0x0e | 0x12 | 0x13 | 0x16 => {}
                // Bit 3: "fail if unknown" (HDF5 format specification, IV.A.1).
                _ if m.flags & 8 != 0 => {
                    return Err(Error::Unsupported("unknown object header message"))
                }
                _ => {}
            }
        }
        if let Some(layout) = layout {
            let shape = shape.ok_or(Error::Format("dataset without dataspace"))?;
            let datatype = datatype.ok_or(Error::Format("dataset without datatype"))?;
            return Ok(Object::Dataset(Dataset {
                shape,
                datatype,
                filters,
                attributes,
                layout,
            }));
        }
        if group || address == self.root {
            return Ok(Object::Group(Group { links, attributes }));
        }
        Err(Error::Unsupported("committed datatype or unknown object"))
    }

    fn link(&self, c: &mut Cursor) -> Result<(String, u64)> {
        if c.u8()? != 1 {
            return Err(Error::Unsupported("link message version"));
        }
        let flags = c.u8()?;
        let kind = if flags & 8 != 0 { c.u8()? } else { 0 };
        if flags & 4 != 0 {
            c.skip(8)?;
        }
        if flags & 0x10 != 0 {
            c.skip(1)?;
        }
        let len = to_usize(c.uint(1 << (flags & 3))?)?;
        let name = String::from_utf8_lossy(c.take(len)?).into_owned();
        match kind {
            0 => Ok((name, self.offset(c)?)),
            1 => Err(Error::Unsupported("soft link")),
            _ => Err(Error::Unsupported("external or user-defined link")),
        }
    }

    fn symbol_table(&self, tree: u64, heap: u64, links: &mut Vec<(String, u64)>) -> Result<()> {
        let mut h = self.at(heap)?;
        if h.take(4)? != b"HEAP" || h.u8()? != 0 {
            return Err(Error::Signature("HEAP"));
        }
        h.skip(3)?;
        let size = self.length(&mut h)?;
        self.length(&mut h)?;
        let names = self.slice(self.offset(&mut h)?, size)?;
        let mut seen = HashSet::new();
        // Names of distinct links do not overlap, so together they fit in the heap.
        let mut budget = names.len();
        self.group_node(tree, names, links, &mut seen, &mut budget, 0)
    }

    fn group_node(
        &self,
        address: u64,
        names: &[u8],
        links: &mut Vec<(String, u64)>,
        seen: &mut HashSet<u64>,
        budget: &mut usize,
        depth: usize,
    ) -> Result<()> {
        if depth > MAX_DEPTH || !seen.insert(address) {
            return Err(Error::Format("B-tree cycle or depth"));
        }
        let mut c = self.at(address)?;
        if c.take(4)? != b"TREE" || c.u8()? != 0 {
            return Err(Error::Signature("group B-tree node"));
        }
        let level = c.u8()?;
        let entries = c.u16()?;
        c.skip(2 * self.offset_size)?;
        for _ in 0..entries {
            self.length(&mut c)?;
            let child = self.offset(&mut c)?;
            if level > 0 {
                self.group_node(child, names, links, seen, budget, depth + 1)?;
                continue;
            }
            let mut s = self.at(child)?;
            if s.take(4)? != b"SNOD" || s.u8()? != 1 {
                return Err(Error::Signature("SNOD"));
            }
            s.skip(1)?;
            for _ in 0..s.u16()? {
                let name_at = to_usize(self.offset(&mut s)?)?;
                let header = self.offset(&mut s)?;
                let cache = s.u32()?;
                s.skip(20)?;
                if cache == 2 {
                    return Err(Error::Unsupported("soft link"));
                }
                let raw = names.get(name_at..).ok_or(Error::Truncated)?;
                let raw = &raw[..raw.iter().position(|&b| b == 0).unwrap_or(raw.len())];
                let name = String::from_utf8_lossy(raw).into_owned();
                *budget = budget
                    .checked_sub(raw.len() + 1)
                    .ok_or(Error::Limit("group link names"))?;
                if links.len() >= MAX_MESSAGES {
                    return Err(Error::Limit("group links"));
                }
                links.push((name, header));
            }
        }
        Ok(())
    }

    fn attribute(&self, c: &mut Cursor) -> Result<Attribute> {
        let version = c.u8()?;
        c.skip(1)?;
        let (name_len, type_len, space_len) = (c.u16()?, c.u16()?, c.u16()?);
        if version == 3 {
            c.skip(1)?;
        } else if version != 1 && version != 2 {
            return Err(Error::Unsupported("attribute message version"));
        }
        let pad = |n: u16| {
            if version == 1 {
                (usize::from(n) + 7) & !7
            } else {
                usize::from(n)
            }
        };
        let name = cstr(c.take(pad(name_len))?);
        let datatype = Datatype::parse(
            &mut Cursor::new(c.take(pad(type_len))?),
            self.offset_size,
            0,
        )?;
        let shape = dataspace(&mut Cursor::new(c.take(pad(space_len))?), self.length_size)?;
        let n = element_count(&shape)?
            .checked_mul(datatype.size(self.offset_size))
            .ok_or(Error::Limit("size"))?;
        let bytes = c.take(n)?.to_vec();
        let value = self.resolve(Value {
            datatype,
            shape,
            bytes,
            offset_size: self.offset_size,
        })?;
        Ok(Attribute { name, value })
    }

    fn layout(&self, c: &mut Cursor) -> Result<Layout> {
        let version = c.u8()?;
        match version {
            1 | 2 => {
                let rank = usize::from(c.u8()?);
                let class = c.u8()?;
                c.skip(5)?;
                if class != 1 || rank > MAX_RANK {
                    return Err(Error::Unsupported(
                        "layout version 1 or 2 other than contiguous",
                    ));
                }
                let address = self.offset(c)?;
                let mut size = 1u64;
                for _ in 0..rank {
                    size = size
                        .checked_mul(u64::from(c.u32()?))
                        .ok_or(Error::Limit("size"))?;
                }
                Ok(Layout::Contiguous { address, size })
            }
            3 | 4 => match c.u8()? {
                0 => {
                    let n = usize::from(c.u16()?);
                    Ok(Layout::Compact(c.take(n)?.to_vec()))
                }
                1 => Ok(Layout::Contiguous {
                    address: self.offset(c)?,
                    size: self.length(c)?,
                }),
                2 if version == 3 => {
                    let rank = usize::from(c.u8()?);
                    if !(2..=MAX_RANK).contains(&rank) {
                        return Err(Error::Format("chunk rank"));
                    }
                    let tree = self.offset(c)?;
                    let dims = (0..rank - 1)
                        .map(|_| c.u32().map(u64::from))
                        .collect::<Result<Vec<_>>>()?;
                    c.u32()?;
                    Ok(Layout::Chunked {
                        dims,
                        index: ChunkIndex::BTree(tree),
                    })
                }
                2 => {
                    let flags = c.u8()?;
                    let rank = usize::from(c.u8()?);
                    let width = usize::from(c.u8()?);
                    if !(2..=MAX_RANK).contains(&rank) || !(1..=8).contains(&width) {
                        return Err(Error::Format("chunk rank"));
                    }
                    let dims = (0..rank - 1)
                        .map(|_| c.uint(width))
                        .collect::<Result<Vec<_>>>()?;
                    c.uint(width)?;
                    let index = match c.u8()? {
                        1 => {
                            let filtered = if flags & 2 != 0 {
                                Some((self.length(c)?, c.u32()?))
                            } else {
                                None
                            };
                            let address = self.offset(c)?;
                            ChunkIndex::Single {
                                address,
                                filtered_size: filtered.map(|f| f.0),
                                mask: filtered.map_or(0, |f| f.1),
                            }
                        }
                        2 => ChunkIndex::Implicit(self.offset(c)?),
                        3 => {
                            c.skip(1)?;
                            ChunkIndex::FixedArray(self.offset(c)?)
                        }
                        4 => return Err(Error::Unsupported("extensible array chunk index")),
                        5 => return Err(Error::Unsupported("version 2 B-tree chunk index")),
                        _ => return Err(Error::Format("chunk index type")),
                    };
                    Ok(Layout::Chunked { dims, index })
                }
                3 => Err(Error::Unsupported("virtual dataset layout")),
                _ => Err(Error::Format("layout class")),
            },
            _ => Err(Error::Unsupported("layout message version")),
        }
    }

    /// Decode all elements of a dataset.
    pub fn read(&self, dataset: &Dataset) -> Result<Value> {
        let size = dataset.datatype.size(self.offset_size);
        let count = element_count(&dataset.shape)?;
        let total = count
            .checked_mul(size)
            .ok_or(Error::Limit("dataset size"))?;
        if total > MAX_DATA
            || count > MAX_DATA / 8
            || total > self.bytes.len().saturating_mul(DEFLATE_RATIO)
        {
            return Err(Error::Limit("dataset size"));
        }
        let bytes = match &dataset.layout {
            Layout::Compact(data) => data.get(..total).ok_or(Error::Truncated)?.to_vec(),
            Layout::Contiguous {
                address,
                size: stored,
            } => {
                if *address == undefined(self.offset_size) {
                    zeros(total)?
                } else {
                    if *stored < total as u64 {
                        return Err(Error::Format("contiguous storage smaller than the dataset"));
                    }
                    self.slice(*address, total as u64)?.to_vec()
                }
            }
            Layout::Chunked { dims, index } => self.chunked(dataset, dims, index, total)?,
        };
        self.resolve(Value {
            datatype: dataset.datatype.clone(),
            shape: dataset.shape.clone(),
            bytes,
            offset_size: self.offset_size,
        })
    }

    /// Read a numeric dataset at a path as `f64`.
    pub fn read_f64(&self, path: &str) -> Result<Vec<f64>> {
        self.read(&self.dataset(path)?)?.to_f64()
    }

    /// The number of global heap collections indexed so far and their total size in bytes. Each collection is
    /// indexed once per [File], whatever the number of references to it.
    pub fn indexed_heaps(&self) -> (usize, usize) {
        (self.heaps.borrow().len(), self.indexed.get())
    }

    /// Strings of a fixed- or variable-length string value, with padding removed.
    pub fn strings(&self, value: &Value) -> Result<Vec<String>> {
        let strip = |b: &[u8], p: StringPadding| -> String {
            let s = match p {
                StringPadding::NullTerminate => {
                    &b[..b.iter().position(|&x| x == 0).unwrap_or(b.len())]
                }
                StringPadding::NullPad => {
                    &b[..b.iter().rposition(|&x| x != 0).map_or(0, |i| i + 1)]
                }
                StringPadding::SpacePad => {
                    &b[..b.iter().rposition(|&x| x != b' ').map_or(0, |i| i + 1)]
                }
            };
            String::from_utf8_lossy(s).into_owned()
        };
        match value.datatype {
            Datatype::String { size, padding, .. } => Ok(value
                .bytes
                .chunks_exact(size)
                .map(|e| strip(e, padding))
                .collect()),
            Datatype::VarString { padding, .. } => {
                let mut out = Vec::new();
                self.var_strings(&value.bytes, |data| out.push(strip(data, padding)))?;
                Ok(out)
            }
            _ => Err(Error::Type("expected a string datatype")),
        }
    }

    /// Visit the heap bytes of each variable-length string reference. Many references
    /// may name one heap object, so the text of all of them together is limited to
    /// [MAX_DATA] bytes. Each global heap collection is indexed once per [File], and the
    /// indexed collections together may not be larger than the file, as they are when
    /// they do not overlap.
    fn var_strings(&self, references: &[u8], mut visit: impl FnMut(&'a [u8])) -> Result<()> {
        let mut total = 0usize;
        for e in references.chunks_exact(8 + self.offset_size) {
            let mut c = Cursor::new(e);
            let len = c.u32()?;
            let collection = self.offset(&mut c)?;
            let index = c.u32()?;
            total = total
                .checked_add(len as usize)
                .filter(|&t| t <= MAX_DATA)
                .ok_or(Error::Limit("variable-length string data"))?;
            if len == 0 {
                visit(&[]);
                continue;
            }
            let known = self.heaps.borrow().get(&collection).cloned();
            let objects = match known {
                Some(objects) => objects,
                None => {
                    let (objects, size) = self.heap_collection(collection)?;
                    let indexed = self.indexed.get().saturating_add(size);
                    if indexed > self.bytes.len() {
                        return Err(Error::Limit("global heap collections"));
                    }
                    self.indexed.set(indexed);
                    let objects = Rc::new(objects);
                    self.heaps.borrow_mut().insert(collection, objects.clone());
                    objects
                }
            };
            let data = objects
                .get(&index)
                .ok_or(Error::Format("global heap object not found"))?;
            visit(
                data.get(..len as usize)
                    .ok_or(Error::Format("global heap object shorter than its string"))?,
            );
        }
        Ok(())
    }

    /// Check variable-length string references now, so that a [Value] never refers to
    /// a missing heap object or to more text than [MAX_DATA].
    fn resolve(&self, value: Value) -> Result<Value> {
        if matches!(value.datatype, Datatype::VarString { .. }) {
            self.var_strings(&value.bytes, |_| {})?;
        }
        Ok(value)
    }

    /// The objects of a global heap collection by index, and the collection size. The
    /// scan stops at the free space (index 0) or at the first malformed object; the
    /// first object of an index wins.
    fn heap_collection(&self, collection: u64) -> Result<(HeapObjects<'a>, usize)> {
        let mut c = self.at(collection)?;
        if c.take(4)? != b"GCOL" || c.u8()? != 1 {
            return Err(Error::Signature("GCOL"));
        }
        c.skip(3)?;
        let size = to_usize(self.length(&mut c)?)?;
        let start = c.pos - 8 - self.length_size;
        let end = start.checked_add(size).ok_or(Error::Truncated)?;
        let mut h = Cursor {
            data: c.data.get(..end).ok_or(Error::Truncated)?,
            pos: c.pos,
        };
        let mut objects = HashMap::new();
        while h.remaining() >= 8 + self.length_size {
            let id = h.u16()?;
            h.skip(6)?;
            let n = to_usize(self.length(&mut h)?)?;
            if id == 0 {
                break;
            }
            let Ok(data) = h.take(n) else { break };
            objects.entry(u32::from(id)).or_insert(data);
            if h.skip((8 - n % 8) % 8).is_err() {
                break;
            }
        }
        Ok((objects, size))
    }

    fn chunked(
        &self,
        dataset: &Dataset,
        dims: &[u64],
        index: &ChunkIndex,
        total: usize,
    ) -> Result<Vec<u8>> {
        let shape = &dataset.shape;
        if dims.len() != shape.len() || dims.contains(&0) {
            return Err(Error::Format("chunk dimensions"));
        }
        let size = dataset.datatype.size(self.offset_size);
        let chunk_bytes = element_count(dims)?
            .checked_mul(size)
            .ok_or(Error::Limit("chunk size"))?;
        if chunk_bytes > MAX_DATA {
            return Err(Error::Limit("chunk size"));
        }
        let mut out = zeros(total)?;
        let grid: Vec<u64> = shape
            .iter()
            .zip(dims)
            .map(|(&s, &d)| s.div_ceil(d))
            .collect();
        // Each chunk is decoded once, and edge chunks may extend past the data set, so
        // the decoded bytes are limited to twice the data limit. One bit per chunk of the
        // grid marks the chunks seen: the grid has at most as many chunks as the data set
        // has elements, so the marks take at most MAX_DATA / 8 bytes.
        let chunks = element_count(&grid)?;
        let mut placed = Vec::new();
        placed
            .try_reserve_exact(chunks.div_ceil(64))
            .map_err(|_| Error::Limit("allocation"))?;
        placed.resize(chunks.div_ceil(64), 0u64);
        let mut decoded = 0usize;
        let mut place =
            |out: &mut Vec<u8>, origin: &[u64], stored: &[u8], mask: u32| -> Result<()> {
                if origin.iter().zip(dims).any(|(o, d)| o % d != 0)
                    || origin.iter().zip(shape).any(|(o, s)| o >= s)
                {
                    return Err(Error::Format("chunk offset"));
                }
                let k = origin
                    .iter()
                    .zip(dims)
                    .zip(&grid)
                    .fold(0usize, |k, ((o, d), g)| k * *g as usize + (o / d) as usize);
                let (word, bit) = (k / 64, 1u64 << (k % 64));
                if placed[word] & bit != 0 {
                    return Err(Error::Format("chunk stored twice"));
                }
                placed[word] |= bit;
                decoded = decoded
                    .checked_add(chunk_bytes)
                    .filter(|&d| d <= 2 * MAX_DATA)
                    .ok_or(Error::Limit("decoded chunk bytes"))?;
                let data = self.unfilter(&dataset.filters, stored, mask, chunk_bytes)?;
                copy_chunk(out, &data, shape, dims, origin, size);
                Ok(())
            };
        match *index {
            ChunkIndex::BTree(tree) => {
                if tree != undefined(self.offset_size) {
                    let mut seen = HashSet::new();
                    self.chunk_node(
                        tree,
                        dims.len(),
                        &mut seen,
                        0,
                        &mut |origin, addr, n, mask| {
                            place(&mut out, origin, self.slice(addr, n)?, mask)
                        },
                    )?;
                }
            }
            ChunkIndex::Single {
                address,
                filtered_size,
                mask,
            } => {
                if address != undefined(self.offset_size) {
                    let n = filtered_size.unwrap_or(chunk_bytes as u64);
                    place(
                        &mut out,
                        &vec![0; dims.len()],
                        self.slice(address, n)?,
                        mask,
                    )?;
                }
            }
            ChunkIndex::Implicit(address) => {
                if !dataset.filters.is_empty() {
                    return Err(Error::Format("implicit chunk index with filters"));
                }
                if address != undefined(self.offset_size) {
                    let mut origin = vec![0; dims.len()];
                    for k in 0..chunk_count(&grid)? {
                        chunk_origin(k, &grid, dims, &mut origin);
                        let at = (k as u64)
                            .checked_mul(chunk_bytes as u64)
                            .and_then(|o| o.checked_add(address));
                        place(
                            &mut out,
                            &origin,
                            self.slice(at.ok_or(Error::Truncated)?, chunk_bytes as u64)?,
                            0,
                        )?;
                    }
                }
            }
            ChunkIndex::FixedArray(header) => {
                let entries = self.fixed_array(header, !dataset.filters.is_empty())?;
                let count = chunk_count(&grid)?;
                if entries.len() < count {
                    return Err(Error::Format("fixed array shorter than the chunk grid"));
                }
                let mut origin = vec![0; dims.len()];
                for (k, (addr, n, mask)) in entries.into_iter().take(count).enumerate() {
                    if addr != undefined(self.offset_size) {
                        chunk_origin(k, &grid, dims, &mut origin);
                        place(
                            &mut out,
                            &origin,
                            self.slice(addr, n.unwrap_or(chunk_bytes as u64))?,
                            mask,
                        )?;
                    }
                }
            }
        }
        Ok(out)
    }

    #[allow(clippy::type_complexity)]
    fn chunk_node(
        &self,
        address: u64,
        rank: usize,
        seen: &mut HashSet<u64>,
        depth: usize,
        visit: &mut dyn FnMut(&[u64], u64, u64, u32) -> Result<()>,
    ) -> Result<()> {
        if depth > MAX_DEPTH || !seen.insert(address) {
            return Err(Error::Format("B-tree cycle or depth"));
        }
        let mut c = self.at(address)?;
        if c.take(4)? != b"TREE" || c.u8()? != 1 {
            return Err(Error::Signature("chunk B-tree node"));
        }
        let level = c.u8()?;
        let entries = c.u16()?;
        c.skip(2 * self.offset_size)?;
        for _ in 0..entries {
            let stored = c.u32()?;
            let mask = c.u32()?;
            let origin = (0..rank).map(|_| c.uint(8)).collect::<Result<Vec<_>>>()?;
            c.uint(8)?;
            let child = self.offset(&mut c)?;
            if level > 0 {
                self.chunk_node(child, rank, seen, depth + 1, visit)?;
            } else {
                visit(&origin, child, u64::from(stored), mask)?;
            }
        }
        Ok(())
    }

    #[allow(clippy::type_complexity)]
    fn fixed_array(&self, header: u64, filtered: bool) -> Result<Vec<(u64, Option<u64>, u32)>> {
        let mut c = self.at(header)?;
        let start = c.pos;
        if c.take(4)? != b"FAHD" || c.u8()? != 0 {
            return Err(Error::Signature("FAHD"));
        }
        let client = c.u8()?;
        let entry = usize::from(c.u8()?);
        let page_bits = c.u8()?;
        let count = self.length(&mut c)?;
        let block = self.offset(&mut c)?;
        if lookup3(&c.data[start..c.pos]) != c.u32()? {
            return Err(Error::Checksum("fixed array header"));
        }
        if client != u8::from(filtered) {
            return Err(Error::Format("fixed array client"));
        }
        if page_bits < 64 && count > 1u64 << page_bits {
            return Err(Error::Unsupported("paged fixed array chunk index"));
        }
        // An entry is a chunk address, followed for filtered chunks by the chunk size
        // (1 to 8 bytes) and the filter mask (4 bytes).
        let entry_ok = if filtered {
            (self.offset_size + 5..=self.offset_size + 12).contains(&entry)
        } else {
            entry == self.offset_size
        };
        if !entry_ok {
            return Err(Error::Format("fixed array entry size"));
        }
        let count = to_usize(count)?;
        if count
            .checked_mul(entry)
            .is_none_or(|n| n > self.bytes.len())
        {
            return Err(Error::Truncated);
        }
        let mut d = self.at(block)?;
        let start = d.pos;
        if d.take(4)? != b"FADB" || d.u8()? != 0 || d.u8()? != client {
            return Err(Error::Signature("FADB"));
        }
        self.offset(&mut d)?;
        let mut out = Vec::with_capacity(count);
        for _ in 0..count {
            let mut e = Cursor::new(d.take(entry)?);
            let addr = self.offset(&mut e)?;
            if filtered {
                let width = entry
                    .checked_sub(self.offset_size + 4)
                    .filter(|w| (1..=8).contains(w));
                let n = e.uint(width.ok_or(Error::Format("fixed array entry"))?)?;
                out.push((addr, Some(n), e.u32()?));
            } else {
                out.push((addr, None, 0));
            }
        }
        if lookup3(&d.data[start..d.pos]) != d.u32()? {
            return Err(Error::Checksum("fixed array data block"));
        }
        Ok(out)
    }

    /// Undo the filter pipeline in reverse order; bit `i` of `mask` skips filter `i`.
    fn unfilter(
        &self,
        filters: &[Filter],
        stored: &[u8],
        mask: u32,
        expected: usize,
    ) -> Result<Vec<u8>> {
        let mut data = stored.to_vec();
        for (i, f) in filters.iter().enumerate().rev() {
            if i < 32 && mask >> i & 1 == 1 {
                continue;
            }
            data = match f.id {
                1 => {
                    let limit =
                        expected.min(data.len().saturating_mul(DEFLATE_RATIO).saturating_add(64));
                    inflate(&data, limit).ok_or(Error::Format("deflate stream"))?
                }
                2 => {
                    let width = f.values.first().copied().unwrap_or(1) as usize;
                    unshuffle(&data, width)
                }
                3 => return Err(Error::Unsupported("Fletcher-32 filter")),
                4 => return Err(Error::Unsupported("szip filter")),
                5 => return Err(Error::Unsupported("N-bit filter")),
                6 => return Err(Error::Unsupported("scale-offset filter")),
                _ => return Err(Error::Unsupported("third-party filter")),
            };
        }
        if data.len() != expected {
            return Err(Error::Format("decoded chunk size"));
        }
        Ok(data)
    }
}

fn check_sizes(offset: usize, length: usize) -> Result<()> {
    if [2, 4, 8].contains(&offset) && [2, 4, 8].contains(&length) {
        Ok(())
    } else {
        Err(Error::Unsupported(
            "offset or length size other than 2, 4 or 8",
        ))
    }
}

fn undefined(offset_size: usize) -> u64 {
    if offset_size >= 8 {
        u64::MAX
    } else {
        (1u64 << (8 * offset_size)) - 1
    }
}

fn zeros(n: usize) -> Result<Vec<u8>> {
    let mut v = Vec::new();
    v.try_reserve_exact(n)
        .map_err(|_| Error::Limit("allocation"))?;
    v.resize(n, 0);
    Ok(v)
}

fn messages_v1(body: &[u8]) -> Result<Vec<Message<'_>>> {
    let mut c = Cursor::new(body);
    let mut out = Vec::new();
    while c.remaining() >= 8 {
        let kind = c.u16()?;
        let size = usize::from(c.u16()?);
        let flags = c.u8()?;
        c.skip(3)?;
        let data = c.take(size)?;
        if kind != 0 {
            out.push(Message { kind, flags, data });
        }
    }
    Ok(out)
}

fn messages_v2(body: &[u8], creation_order: bool) -> Result<Vec<Message<'_>>> {
    let mut c = Cursor::new(body);
    let head = if creation_order { 6 } else { 4 };
    let mut out = Vec::new();
    while c.remaining() >= head {
        let kind = u16::from(c.u8()?);
        let size = usize::from(c.u16()?);
        let flags = c.u8()?;
        if creation_order {
            c.skip(2)?;
        }
        let data = c.take(size)?;
        if kind != 0 {
            out.push(Message { kind, flags, data });
        }
    }
    Ok(out)
}

fn dataspace(c: &mut Cursor, length_size: usize) -> Result<Vec<u64>> {
    let version = c.u8()?;
    let rank = usize::from(c.u8()?);
    let flags = c.u8()?;
    match version {
        1 => {
            c.skip(5)?;
        }
        2 => match c.u8()? {
            0 => return Ok(Vec::new()),
            1 => {}
            _ => return Ok(vec![0]),
        },
        _ => return Err(Error::Unsupported("dataspace version")),
    }
    if rank > MAX_RANK {
        return Err(Error::Limit("dataspace rank"));
    }
    let dims = (0..rank)
        .map(|_| c.uint(length_size))
        .collect::<Result<Vec<_>>>()?;
    let _ = flags;
    Ok(dims)
}

fn pipeline(c: &mut Cursor) -> Result<Vec<Filter>> {
    let version = c.u8()?;
    let count = c.u8()?;
    if version == 1 {
        c.skip(6)?;
    } else if version != 2 {
        return Err(Error::Unsupported("filter pipeline version"));
    }
    let mut filters = Vec::new();
    for _ in 0..count {
        let id = c.u16()?;
        let name_len = if version == 1 || id >= 256 {
            usize::from(c.u16()?)
        } else {
            0
        };
        let flags = c.u16()?;
        let n = usize::from(c.u16()?);
        let name = if version == 1 {
            (name_len + 7) & !7
        } else {
            name_len
        };
        c.skip(name)?;
        let values = (0..n).map(|_| c.u32()).collect::<Result<Vec<_>>>()?;
        if version == 1 && n % 2 == 1 {
            c.skip(4)?;
        }
        filters.push(Filter {
            id,
            optional: flags & 1 != 0,
            values,
        });
    }
    Ok(filters)
}

/// Number of chunks of a chunk grid, at most the limit of the chunk loops.
fn chunk_count(grid: &[u64]) -> Result<usize> {
    let n = element_count(grid)?;
    if n > MAX_MESSAGES * 64 {
        return Err(Error::Limit("chunk count"));
    }
    Ok(n)
}

/// Origin of chunk `k` of a row-major chunk grid with chunks of `dims` elements.
fn chunk_origin(mut k: usize, grid: &[u64], dims: &[u64], origin: &mut [u64]) {
    for ((o, &g), &d) in origin.iter_mut().zip(grid).zip(dims).rev() {
        let g = g as usize;
        *o = (k % g) as u64 * d;
        k /= g;
    }
}

fn unshuffle(data: &[u8], width: usize) -> Vec<u8> {
    if width <= 1 {
        return data.to_vec();
    }
    let n = data.len() / width;
    let mut out = data.to_vec();
    for i in 0..n {
        for b in 0..width {
            out[i * width + b] = data[b * n + i];
        }
    }
    out
}

/// Copy a decoded chunk into the dataset, clipping edge chunks.
fn copy_chunk(
    out: &mut [u8],
    chunk: &[u8],
    shape: &[u64],
    dims: &[u64],
    origin: &[u64],
    size: usize,
) {
    let rank = shape.len();
    let last = rank - 1;
    let run = (shape[last] - origin[last]).min(dims[last]) as usize * size;
    let mut index = vec![0u64; rank];
    loop {
        if (0..last).all(|k| origin[k] + index[k] < shape[k]) {
            let (mut src, mut dst) = (0u64, 0u64);
            for k in 0..rank {
                src = src * dims[k] + index[k];
                dst = dst * shape[k] + origin[k] + index[k];
            }
            let (src, dst) = (src as usize * size, dst as usize * size);
            out[dst..dst + run].copy_from_slice(&chunk[src..src + run]);
        }
        let mut k = last;
        loop {
            if k == 0 {
                return;
            }
            k -= 1;
            index[k] += 1;
            if index[k] < dims[k] {
                break;
            }
            index[k] = 0;
        }
    }
}
