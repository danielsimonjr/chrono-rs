// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChArchiveOutBinary` of `chrono/serialization/ChArchiveBinary.h` over the archive
//! [model](super::model): the byte stream of the compiled class on a little-endian
//! machine. The scalars, strings and counts are those of [super::binary]; an enum is its
//! `int`. An object written by value has only its members, and before them `typ`, the
//! registered name, `oID` and the ID when it is tracked. A pointer has `typ` and the
//! registered name (of a registered class), then `oID`, the ID and the members, or `rID`
//! and the ID, or `eID` and the external ID. The tags are strings.
//!
//! The compiled class writes a string up to its first NUL (ChArchiveBinary.cpp:107);
//! here the whole string, except with [ArchiveOutBinary::compiled_quirks].
//! [ArchiveIn::read_binary](super::archive_in::ArchiveIn::read_binary) is the reader.

use super::binary::{BinaryWriter, LongWidth};
use super::model::{Archive, ArchiveOut, ClassObject, NameValue, Sink, Value};

/// Largest stream that one archive writes, bytes.
pub const MAX_BYTES: usize = 8 << 20;

/// `ChArchiveOutBinary` writing into memory.
#[derive(Clone, Debug)]
pub struct ArchiveOutBinary {
    /// The pointer bookkeeping and settings (versions are written by default).
    pub archive: ArchiveOut,
    /// Cut a string at its first NUL, as compiled.
    pub compiled_quirks: bool,
    long: LongWidth,
    bytes: Vec<u8>,
}

struct Head {
    out: BinaryWriter,
    quirks: bool,
    room: usize,
    // A count that did not fit: array_pre has no result.
    full: bool,
}

impl ArchiveOutBinary {
    /// `ChArchiveOutBinary(stream)` on a platform with the given `unsigned long`.
    pub fn new(long: LongWidth) -> Self {
        Self {
            archive: ArchiveOut::new(),
            compiled_quirks: false,
            long,
            bytes: Vec::new(),
        }
    }

    /// `archive_out << CHNVP(value, name)`. After an error the stream and the pointer
    /// maps are those from before the call.
    pub fn write(&mut self, archive: &Archive, value: &NameValue) -> Result<(), String> {
        let before = self.archive.clone();
        let mut head = Head {
            out: BinaryWriter::new(self.long),
            quirks: self.compiled_quirks,
            room: MAX_BYTES - self.bytes.len(),
            full: false,
        };
        let result = self
            .archive
            .write(archive, &mut head, value)
            .and_then(|()| head.check(Some(())));
        match result {
            Ok(()) => self.bytes.append(&mut head.out.finish()),
            Err(_) => self.archive = before,
        }
        result
    }

    /// The stream written so far.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }
}

impl Head {
    fn check(&self, written: Option<()>) -> Result<(), String> {
        if written.is_none() || self.full || self.out.len() > self.room {
            Err("the binary archive is too long or holds a value that unsigned long cannot".into())
        } else {
            Ok(())
        }
    }

    fn string(&mut self, text: &str) -> Option<()> {
        let end = text.find('\0').filter(|_| self.quirks);
        self.out.string(&text[..end.unwrap_or(text.len())])
    }

    fn tagged(&mut self, tag: &str, id: u64) -> Option<()> {
        self.out.string(tag)?;
        self.out.u64(id)
    }
}

impl Sink for Head {
    fn scalar(&mut self, nv: &NameValue) -> Result<(), String> {
        let written = match &nv.value {
            Value::Bool(b) => self.out.bool(*b),
            Value::Int(i) => self.out.i32(*i),
            // As bits: a number that is not finite is written like any other.
            Value::Double(x) => self.out.u64(x.to_bits()),
            Value::Float(x) => self.out.u32(x.to_bits()),
            Value::Char(c) => self.out.char(*c),
            Value::Unsigned(u) => self.out.u32(*u),
            Value::UnsignedLong(u) => self.out.ulong(*u),
            Value::UnsignedLongLong(u) => self.out.u64(*u),
            Value::Text(s) => self.string(s),
            Value::Enum(e) => self.out.i32(e.value_as_int()),
            // The base class ignores getter and setter pairs.
            _ => Some(()),
        };
        self.check(written)
    }

    fn begin_object(
        &mut self,
        _nv: &NameValue,
        _index: usize,
        object: &ClassObject,
        tracked: bool,
        id: i64,
    ) -> Result<bool, String> {
        if tracked {
            let written = self
                .out
                .string("typ")
                .and_then(|()| self.string(object.registered_name()))
                .and_then(|()| self.tagged("oID", id as u64));
            self.check(written)?;
        }
        Ok(true)
    }

    fn begin_ref(
        &mut self,
        _nv: &NameValue,
        _index: Option<usize>,
        object: Option<&ClassObject>,
        already: bool,
        id: i64,
        external: usize,
    ) -> Result<bool, String> {
        let registered = object.map_or("", ClassObject::registered_name);
        let mut written = Some(());
        if !registered.is_empty() {
            written = self
                .out
                .string("typ")
                .and_then(|()| self.string(registered));
        }
        if !already {
            written = written.and_then(|()| self.tagged("oID", id as u64));
        } else {
            if id != 0 || object.is_none() {
                written = written.and_then(|()| self.tagged("rID", id as u64));
            }
            if external != 0 {
                written = written.and_then(|()| self.tagged("eID", external as u64));
            }
        }
        self.check(written)?;
        Ok(!already)
    }

    fn takes_constructor_parameters(&self) -> bool {
        true
    }

    fn array_pre(&mut self, _nv: &NameValue, size: usize) {
        self.full |= self.out.count(size).is_none();
    }

    fn array_end(&mut self, _nv: &NameValue, _size: usize) {}
}
