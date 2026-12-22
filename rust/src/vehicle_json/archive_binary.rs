// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChArchiveBinary streams and the archive [Object] model.
//!
//! A binary archive has no member names and no type tags. The reader must know the
//! class layout. A [Shape] states that layout: the members of a record in the order
//! the C++ `ArchiveOut` writes them, and the C++ type of each scalar. Three rules
//! of ChArchiveOutBinary apply:
//! - A class version (`_version_...`) is written once per class, at its first record.
//!   The matching JSON member exists exactly when the version is in the stream.
//! - An array is a `size_t` count followed by its elements.
//! - A string is a `size_t` length followed by the bytes, without a terminator.
//!
//! Members of the JSON object that the shape does not name are rejected, so no data
//! is dropped silently. Tracked objects and pointers are not part of a shape.

use super::{Object, Value};
use crate::chrono_serialization::binary::{BinaryReader, BinaryWriter, LongWidth};
use std::collections::BTreeSet;

/// Most array elements accepted in one stream.
const MAX_COUNT: usize = 1 << 20;

/// C++ scalar types, by their width in the stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// `bool`, one byte.
    Bool,
    /// `char`, one byte.
    Char,
    /// `int`, four bytes.
    Int,
    /// `unsigned int`, four bytes.
    UInt,
    /// `unsigned long`, four bytes on LLP64 and eight bytes on LP64 platforms.
    ULong,
    /// `size_t`, eight bytes.
    SizeT,
    /// `unsigned long long`, eight bytes.
    ULongLong,
    /// `float`, four bytes.
    Float,
    /// `double`, eight bytes.
    Double,
    /// `std::string`, a `size_t` length and the bytes.
    Text,
    /// A `ChEnumMapper`: an `int` in the stream and a name in the JSON document.
    Enum(&'static [(&'static str, i32)]),
}

impl Kind {
    fn min_bytes(self) -> usize {
        match self {
            Self::Bool | Self::Char => 1,
            Self::Int | Self::UInt | Self::ULong | Self::Float | Self::Enum(_) => 4,
            Self::SizeT | Self::ULongLong | Self::Double | Self::Text => 8,
        }
    }
}

/// Layout of one value in a binary archive.
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    /// One scalar.
    Scalar(Kind),
    /// The class version tag. The member name is the JSON key `_version_...`.
    Version(&'static str),
    /// A `std::vector` or fixed array of doubles or of records.
    Array(&'static Shape),
    /// A by-value object. Members are in C++ write order.
    Record(&'static [(&'static str, Shape)]),
}

impl Shape {
    fn min_bytes(&self) -> usize {
        match self {
            Self::Scalar(kind) => kind.min_bytes(),
            Self::Version(_) => 0,
            Self::Array(_) => 8,
            Self::Record(members) => members.iter().map(|(_, s)| s.min_bytes()).sum(),
        }
    }
}

fn unsigned(holder: &Object, key: &str) -> Option<u64> {
    match holder.0.get(key)? {
        Value::Integer(text) => text.parse().ok(),
        _ => None,
    }
}

struct Encoder {
    out: BinaryWriter,
    seen: BTreeSet<&'static str>,
}

impl Encoder {
    fn scalar(&mut self, kind: Kind, holder: &Object, key: &str) -> Option<()> {
        match kind {
            Kind::Bool => self.out.bool(holder.boolean(key)?),
            Kind::Char => self.out.char(i8::try_from(holder.signed(key)?).ok()?),
            Kind::Int => self.out.i32(holder.signed(key)?),
            Kind::UInt => self.out.u32(holder.id(key)?),
            Kind::ULong => self.out.ulong(unsigned(holder, key)?),
            Kind::SizeT | Kind::ULongLong => self.out.u64(unsigned(holder, key)?),
            Kind::Float => {
                let value = holder.number(key)?;
                let narrow = value as f32;
                // The JSON number is the exact double expansion of a float.
                (f64::from(narrow) == value).then_some(())?;
                self.out.f32(narrow)
            }
            Kind::Double => self.out.f64(holder.number(key)?),
            Kind::Text => self.out.string(holder.string(key)?),
            Kind::Enum(names) => {
                let name = holder.string(key)?;
                self.out.i32(names.iter().find(|(n, _)| *n == name)?.1)
            }
        }
    }

    fn record(&mut self, members: &[(&'static str, Shape)], object: &Object) -> Option<()> {
        for (name, shape) in members {
            self.value(shape, object, name)?;
        }
        object
            .keys()
            .all(|k| members.iter().any(|(n, _)| *n == k))
            .then_some(())
    }

    fn value(&mut self, shape: &Shape, holder: &Object, key: &str) -> Option<()> {
        match shape {
            Shape::Scalar(kind) => self.scalar(*kind, holder, key),
            Shape::Version(tag) => {
                let first = self.seen.insert(*tag);
                if holder.contains(key) != first {
                    return None;
                }
                if first {
                    self.out.i32(i32::try_from(holder.id(key)?).ok()?)?;
                }
                Some(())
            }
            Shape::Array(Shape::Scalar(Kind::Double)) => {
                let values = holder.numbers(key)?;
                (values.len() <= MAX_COUNT).then_some(())?;
                self.out.count(values.len())?;
                values.iter().try_for_each(|v| self.out.f64(*v))
            }
            Shape::Array(Shape::Record(members)) => {
                let items = holder.objects(key)?;
                (items.len() <= MAX_COUNT).then_some(())?;
                self.out.count(items.len())?;
                items.iter().try_for_each(|item| self.record(members, item))
            }
            Shape::Array(_) => None,
            Shape::Record(members) => self.record(members, holder.object(key)?),
        }
    }
}

/// Write the named members of `root` in order.
pub(crate) fn encode(
    entries: &[(&str, &Shape)],
    root: &Object,
    long: LongWidth,
) -> Option<Vec<u8>> {
    let mut encoder = Encoder {
        out: BinaryWriter::new(long),
        seen: BTreeSet::new(),
    };
    for (name, shape) in entries {
        encoder.value(shape, root, name)?;
    }
    // Every member of the document must be consumed by one entry.
    root.keys()
        .all(|k| entries.iter().any(|(n, _)| *n == k))
        .then_some(())?;
    Some(encoder.out.finish())
}

struct Decoder<'a> {
    input: BinaryReader<'a>,
    seen: BTreeSet<&'static str>,
}

impl Decoder<'_> {
    fn scalar(&mut self, kind: Kind) -> Option<Value> {
        Some(match kind {
            Kind::Bool => Value::Boolean(self.input.bool()?),
            Kind::Char => Value::Integer(self.input.char()?.to_string()),
            Kind::Int => Value::Integer(self.input.i32()?.to_string()),
            Kind::UInt => Value::Integer(self.input.u32()?.to_string()),
            Kind::ULong => Value::Integer(self.input.ulong()?.to_string()),
            Kind::SizeT | Kind::ULongLong => Value::Integer(self.input.u64()?.to_string()),
            Kind::Float => Value::Number(f64::from(self.input.f32()?)),
            Kind::Double => Value::Number(self.input.f64()?),
            Kind::Text => Value::Text(self.input.string()?.to_owned()),
            Kind::Enum(names) => {
                let value = self.input.i32()?;
                Value::Text(names.iter().find(|(_, v)| *v == value)?.0.to_owned())
            }
        })
    }

    fn record(&mut self, members: &[(&'static str, Shape)]) -> Option<Object> {
        let mut object = Object::default();
        for (name, shape) in members {
            self.value(shape, name, &mut object)?;
        }
        Some(object)
    }

    fn value(&mut self, shape: &Shape, key: &str, parent: &mut Object) -> Option<()> {
        let value = match shape {
            Shape::Scalar(kind) => self.scalar(*kind)?,
            Shape::Version(tag) => {
                if !self.seen.insert(*tag) {
                    return Some(());
                }
                let version = self.input.i32()?;
                (version >= 0).then_some(())?;
                Value::Integer(version.to_string())
            }
            Shape::Array(elements) => {
                let min = elements.min_bytes().max(1);
                let count = self.input.count(min)?;
                (count <= MAX_COUNT).then_some(())?;
                match elements {
                    Shape::Scalar(Kind::Double) => {
                        let values: Option<Vec<f64>> =
                            (0..count).map(|_| self.input.f64()).collect();
                        let values = values?;
                        if values.is_empty() {
                            Value::EmptyArray
                        } else {
                            Value::VehicleNumbers(values)
                        }
                    }
                    Shape::Record(members) => {
                        let items: Option<Vec<Object>> =
                            (0..count).map(|_| self.record(members)).collect();
                        let items = items?;
                        if items.is_empty() {
                            Value::EmptyArray
                        } else {
                            Value::Objects(items)
                        }
                    }
                    _ => return None,
                }
            }
            Shape::Record(members) => Value::Object(self.record(members)?),
        };
        parent
            .0
            .insert(key.to_owned(), value)
            .is_none()
            .then_some(())
    }
}

/// Read the named members in order. The whole stream must be consumed.
pub(crate) fn decode(entries: &[(&str, &Shape)], bytes: &[u8], long: LongWidth) -> Option<Object> {
    let mut decoder = Decoder {
        input: BinaryReader::new(bytes, long),
        seen: BTreeSet::new(),
    };
    let mut root = Object::default();
    for (name, shape) in entries {
        decoder.value(shape, name, &mut root)?;
    }
    decoder.input.done().then_some(root)
}
