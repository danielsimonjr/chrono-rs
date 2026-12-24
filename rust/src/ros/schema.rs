//! Construction and the binary form of a [Schema]: a port of `core/ChROSSchema`.
//! [SchemaBuilder] collects types and fields; [SchemaBuilder::finalize] validates
//! them and names the root type. [Schema::encode_blob] and [Schema::decode_blob]
//! are the TYPE_SCHEMA payload that chrono_ros_node sends to the simulation.

use super::cdr::{CdrReader, CdrWriter};
use super::message::{Field, FieldError, Kind, Schema, Shape, TypeDef};
use std::collections::HashMap;

/// `Schema::kBlobVersion`.
pub const BLOB_VERSION: u16 = 1;

/// The kinds in the order of `core::FieldKind`, whose first value is 1; `Message` is 16.
const KINDS: [Kind; 15] = [
    Kind::Bool,
    Kind::Octet,
    Kind::Char,
    Kind::I8,
    Kind::U8,
    Kind::I16,
    Kind::U16,
    Kind::I32,
    Kind::U32,
    Kind::I64,
    Kind::U64,
    Kind::F32,
    Kind::F64,
    Kind::Str,
    Kind::WStr,
];
const MESSAGE: u8 = 16;

impl Kind {
    /// The kind of a `core::FieldKind` value from 1 to 15; a message needs its type.
    pub fn from_code(code: u8) -> Option<Kind> {
        KINDS.get(usize::from(code).checked_sub(1)?).copied()
    }

    /// The value of `core::FieldKind`: 1 for bool to 16 for a message.
    pub fn code(self) -> u8 {
        KINDS
            .iter()
            .position(|k| *k == self)
            .map_or(MESSAGE, |i| i as u8 + 1)
    }

    /// `PrimitiveSize`: the wire size and alignment, an error for a string or a message.
    pub fn primitive_size(self) -> Result<usize, FieldError> {
        match self.size() {
            0 => Err(FieldError::Syntax(format!(
                "kind '{}' has no fixed primitive size",
                self.name()
            ))),
            n => Ok(n),
        }
    }
}

/// `core::FieldRecord`: a field as the introspection of a message type gives it, not
/// validated yet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FieldRecord {
    pub name: String,
    /// The value of `core::FieldKind`, as [Kind::code].
    pub kind: u8,
    /// 0 single, 1 fixed array, 2 bounded sequence, 3 unbounded sequence.
    pub array_kind: u8,
    /// The size of a fixed array or the bound of a bounded sequence, else 0.
    pub array_size: u32,
    /// The index of the type of a message field, else -1.
    pub nested_type: i32,
}

/// A schema under construction: `Schema::AddType`, `AddField` and `Finalize`.
#[derive(Debug, Clone, Default)]
pub struct SchemaBuilder {
    types: Vec<(String, Vec<FieldRecord>)>,
    names: HashMap<String, usize>,
}

fn invalid<T>(text: String) -> Result<T, FieldError> {
    Err(FieldError::Syntax(text))
}

fn check_codes(kind: u8, array_kind: u8) -> Result<(), FieldError> {
    if !(1..=MESSAGE).contains(&kind) {
        return invalid(format!("blob contains invalid field kind {kind}"));
    }
    if array_kind > 3 {
        return invalid(format!("blob contains invalid array kind {array_kind}"));
    }
    Ok(())
}

impl SchemaBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// Add a type and return its index. Names are unique and not empty.
    pub fn add_type(&mut self, name: &str) -> Result<i32, FieldError> {
        if name.is_empty() {
            return invalid("type name must not be empty".into());
        }
        if self.names.contains_key(name) {
            return invalid(format!("duplicate type '{name}'"));
        }
        let index = self.types.len();
        self.names.insert(name.to_owned(), index);
        self.types.push((name.to_owned(), Vec::new()));
        Ok(index as i32)
    }

    /// Append a field to a type.
    pub fn add_field(&mut self, type_index: i32, field: FieldRecord) -> Result<(), FieldError> {
        check_codes(field.kind, field.array_kind)?;
        let Some((_, fields)) = usize::try_from(type_index)
            .ok()
            .and_then(|i| self.types.get_mut(i))
        else {
            return invalid(format!("AddField: type index {type_index} out of range"));
        };
        fields.push(field);
        Ok(())
    }

    /// Name the root type and validate every field.
    pub fn finalize(self, root_index: i32) -> Result<Schema, FieldError> {
        let count = self.types.len();
        let in_range = |i: i32| usize::try_from(i).ok().filter(|i| *i < count);
        let Some(root) = in_range(root_index) else {
            return invalid(format!("root index {root_index} out of range"));
        };
        let mut types = Vec::with_capacity(count);
        for (name, records) in self.types {
            let mut fields = Vec::with_capacity(records.len());
            for r in records {
                let at = || format!("'{name}.{}'", r.name);
                if r.name.is_empty() {
                    return invalid(format!("unnamed field in type '{name}'"));
                }
                let kind = if r.kind == MESSAGE {
                    match in_range(r.nested_type) {
                        Some(i) => Kind::Msg(i),
                        None => {
                            return invalid(format!(
                                "field {} references unknown nested type index {}",
                                at(),
                                r.nested_type
                            ))
                        }
                    }
                } else if r.nested_type != -1 {
                    return invalid(format!(
                        "non-message field {} must not reference a nested type",
                        at()
                    ));
                } else {
                    KINDS[usize::from(r.kind) - 1]
                };
                let size = r.array_size as usize;
                let shape = match (r.array_kind, size) {
                    (1, 0) => {
                        return invalid(format!(
                            "fixed-size array field {} must have a non-zero size",
                            at()
                        ))
                    }
                    (1, n) => Shape::Array(n),
                    (2, n) => Shape::Sequence(Some(n)),
                    (0, 0) => Shape::Single,
                    (3, 0) => Shape::Sequence(None),
                    _ => {
                        return invalid(format!("field {} must not have an array size", at()));
                    }
                };
                fields.push(Field {
                    name: r.name,
                    kind,
                    shape,
                });
            }
            types.push(TypeDef { name, fields });
        }
        Ok(Schema::new(types, Some(root)))
    }
}

impl Schema {
    /// `EncodeBlob`: version, root and types as CDR without the encapsulation header. A
    /// schema without a root type, such as [Schema::standard], is refused; take the
    /// schema of one message with [Schema::rooted].
    pub fn encode_blob(&self) -> Result<Vec<u8>, FieldError> {
        let Some(root) = self.root_index() else {
            return invalid("cannot encode a schema that has not been finalized".into());
        };
        let mut w = CdrWriter::without_encapsulation();
        w.u16(BLOB_VERSION);
        w.i32(root as i32);
        w.u32(self.type_count() as u32);
        for t in (0..self.type_count()).map(|i| self.type_def(i)) {
            w.string(&t.name)?;
            w.u32(t.fields.len() as u32);
            for f in &t.fields {
                let (array_kind, size) = match f.shape {
                    Shape::Single => (0, 0),
                    Shape::Array(n) => (1, n),
                    Shape::Sequence(Some(n)) => (2, n),
                    Shape::Sequence(None) => (3, 0),
                };
                w.string(&f.name)?;
                w.u8(f.kind.code());
                w.u8(array_kind);
                w.u32(size as u32);
                w.i32(match f.kind {
                    Kind::Msg(i) => i as i32,
                    _ => -1,
                });
            }
        }
        Ok(w.finish())
    }

    /// `DecodeBlob`: read and validate the output of [Schema::encode_blob].
    pub fn decode_blob(data: &[u8]) -> Result<Schema, FieldError> {
        let mut r = CdrReader::without_encapsulation(data);
        let version = r.u16()?;
        if version != BLOB_VERSION {
            return invalid(format!(
                "schema blob version mismatch: got {version}, expected {BLOB_VERSION} \
                 (simulation library and chrono_ros_node are from different builds)"
            ));
        }
        let root = r.i32()?;
        let type_count = r.u32()?;
        let mut schema = SchemaBuilder::new();
        for _ in 0..type_count {
            let index = schema.add_type(&r.string()?)?;
            for _ in 0..r.u32()? {
                let name = r.string()?;
                let (kind, array_kind) = (r.u8()?, r.u8()?);
                check_codes(kind, array_kind)?;
                let field = FieldRecord {
                    name,
                    kind,
                    array_kind,
                    array_size: r.u32()?,
                    nested_type: r.i32()?,
                };
                schema.add_field(index, field)?;
            }
        }
        if r.remaining() != 0 {
            return invalid(format!(
                "schema blob has {} trailing byte(s)",
                r.remaining()
            ));
        }
        schema.finalize(root)
    }
}
