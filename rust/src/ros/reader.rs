//! `core::MessageReader`, behind `ChROSMessageView`: fields read by dot path from the
//! CDR bytes of a message, which stay where they are. Each getter walks the bytes from
//! the start. Counts follow the data, not the bound of a bounded sequence, as in C++.

use super::cdr::{CdrError, CdrReader};
use super::message::{
    array_text, split_path, Empties, Field, FieldError, Kind, Schema, Shape, MAX_DEPTH,
};
use std::sync::Arc;

/// `core::BlobView`: the little-endian elements of a primitive array or sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlobView<'a> {
    pub data: &'a [u8],
    /// Number of elements.
    pub count: usize,
    /// Bytes per element.
    pub element_size: usize,
}

impl BlobView<'_> {
    /// `SizeBytes()`.
    pub fn size_bytes(&self) -> usize {
        self.count * self.element_size
    }
}

#[derive(Debug, Clone)]
struct Segment {
    name: String,
    /// The element of a message array or sequence.
    index: Option<usize>,
}

/// A received message of the root type of a schema, or a message nested in it.
#[derive(Debug, Clone)]
pub struct MessageReader<'a> {
    schema: Arc<Schema>,
    data: &'a [u8],
    prefix: Vec<Segment>,
}

fn mismatch<T>(text: String) -> Result<T, FieldError> {
    Err(FieldError::Mismatch(text))
}

/// The element count of a field; the reader is at its start.
fn count(r: &mut CdrReader, shape: Shape) -> Result<usize, FieldError> {
    Ok(match shape {
        Shape::Single => 1,
        Shape::Array(n) => n,
        Shape::Sequence(_) => r.u32()? as usize,
    })
}

fn skip_body(
    r: &mut CdrReader,
    schema: &Schema,
    ty: usize,
    depth: usize,
    empties: &mut Empties,
) -> Result<(), FieldError> {
    if depth > MAX_DEPTH {
        return mismatch(format!("messages nest deeper than {MAX_DEPTH}"));
    }
    let start = r.position();
    for field in &schema.type_def(ty).fields {
        skip_field(r, schema, field, depth, empties)?;
    }
    empties.charge(start, r.position())
}

fn skip_field(
    r: &mut CdrReader,
    schema: &Schema,
    field: &Field,
    depth: usize,
    empties: &mut Empties,
) -> Result<(), FieldError> {
    if field.kind == Kind::WStr {
        return mismatch(format!(
            "field '{}' is a wstring, which chrono_ros does not support; cannot parse this message",
            field.name
        ));
    }
    let n = count(r, field.shape)?;
    if n == 0 {
        return Ok(());
    }
    match field.kind {
        Kind::Msg(inner) => {
            for _ in 0..n {
                skip_body(r, schema, inner, depth + 1, empties)?;
            }
        }
        Kind::Str => {
            for _ in 0..n {
                let length = r.u32()? as usize;
                r.skip(length)?;
            }
        }
        kind => {
            r.align(kind.size())?;
            r.skip(n.checked_mul(kind.size()).ok_or(CdrError::Short)?)?;
        }
    }
    Ok(())
}

impl<'a> MessageReader<'a> {
    /// Read `data`, an encapsulated CDR message, as the root type of `schema`. The bytes
    /// are checked by the getters.
    pub fn new(schema: &Arc<Schema>, data: &'a [u8]) -> Result<Self, FieldError> {
        if schema.root_index().is_none() {
            return Err(FieldError::Syntax(
                "MessageReader requires a finalized schema".into(),
            ));
        }
        Ok(Self {
            schema: schema.clone(),
            data,
            prefix: Vec::new(),
        })
    }

    pub fn schema(&self) -> &Arc<Schema> {
        &self.schema
    }

    /// `ChROSMessageView::DescribeType`.
    pub fn describe_type(&self) -> String {
        self.schema.to_text()
    }

    /// `Seek`: a reader at the start of the field that `path` names, and the field.
    fn seek(&self, path: &str) -> Result<(CdrReader<'a>, &Field), FieldError> {
        let mut r = CdrReader::new(self.data)?;
        let mut empties = Empties::default();
        let names = split_path(path)?;
        let last = self.prefix.len() + names.len() - 1;
        let segments = self
            .prefix
            .iter()
            .map(|s| (s.name.as_str(), s.index))
            .chain(names.into_iter().map(|n| (n, None)));
        let mut ty = self.schema.root_index().unwrap_or(0);
        for (s, (name, index)) in segments.enumerate() {
            if s > MAX_DEPTH {
                return mismatch(format!("messages nest deeper than {MAX_DEPTH}"));
            }
            let def = self.schema.type_def(ty);
            let i = self.schema.field_index(ty, name)?;
            for before in &def.fields[..i] {
                skip_field(&mut r, &self.schema, before, s, &mut empties)?;
            }
            let field = &def.fields[i];
            if s == last {
                return Ok((r, field));
            }
            let at = || format!("'{}.{}'", def.name, field.name);
            let Kind::Msg(inner) = field.kind else {
                return mismatch(format!(
                    "cannot descend through {}: it is {} of {}",
                    at(),
                    array_text(field.shape),
                    field.kind.name()
                ));
            };
            if field.shape == Shape::Single {
                if let Some(i) = index.filter(|i| *i != 0) {
                    return Err(FieldError::Range(format!(
                        "{} is a singular message; index {i} is invalid",
                        at()
                    )));
                }
            } else {
                let n = count(&mut r, field.shape)?;
                let Some(want) = index else {
                    return mismatch(format!(
                        "{} is a message array/sequence; access elements with \
                         GetMessage(path, index)",
                        at()
                    ));
                };
                if want >= n {
                    return Err(FieldError::Range(format!(
                        "index {want} out of range for {} ({n} element(s))",
                        at()
                    )));
                }
                for _ in 0..want {
                    skip_body(&mut r, &self.schema, inner, s + 1, &mut empties)?;
                }
            }
            ty = inner;
        }
        unreachable!("a path has at least one segment")
    }

    fn scalar(&self, path: &str, expected: &str) -> Result<(CdrReader<'a>, &Field), FieldError> {
        let (r, field) = self.seek(path)?;
        if field.shape != Shape::Single {
            return mismatch(format!(
                "field '{}' is {} of {}, not a {expected} scalar",
                field.name,
                array_text(field.shape),
                field.kind.name()
            ));
        }
        Ok((r, field))
    }

    /// `GetBool`.
    pub fn bool(&self, path: &str) -> Result<bool, FieldError> {
        let (mut r, field) = self.scalar(path, "bool")?;
        if field.kind != Kind::Bool {
            return not_a(field, "a bool");
        }
        Ok(r.bool()?)
    }

    /// The value of an integer field of any width.
    fn integer(&self, path: &str) -> Result<(i128, &Field), FieldError> {
        let (mut r, field) = self.scalar(path, "integer")?;
        let v = match integer(&mut r, field.kind)? {
            Some(v) => v,
            None => return not_a(field, "an integer field"),
        };
        Ok((v, field))
    }

    /// `GetInt`: any integer field; a uint64 value above the int64 range is an error.
    pub fn i64(&self, path: &str) -> Result<i64, FieldError> {
        let (v, field) = self.integer(path)?;
        i64::try_from(v).map_err(|_| {
            FieldError::Range(format!(
                "field '{}' value {v} does not fit in int64; use GetUInt",
                field.name
            ))
        })
    }

    /// `GetUInt`: any integer field; a negative value is an error.
    pub fn u64(&self, path: &str) -> Result<u64, FieldError> {
        let (v, field) = self.integer(path)?;
        u64::try_from(v).map_err(|_| {
            FieldError::Range(format!(
                "field '{}' value {v} is negative; use GetInt",
                field.name
            ))
        })
    }

    /// `GetDouble`: float and integer fields.
    pub fn f64(&self, path: &str) -> Result<f64, FieldError> {
        let (mut r, field) = self.scalar(path, "numeric")?;
        match field.kind {
            Kind::F32 => Ok(r.f32()?.into()),
            Kind::F64 => Ok(r.f64()?),
            kind => match integer(&mut r, kind)? {
                Some(v) => Ok(v as f64),
                None => not_a(field, "a numeric field"),
            },
        }
    }

    /// `GetString`.
    pub fn string(&self, path: &str) -> Result<String, FieldError> {
        let (mut r, field) = self.scalar(path, "string")?;
        if field.kind != Kind::Str {
            return not_a(field, "a string");
        }
        Ok(r.string()?)
    }

    /// `GetStringArray`.
    pub fn strings(&self, path: &str) -> Result<Vec<String>, FieldError> {
        let (mut r, field) = self.seek(path)?;
        if field.kind != Kind::Str || field.shape == Shape::Single {
            return mismatch(format!(
                "field '{}' is {} of {}, not a string array/sequence",
                field.name,
                array_text(field.shape),
                field.kind.name()
            ));
        }
        let n = count(&mut r, field.shape)?;
        // Each string takes at least its length field: reserve what the data can hold.
        let mut out = Vec::with_capacity(n.min(r.remaining() / 4));
        for _ in 0..n {
            out.push(r.string()?);
        }
        Ok(out)
    }

    /// `GetBlob`: the elements of a primitive array or sequence, not copied.
    pub fn blob(&self, path: &str) -> Result<BlobView<'a>, FieldError> {
        let (mut r, field) = self.seek(path)?;
        if !field.kind.primitive() || field.shape == Shape::Single {
            return mismatch(format!(
                "field '{}' is {} of {}; GetBlob applies to primitive arrays/sequences",
                field.name,
                array_text(field.shape),
                field.kind.name()
            ));
        }
        let (n, element_size) = (count(&mut r, field.shape)?, field.kind.size());
        let mut data: &[u8] = &[];
        if n > 0 {
            r.align(element_size)?;
            data = r.take(n.checked_mul(element_size).ok_or(CdrError::Short)?)?;
        }
        Ok(BlobView {
            data,
            count: n,
            element_size,
        })
    }

    /// `GetCount`: the elements of an array or sequence.
    pub fn count(&self, path: &str) -> Result<usize, FieldError> {
        let (mut r, field) = self.seek(path)?;
        if field.shape == Shape::Single {
            return mismatch(format!(
                "field '{}' is a scalar, not an array/sequence",
                field.name
            ));
        }
        count(&mut r, field.shape)
    }

    /// `GetMessage`: a nested message, or element `index` of a message array or sequence.
    pub fn message(&self, path: &str, index: usize) -> Result<MessageReader<'a>, FieldError> {
        let (mut r, field) = self.seek(path)?;
        if !matches!(field.kind, Kind::Msg(_)) {
            return not_a(field, "a nested message");
        }
        if field.shape == Shape::Single {
            if index != 0 {
                return Err(FieldError::Range(format!(
                    "'{}' is a singular message; index {index} is invalid",
                    field.name
                )));
            }
        } else {
            let n = count(&mut r, field.shape)?;
            if index >= n {
                return Err(FieldError::Range(format!(
                    "index {index} out of range for '{}' ({n} element(s))",
                    field.name
                )));
            }
        }
        let mut prefix = self.prefix.clone();
        prefix.extend(split_path(path)?.into_iter().map(|n| Segment {
            name: n.to_owned(),
            index: None,
        }));
        if let Some(last) = prefix.last_mut() {
            last.index = Some(index);
        }
        Ok(MessageReader {
            schema: self.schema.clone(),
            data: self.data,
            prefix,
        })
    }

    /// `GetTimeSec`: a `builtin_interfaces/msg/Time`-shaped message in seconds.
    pub fn time_sec(&self, path: &str) -> Result<f64, FieldError> {
        let stamp = self.message(path, 0)?;
        Ok(stamp.i64("sec")? as f64 + stamp.u64("nanosec")? as f64 * 1e-9)
    }
}

fn not_a<T>(field: &Field, expected: &str) -> Result<T, FieldError> {
    mismatch(format!(
        "field '{}' is a {}, not {expected}",
        field.name,
        field.kind.name()
    ))
}

fn integer(r: &mut CdrReader, kind: Kind) -> Result<Option<i128>, CdrError> {
    Ok(Some(match kind {
        Kind::I8 => r.i8()?.into(),
        Kind::I16 => r.i16()?.into(),
        Kind::I32 => r.i32()?.into(),
        Kind::I64 => r.i64()?.into(),
        Kind::U8 | Kind::Char | Kind::Octet => r.u8()?.into(),
        Kind::U16 => r.u16()?.into(),
        Kind::U32 => r.u32()?.into(),
        Kind::U64 => r.u64()?.into(),
        _ => return Ok(None),
    }))
}

#[cfg(test)]
mod tests {
    use super::super::message::MessageBuilder;
    use super::*;

    fn schema() -> Arc<Schema> {
        let all = Schema::parse(
            "type Leaf\n  int16 v\n  string s\n\
             type Root\n  Leaf[] items\n  float64 x\n  wstring w\n  uint8 after",
        )
        .unwrap();
        Arc::new(all.rooted("Root").unwrap())
    }

    /// Two leaves (-3, "abc") and (7, ""), x = 2.5, an empty wstring and 9,
    /// written field by field: a builder refuses the wstring.
    fn message(schema: &Arc<Schema>) -> Vec<u8> {
        assert!(MessageBuilder::new(schema, "Root")
            .unwrap()
            .encode()
            .is_err());
        let mut w = super::super::cdr::CdrWriter::new();
        w.u32(2);
        w.i16(-3);
        w.string("abc").unwrap();
        w.i16(7);
        w.string("").unwrap();
        w.f64(2.5);
        w.u32(0);
        w.u8(9);
        w.finish()
    }

    // SkipField and SkipBody of core::MessageReader: past a sequence of
    // messages, past one element, and the C++ text of a wstring (got,wide of
    // ros-message.csv).
    #[test]
    fn skip_field_and_body_move_past_their_bytes() {
        let schema = schema();
        let bytes = message(&schema);
        let root = schema.root_index().unwrap();
        let fields = schema.type_def(root).fields.clone();
        let Kind::Msg(leaf) = fields[0].kind else {
            panic!("items is a message sequence")
        };
        let mut empties = Empties::default();
        let mut r = CdrReader::new(&bytes).unwrap();
        skip_field(&mut r, &schema, &fields[0], 0, &mut empties).unwrap();
        assert_eq!(r.f64().unwrap(), 2.5);
        let mut r = CdrReader::new(&bytes).unwrap();
        assert_eq!(r.u32().unwrap(), 2);
        skip_body(&mut r, &schema, leaf, 1, &mut empties).unwrap();
        assert_eq!(r.i16().unwrap(), 7);
        let mut r = CdrReader::new(&bytes).unwrap();
        assert_eq!(
            skip_field(&mut r, &schema, &fields[2], 0, &mut empties)
                .unwrap_err()
                .to_string(),
            "field error: field 'w' is a wstring, which chrono_ros does not support; \
             cannot parse this message"
        );
        let mut r = CdrReader::new(&bytes).unwrap();
        r.u32().unwrap();
        assert_eq!(
            skip_body(&mut r, &schema, leaf, MAX_DEPTH + 1, &mut empties)
                .unwrap_err()
                .to_string(),
            format!("field error: messages nest deeper than {MAX_DEPTH}")
        );
        // A cut message: the skip runs out of bytes.
        let mut r = CdrReader::new(&bytes[..12]).unwrap();
        assert!(skip_field(&mut r, &schema, &fields[0], 0, &mut empties).is_err());
    }

    // Seek and PathSegment: the reader stands at the start of the named field,
    // and a nested reader keeps the element of its sequence in its prefix.
    #[test]
    fn seek_and_segments_reach_the_field() {
        let schema = schema();
        let bytes = message(&schema);
        let reader = MessageReader::new(&schema, &bytes).unwrap();
        let (mut r, field) = reader.seek("x").unwrap();
        assert_eq!(field.name, "x");
        assert_eq!(r.f64().unwrap(), 2.5);
        let second = reader.message("items", 1).unwrap();
        let segment: &Segment = &second.prefix[0];
        assert_eq!((segment.name.as_str(), segment.index), ("items", Some(1)));
        let (mut r, field) = second.seek("v").unwrap();
        assert_eq!((field.name.as_str(), r.i16().unwrap()), ("v", 7));
        assert_eq!(reader.message("items", 0).unwrap().i64("v").unwrap(), -3);
        assert_eq!(
            reader.seek("items.v").unwrap_err().to_string(),
            "field error: 'Root.items' is a message array/sequence; access elements with \
             GetMessage(path, index)"
        );
        assert_eq!(
            reader.seek("after").unwrap_err().to_string(),
            "field error: field 'w' is a wstring, which chrono_ros does not support; \
             cannot parse this message"
        );
        assert_eq!(
            reader.message("items", 2).unwrap_err().to_string(),
            "field error: index 2 out of range for 'items' (2 element(s))"
        );
    }
}
