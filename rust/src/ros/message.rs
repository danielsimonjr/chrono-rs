//! Schema-driven ROS 2 messages without ROS: a port of `core/ChROSSchema`
//! and `core/ChROSMessageCodec`. A [Schema] holds message types. A
//! [MessageBuilder] sets fields by dot path (`"header.frame_id"`) and writes
//! CDR. A field that is not set gets the default value (zero, empty string,
//! empty sequence). [Decoded] reads a message back into a tree.

use super::cdr::{CdrError, CdrReader, CdrWriter};
use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Bool,
    U8,
    I8,
    U16,
    I16,
    U32,
    I32,
    U64,
    I64,
    F32,
    F64,
    Str,
    Msg(usize),
}

impl Kind {
    /// `FieldKindName` of core/ChROSSchema.cpp.
    fn name(self) -> &'static str {
        match self {
            Kind::Bool => "bool",
            Kind::U8 => "uint8",
            Kind::I8 => "int8",
            Kind::U16 => "uint16",
            Kind::I16 => "int16",
            Kind::U32 => "uint32",
            Kind::I32 => "int32",
            Kind::U64 => "uint64",
            Kind::I64 => "int64",
            Kind::F32 => "float32",
            Kind::F64 => "float64",
            Kind::Str => "string",
            Kind::Msg(_) => "message",
        }
    }

    fn size(self) -> usize {
        match self {
            Kind::Bool | Kind::U8 | Kind::I8 => 1,
            Kind::U16 | Kind::I16 => 2,
            Kind::U32 | Kind::I32 | Kind::F32 => 4,
            Kind::U64 | Kind::I64 | Kind::F64 => 8,
            Kind::Str | Kind::Msg(_) => 0,
        }
    }

    fn primitive(self) -> bool {
        self.size() > 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Shape {
    Single,
    Array(usize),
    /// A sequence with an optional upper bound.
    Sequence(Option<usize>),
}

#[derive(Debug, Clone)]
pub struct Field {
    pub name: String,
    pub kind: Kind,
    pub shape: Shape,
}

#[derive(Debug, Clone)]
pub struct TypeDef {
    pub name: String,
    pub fields: Vec<Field>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FieldError {
    UnknownType(String),
    UnknownField(String),
    /// The value does not fit the kind or the shape of the field.
    Mismatch(String),
    Range(String),
    Syntax(String),
    Cdr(CdrError),
}

impl From<CdrError> for FieldError {
    fn from(e: CdrError) -> Self {
        FieldError::Cdr(e)
    }
}

const MAX_DEPTH: usize = 32;

#[derive(Debug, Clone)]
pub struct Schema {
    types: Vec<TypeDef>,
}

impl Schema {
    /// The types of the interface text of this module, shared by every builder.
    pub fn standard() -> Arc<Schema> {
        static STANDARD: OnceLock<Arc<Schema>> = OnceLock::new();
        STANDARD
            .get_or_init(|| {
                Arc::new(Schema::parse(super::interfaces::TEXT).expect("built-in interface text"))
            })
            .clone()
    }

    pub fn parse(text: &str) -> Result<Schema, FieldError> {
        // First pass: the names, so that a field may name a type that comes later.
        type RawFields = Vec<(String, String)>;
        let mut raw: Vec<(String, RawFields)> = Vec::new();
        for line in text
            .lines()
            .map(str::trim_end)
            .filter(|l| !l.trim().is_empty())
        {
            if let Some(name) = line.strip_prefix("type ") {
                raw.push((name.trim().to_owned(), Vec::new()));
            } else {
                let (ty, name) = line
                    .trim()
                    .split_once(' ')
                    .ok_or_else(|| FieldError::Syntax(line.to_owned()))?;
                let last = raw
                    .last_mut()
                    .ok_or_else(|| FieldError::Syntax(line.to_owned()))?;
                last.1.push((ty.trim().to_owned(), name.trim().to_owned()));
            }
        }
        let names: Vec<&str> = raw.iter().map(|(n, _)| n.as_str()).collect();
        let mut types = Vec::new();
        for (name, fields) in &raw {
            if names.iter().filter(|n| **n == name).count() != 1 {
                return Err(FieldError::Syntax(format!("duplicate type {name}")));
            }
            let mut out = Vec::new();
            for (ty, field) in fields {
                let (base, shape) = match ty.find('[') {
                    None => (ty.as_str(), Shape::Single),
                    Some(i) => {
                        let inner = ty[i + 1..]
                            .strip_suffix(']')
                            .ok_or_else(|| FieldError::Syntax(ty.clone()))?;
                        let number = |s: &str| {
                            s.parse::<usize>()
                                .map_err(|_| FieldError::Syntax(ty.clone()))
                        };
                        let shape = if inner.is_empty() {
                            Shape::Sequence(None)
                        } else if let Some(bound) = inner.strip_prefix("<=") {
                            Shape::Sequence(Some(number(bound)?))
                        } else {
                            Shape::Array(number(inner)?)
                        };
                        (&ty[..i], shape)
                    }
                };
                let kind = match base {
                    "bool" => Kind::Bool,
                    "byte" | "char" | "uint8" => Kind::U8,
                    "int8" => Kind::I8,
                    "uint16" => Kind::U16,
                    "int16" => Kind::I16,
                    "uint32" => Kind::U32,
                    "int32" => Kind::I32,
                    "uint64" => Kind::U64,
                    "int64" => Kind::I64,
                    "float32" => Kind::F32,
                    "float64" => Kind::F64,
                    "string" => Kind::Str,
                    other => Kind::Msg(
                        names
                            .iter()
                            .position(|n| *n == other)
                            .ok_or_else(|| FieldError::UnknownType(other.to_owned()))?,
                    ),
                };
                out.push(Field {
                    name: field.clone(),
                    kind,
                    shape,
                });
            }
            types.push(TypeDef {
                name: name.clone(),
                fields: out,
            });
        }
        Ok(Schema { types })
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.types.iter().position(|t| t.name == name)
    }

    pub fn type_def(&self, index: usize) -> &TypeDef {
        &self.types[index]
    }

    pub fn type_count(&self) -> usize {
        self.types.len()
    }

    /// The field layout of `type_name` and of every type nested in it, as
    /// `core::Schema::ToString` prints the schema of one message for
    /// `ChROSMessage::DescribeType` and `ChROSMessageView::DescribeType`:
    /// the root type first, then the nested types in the order a depth-first
    /// walk of the fields meets them (`AddTypeRecursive` of
    /// ChROSNodeTypeSupport.cpp). `byte` and `char` fields print as `uint8`,
    /// the kind they have here. Returns `None` for an unknown type.
    pub fn describe(&self, type_name: &str) -> Option<String> {
        let root = self.find(type_name)?;
        let mut order = vec![root];
        let mut next = 0;
        // Pre-order: a type is listed before the types its fields nest.
        let mut stack = vec![(root, 0)];
        while let Some((ty, field)) = stack.pop() {
            let Some(f) = self.types[ty].fields.get(field) else {
                continue;
            };
            stack.push((ty, field + 1));
            if let Kind::Msg(inner) = f.kind {
                if !order.contains(&inner) {
                    order.push(inner);
                    stack.push((inner, 0));
                }
            }
        }
        let mut out = String::new();
        for &ty in &order {
            if next > 0 {
                out.push_str("\n  # nested type\n");
            }
            next += 1;
            let t = &self.types[ty];
            out.push_str(&t.name);
            out.push('\n');
            for f in &t.fields {
                let mut name = match f.kind {
                    Kind::Msg(inner) => self.types[inner].name.clone(),
                    k => k.name().to_owned(),
                };
                match f.shape {
                    Shape::Single => {}
                    Shape::Array(n) => name += &format!("[{n}]"),
                    Shape::Sequence(Some(n)) => name += &format!("[<={n}]"),
                    Shape::Sequence(None) => name += "[]",
                }
                out.push_str(&format!("  {name} {}\n", f.name));
            }
        }
        Some(out)
    }

    fn field_index(&self, ty: usize, name: &str) -> Result<usize, FieldError> {
        self.types[ty]
            .fields
            .iter()
            .position(|f| f.name == name)
            .ok_or_else(|| FieldError::UnknownField(format!("{}.{name}", self.types[ty].name)))
    }

    // The value of an unset field, as C++ SerializeDefaultField writes it.
    fn write_default(&self, w: &mut CdrWriter, field: &Field) -> Result<(), FieldError> {
        let one = |w: &mut CdrWriter| -> Result<(), FieldError> {
            match field.kind {
                Kind::Msg(t) => self.write_default_body(w, t),
                Kind::Str => Ok(w.string("")?),
                kind => {
                    w.align(kind.size());
                    w.bytes(&[0u8; 8][..kind.size()]);
                    Ok(())
                }
            }
        };
        match field.shape {
            Shape::Single => one(w),
            Shape::Array(n) if !field.kind.primitive() => {
                for _ in 0..n {
                    one(w)?;
                }
                Ok(())
            }
            Shape::Array(n) => {
                w.align(field.kind.size());
                w.bytes(&vec![0u8; n * field.kind.size()]);
                Ok(())
            }
            Shape::Sequence(_) => {
                w.u32(0);
                Ok(())
            }
        }
    }

    fn write_default_body(&self, w: &mut CdrWriter, ty: usize) -> Result<(), FieldError> {
        for field in &self.types[ty].fields {
            self.write_default(w, field)?;
        }
        Ok(())
    }

    /// Read a message of type `type_name` from an encapsulated CDR buffer.
    pub fn decode(&self, type_name: &str, bytes: &[u8]) -> Result<Decoded, FieldError> {
        let ty = self
            .find(type_name)
            .ok_or_else(|| FieldError::UnknownType(type_name.to_owned()))?;
        let mut r = CdrReader::new(bytes)?;
        self.read_body(&mut r, ty, 0)
    }

    fn read_body(&self, r: &mut CdrReader, ty: usize, depth: usize) -> Result<Decoded, FieldError> {
        if depth > MAX_DEPTH {
            return Err(FieldError::Syntax("nesting too deep".into()));
        }
        let def = &self.types[ty];
        let mut fields = Vec::with_capacity(def.fields.len());
        for field in &def.fields {
            fields.push((field.name.clone(), self.read_field(r, field, depth)?));
        }
        Ok(Decoded {
            type_name: def.name.clone(),
            fields,
        })
    }

    fn read_one(&self, r: &mut CdrReader, kind: Kind, depth: usize) -> Result<Val, FieldError> {
        Ok(match kind {
            Kind::Bool => Val::Bool(r.bool()?),
            Kind::U8 => Val::UInt(r.u8()?.into()),
            Kind::I8 => Val::Int(r.i8()?.into()),
            Kind::U16 => Val::UInt(r.u16()?.into()),
            Kind::I16 => Val::Int(r.i16()?.into()),
            Kind::U32 => Val::UInt(r.u32()?.into()),
            Kind::I32 => Val::Int(r.i32()?.into()),
            Kind::U64 => Val::UInt(r.u64()?),
            Kind::I64 => Val::Int(r.i64()?),
            Kind::F32 => Val::Float(r.f32()?.into()),
            Kind::F64 => Val::Float(r.f64()?),
            Kind::Str => Val::Str(r.string()?),
            Kind::Msg(t) => Val::Msg(self.read_body(r, t, depth + 1)?),
        })
    }

    fn read_field(
        &self,
        r: &mut CdrReader,
        field: &Field,
        depth: usize,
    ) -> Result<Val, FieldError> {
        let count = match field.shape {
            Shape::Single => return self.read_one(r, field.kind, depth),
            Shape::Array(n) => n,
            Shape::Sequence(bound) => {
                let n = r.u32()? as usize;
                // Every element takes at least one byte: a larger count is a lie.
                if n > r.remaining() || bound.is_some_and(|b| n > b) {
                    return Err(FieldError::Cdr(CdrError::Length));
                }
                n
            }
        };
        match field.kind {
            Kind::Msg(_) => {
                let mut items = Vec::with_capacity(count.min(1024));
                for _ in 0..count {
                    if let Val::Msg(m) = self.read_one(r, field.kind, depth)? {
                        items.push(m);
                    }
                }
                Ok(Val::Msgs(items))
            }
            Kind::Str => {
                let mut items = Vec::with_capacity(count.min(1024));
                for _ in 0..count {
                    items.push(r.string()?);
                }
                Ok(Val::Strs(items))
            }
            kind => {
                let size = kind.size();
                if count > 0 {
                    r.align(size)?;
                }
                let bytes = r
                    .take(count.checked_mul(size).ok_or(CdrError::Length)?)?
                    .to_vec();
                Ok(Val::Blob { bytes, count })
            }
        }
    }
}

#[derive(Debug, Clone)]
enum Value {
    Bool(bool),
    Int(i64),
    UInt(u64),
    Float(f64),
    Str(String),
    Blob { bytes: Vec<u8>, count: usize },
    Strs(Vec<String>),
    Msg(Box<MessageBuilder>),
    Msgs(Vec<MessageBuilder>),
}

/// A message under construction. Setters take a dot path from this message.
#[derive(Debug, Clone)]
pub struct MessageBuilder {
    schema: Arc<Schema>,
    ty: usize,
    values: BTreeMap<usize, Value>,
}

fn mismatch(what: &str, field: &Field) -> FieldError {
    FieldError::Mismatch(format!("{what} for {}", field.name))
}

impl MessageBuilder {
    pub fn new(schema: &Arc<Schema>, type_name: &str) -> Result<Self, FieldError> {
        let ty = schema
            .find(type_name)
            .ok_or_else(|| FieldError::UnknownType(type_name.to_owned()))?;
        Ok(Self {
            schema: schema.clone(),
            ty,
            values: BTreeMap::new(),
        })
    }

    /// A builder for a type of the standard schema.
    pub fn standard(type_name: &str) -> Result<Self, FieldError> {
        Self::new(&Schema::standard(), type_name)
    }

    pub fn type_name(&self) -> &str {
        &self.schema.types[self.ty].name
    }

    /// `ChROSMessage::Clear`: remove every value set so far, so that each
    /// field encodes as its default again.
    pub fn clear(&mut self) {
        self.values.clear();
    }

    /// `ChROSMessage::DescribeType`: the field layout of this message type
    /// and its nested types, as [Schema::describe] prints it.
    pub fn describe_type(&self) -> String {
        self.schema.describe(self.type_name()).unwrap_or_default()
    }

    fn child(&self, ty: usize) -> MessageBuilder {
        MessageBuilder {
            schema: self.schema.clone(),
            ty,
            values: BTreeMap::new(),
        }
    }

    // The builder that owns the last segment of `path`, and the field index.
    fn locate(&mut self, path: &str) -> Result<(&mut MessageBuilder, usize), FieldError> {
        let Some((head, rest)) = path.split_once('.') else {
            let index = self.schema.field_index(self.ty, path)?;
            return Ok((self, index));
        };
        let index = self.schema.field_index(self.ty, head)?;
        let field = self.schema.types[self.ty].fields[index].clone();
        let Kind::Msg(inner) = field.kind else {
            return Err(mismatch("not a message", &field));
        };
        if field.shape != Shape::Single {
            return Err(mismatch("a sequence or array", &field));
        }
        let fresh = self.child(inner);
        match self
            .values
            .entry(index)
            .or_insert_with(|| Value::Msg(Box::new(fresh)))
        {
            Value::Msg(b) => b.locate(rest),
            _ => Err(mismatch("not a message", &field)),
        }
    }

    fn single(&mut self, path: &str) -> Result<(&mut MessageBuilder, usize, Field), FieldError> {
        let (b, index) = self.locate(path)?;
        let field = b.schema.types[b.ty].fields[index].clone();
        if field.shape != Shape::Single {
            return Err(mismatch("an array or sequence", &field));
        }
        Ok((b, index, field))
    }

    pub fn set_bool(&mut self, path: &str, v: bool) -> Result<(), FieldError> {
        let (b, i, f) = self.single(path)?;
        if f.kind != Kind::Bool {
            return Err(mismatch("bool", &f));
        }
        b.values.insert(i, Value::Bool(v));
        Ok(())
    }

    /// Any integer or float field. An integer field checks the range.
    pub fn set_i64(&mut self, path: &str, v: i64) -> Result<(), FieldError> {
        let (b, i, f) = self.single(path)?;
        let value = match f.kind {
            Kind::I8 if i8::try_from(v).is_ok() => Value::Int(v),
            Kind::I16 if i16::try_from(v).is_ok() => Value::Int(v),
            Kind::I32 if i32::try_from(v).is_ok() => Value::Int(v),
            Kind::I64 => Value::Int(v),
            Kind::U8 if u8::try_from(v).is_ok() => Value::UInt(v as u64),
            Kind::U16 if u16::try_from(v).is_ok() => Value::UInt(v as u64),
            Kind::U32 if u32::try_from(v).is_ok() => Value::UInt(v as u64),
            Kind::U64 if v >= 0 => Value::UInt(v as u64),
            Kind::F32 | Kind::F64 => Value::Float(v as f64),
            Kind::Bool | Kind::Str | Kind::Msg(_) => return Err(mismatch("integer", &f)),
            _ => return Err(FieldError::Range(format!("{v} for {}", f.name))),
        };
        b.values.insert(i, value);
        Ok(())
    }

    pub fn set_u64(&mut self, path: &str, v: u64) -> Result<(), FieldError> {
        let (b, i, f) = self.single(path)?;
        let value = match f.kind {
            Kind::U8 if u8::try_from(v).is_ok() => Value::UInt(v),
            Kind::U16 if u16::try_from(v).is_ok() => Value::UInt(v),
            Kind::U32 if u32::try_from(v).is_ok() => Value::UInt(v),
            Kind::U64 => Value::UInt(v),
            Kind::I8 if i8::try_from(v).is_ok() => Value::Int(v as i64),
            Kind::I16 if i16::try_from(v).is_ok() => Value::Int(v as i64),
            Kind::I32 if i32::try_from(v).is_ok() => Value::Int(v as i64),
            Kind::I64 if i64::try_from(v).is_ok() => Value::Int(v as i64),
            Kind::F32 | Kind::F64 => Value::Float(v as f64),
            Kind::Bool | Kind::Str | Kind::Msg(_) => return Err(mismatch("integer", &f)),
            _ => return Err(FieldError::Range(format!("{v} for {}", f.name))),
        };
        b.values.insert(i, value);
        Ok(())
    }

    /// A float32 or float64 field. An integer field refuses a float.
    pub fn set_f64(&mut self, path: &str, v: f64) -> Result<(), FieldError> {
        let (b, i, f) = self.single(path)?;
        if !matches!(f.kind, Kind::F32 | Kind::F64) {
            return Err(mismatch("float", &f));
        }
        b.values.insert(i, Value::Float(v));
        Ok(())
    }

    pub fn set_string(&mut self, path: &str, v: &str) -> Result<(), FieldError> {
        let (b, i, f) = self.single(path)?;
        if f.kind != Kind::Str {
            return Err(mismatch("string", &f));
        }
        b.values.insert(i, Value::Str(v.to_owned()));
        Ok(())
    }

    /// A `builtin_interfaces/Time` field from seconds (ChROSMessage::SetTime).
    pub fn set_time(&mut self, path: &str, seconds: f64) -> Result<(), FieldError> {
        let [sec, nanosec] =
            super::stamp(seconds).ok_or_else(|| FieldError::Range(format!("time {seconds}")))?;
        self.set_i64(&format!("{path}.sec"), sec.into())?;
        self.set_u64(&format!("{path}.nanosec"), nanosec.into())
    }

    /// A string array or sequence (ChROSMessage::SetStringArray).
    pub fn set_strings(&mut self, path: &str, items: &[&str]) -> Result<(), FieldError> {
        let (b, index) = self.locate(path)?;
        let field = b.schema.types[b.ty].fields[index].clone();
        let fits = match field.shape {
            Shape::Single => false,
            Shape::Array(n) => items.len() == n,
            Shape::Sequence(bound) => bound.is_none_or(|n| items.len() <= n),
        };
        if field.kind != Kind::Str || !fits {
            return Err(mismatch(
                "a string array or sequence of this length",
                &field,
            ));
        }
        b.values.insert(
            index,
            Value::Strs(items.iter().map(|s| (*s).to_owned()).collect()),
        );
        Ok(())
    }

    /// A primitive array or sequence from little-endian element bytes.
    pub fn set_blob(&mut self, path: &str, bytes: &[u8], count: usize) -> Result<(), FieldError> {
        let (b, index) = self.locate(path)?;
        let field = b.schema.types[b.ty].fields[index].clone();
        if !field.kind.primitive() || field.shape == Shape::Single {
            return Err(mismatch("a primitive array or sequence", &field));
        }
        let size = field.kind.size();
        if count.checked_mul(size) != Some(bytes.len()) {
            return Err(mismatch("byte count", &field));
        }
        let fits = match field.shape {
            Shape::Array(n) => count == n,
            Shape::Sequence(bound) => bound.is_none_or(|n| count <= n),
            Shape::Single => false,
        };
        if !fits {
            return Err(FieldError::Range(format!(
                "{count} elements for {}",
                field.name
            )));
        }
        if field.kind == Kind::Bool && bytes.iter().any(|v| *v > 1) {
            return Err(FieldError::Range(format!(
                "bool elements for {}",
                field.name
            )));
        }
        b.values.insert(
            index,
            Value::Blob {
                bytes: bytes.to_vec(),
                count,
            },
        );
        Ok(())
    }

    pub fn set_f64_slice(&mut self, path: &str, v: &[f64]) -> Result<(), FieldError> {
        let bytes: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
        self.set_blob(path, &bytes, v.len())
    }

    pub fn set_f32_slice(&mut self, path: &str, v: &[f32]) -> Result<(), FieldError> {
        let bytes: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
        self.set_blob(path, &bytes, v.len())
    }

    pub fn set_bytes(&mut self, path: &str, v: &[u8]) -> Result<(), FieldError> {
        self.set_blob(path, v, v.len())
    }

    /// Append an element to a message sequence and return its builder.
    pub fn append(&mut self, path: &str) -> Result<&mut MessageBuilder, FieldError> {
        let (b, index) = self.locate(path)?;
        let field = b.schema.types[b.ty].fields[index].clone();
        let (Kind::Msg(inner), shape) = (field.kind, field.shape) else {
            return Err(mismatch("a message sequence", &field));
        };
        let limit = match shape {
            Shape::Single => return Err(mismatch("a message sequence", &field)),
            Shape::Array(n) => Some(n),
            Shape::Sequence(bound) => bound,
        };
        let fresh = b.child(inner);
        let Value::Msgs(items) = b
            .values
            .entry(index)
            .or_insert_with(|| Value::Msgs(Vec::new()))
        else {
            return Err(mismatch("a message sequence", &field));
        };
        if limit.is_some_and(|n| items.len() >= n) {
            return Err(FieldError::Range(format!(
                "too many elements for {}",
                field.name
            )));
        }
        items.push(fresh);
        Ok(items.last_mut().expect("just pushed"))
    }

    /// The encapsulated CDR bytes of the message.
    pub fn encode(&self) -> Result<Vec<u8>, FieldError> {
        let mut w = CdrWriter::new();
        self.write_body(&mut w)?;
        Ok(w.finish())
    }

    fn write_body(&self, w: &mut CdrWriter) -> Result<(), FieldError> {
        for (i, field) in self.schema.types[self.ty].fields.iter().enumerate() {
            match self.values.get(&i) {
                None => self.schema.write_default(w, field)?,
                Some(v) => self.write_field(w, field, v)?,
            }
        }
        Ok(())
    }

    fn write_field(
        &self,
        w: &mut CdrWriter,
        field: &Field,
        value: &Value,
    ) -> Result<(), FieldError> {
        let bad = || mismatch("stored value", field);
        match (field.shape, value) {
            (Shape::Single, Value::Msg(m)) => m.write_body(w),
            (Shape::Single, Value::Str(s)) => Ok(w.string(s)?),
            (Shape::Single, v) => {
                match (field.kind, v) {
                    (Kind::Bool, Value::Bool(x)) => w.bool(*x),
                    (Kind::I8, Value::Int(x)) => w.i8(*x as i8),
                    (Kind::I16, Value::Int(x)) => w.i16(*x as i16),
                    (Kind::I32, Value::Int(x)) => w.i32(*x as i32),
                    (Kind::I64, Value::Int(x)) => w.i64(*x),
                    (Kind::U8, Value::UInt(x)) => w.u8(*x as u8),
                    (Kind::U16, Value::UInt(x)) => w.u16(*x as u16),
                    (Kind::U32, Value::UInt(x)) => w.u32(*x as u32),
                    (Kind::U64, Value::UInt(x)) => w.u64(*x),
                    (Kind::F32, Value::Float(x)) => w.f32(*x as f32),
                    (Kind::F64, Value::Float(x)) => w.f64(*x),
                    _ => return Err(bad()),
                }
                Ok(())
            }
            (shape, Value::Msgs(items)) => {
                let Kind::Msg(inner) = field.kind else {
                    return Err(bad());
                };
                if let Shape::Sequence(_) = shape {
                    w.u32(items.len() as u32);
                }
                for item in items {
                    item.write_body(w)?;
                }
                if let Shape::Array(n) = shape {
                    for _ in items.len()..n {
                        self.schema.write_default_body(w, inner)?;
                    }
                }
                Ok(())
            }
            (shape, Value::Strs(items)) => {
                if let Shape::Sequence(_) = shape {
                    w.u32(items.len() as u32);
                }
                for s in items {
                    w.string(s)?;
                }
                Ok(())
            }
            (shape, Value::Blob { bytes, count }) => {
                if let Shape::Sequence(_) = shape {
                    w.u32(*count as u32);
                }
                if *count > 0 {
                    w.align(field.kind.size());
                    w.bytes(bytes);
                }
                Ok(())
            }
            _ => Err(bad()),
        }
    }
}

/// A value read from a message.
#[derive(Debug, Clone, PartialEq)]
pub enum Val {
    Bool(bool),
    Int(i64),
    UInt(u64),
    Float(f64),
    Str(String),
    /// Little-endian elements of a primitive array or sequence.
    Blob {
        bytes: Vec<u8>,
        count: usize,
    },
    Strs(Vec<String>),
    Msg(Decoded),
    Msgs(Vec<Decoded>),
}

/// A message read from CDR. Read a field by dot path, as ChROSMessageView does.
#[derive(Debug, Clone, PartialEq)]
pub struct Decoded {
    pub type_name: String,
    fields: Vec<(String, Val)>,
}

impl Decoded {
    pub fn get(&self, path: &str) -> Option<&Val> {
        let (head, rest) = match path.split_once('.') {
            Some((h, r)) => (h, Some(r)),
            None => (path, None),
        };
        let (_, value) = self.fields.iter().find(|(n, _)| n == head)?;
        match (rest, value) {
            (None, v) => Some(v),
            (Some(r), Val::Msg(m)) => m.get(r),
            _ => None,
        }
    }

    pub fn f64(&self, path: &str) -> Option<f64> {
        match self.get(path)? {
            Val::Float(v) => Some(*v),
            _ => None,
        }
    }

    pub fn i64(&self, path: &str) -> Option<i64> {
        match self.get(path)? {
            Val::Int(v) => Some(*v),
            Val::UInt(v) => i64::try_from(*v).ok(),
            _ => None,
        }
    }

    pub fn u64(&self, path: &str) -> Option<u64> {
        match self.get(path)? {
            Val::UInt(v) => Some(*v),
            Val::Int(v) => u64::try_from(*v).ok(),
            _ => None,
        }
    }

    pub fn bool(&self, path: &str) -> Option<bool> {
        match self.get(path)? {
            Val::Bool(v) => Some(*v),
            _ => None,
        }
    }

    pub fn string(&self, path: &str) -> Option<&str> {
        match self.get(path)? {
            Val::Str(v) => Some(v),
            _ => None,
        }
    }

    /// Element count of a sequence or array.
    pub fn count(&self, path: &str) -> Option<usize> {
        match self.get(path)? {
            Val::Msgs(v) => Some(v.len()),
            Val::Strs(v) => Some(v.len()),
            Val::Blob { count, .. } => Some(*count),
            _ => None,
        }
    }

    /// Element `index` of a message sequence.
    pub fn message(&self, path: &str, index: usize) -> Option<&Decoded> {
        match self.get(path)? {
            Val::Msgs(v) => v.get(index),
            _ => None,
        }
    }

    /// The little-endian bytes of a primitive array or sequence.
    pub fn blob(&self, path: &str) -> Option<&[u8]> {
        match self.get(path)? {
            Val::Blob { bytes, .. } => Some(bytes),
            _ => None,
        }
    }

    /// `ChROSMessageView::GetStringArray`: the items of a string array or
    /// sequence. `None` for a field of another kind.
    pub fn strings(&self, path: &str) -> Option<&[String]> {
        match self.get(path)? {
            Val::Strs(v) => Some(v),
            _ => None,
        }
    }

    /// `ChROSMessageView::GetTimeSec`: a `builtin_interfaces/msg/Time`-shaped
    /// field in seconds, `sec + nanosec * 1e-9` in f64 as the C++ computes it.
    /// `None` when the field has no integer `sec` and `nanosec`.
    pub fn time_sec(&self, path: &str) -> Option<f64> {
        let Val::Msg(stamp) = self.get(path)? else {
            return None;
        };
        Some(stamp.i64("sec")? as f64 + stamp.u64("nanosec")? as f64 * 1e-9)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn describe_type_lists_the_root_then_the_nested_types() {
        let header = MessageBuilder::standard("std_msgs/msg/Header").unwrap();
        assert_eq!(
            header.describe_type(),
            "std_msgs/msg/Header\n  builtin_interfaces/msg/Time stamp\n  string frame_id\n\n  \
             # nested type\nbuiltin_interfaces/msg/Time\n  int32 sec\n  uint32 nanosec\n"
        );
        let schema = Schema::parse(
            "type a/msg/Leaf\n  uint8 v\ntype a/msg/Mid\n  a/msg/Leaf[2] l\n\
             type a/msg/Root\n  a/msg/Mid[] m\n  a/msg/Leaf[<=3] l\n  float64 x",
        )
        .unwrap();
        assert_eq!(
            schema.describe("a/msg/Root").unwrap(),
            "a/msg/Root\n  a/msg/Mid[] m\n  a/msg/Leaf[<=3] l\n  float64 x\n\n  # nested type\n\
             a/msg/Mid\n  a/msg/Leaf[2] l\n  uint8 v\n"
                .replace("  uint8 v\n", "\n  # nested type\na/msg/Leaf\n  uint8 v\n")
        );
        assert_eq!(schema.describe("a/msg/None"), None);
    }

    #[test]
    fn clear_restores_the_defaults() {
        let mut m = MessageBuilder::standard("std_msgs/msg/Header").unwrap();
        let empty = m.encode().unwrap();
        m.set_string("frame_id", "base").unwrap();
        m.set_time("stamp", 2.5).unwrap();
        assert_ne!(m.encode().unwrap(), empty);
        m.clear();
        assert_eq!(m.encode().unwrap(), empty);
    }

    #[test]
    fn strings_and_time_sec_read_back() {
        let schema = Arc::new(
            Schema::parse(
                "type builtin_interfaces/msg/Time\n  int32 sec\n  uint32 nanosec\n\
                 type a/msg/M\n  builtin_interfaces/msg/Time t\n  string[] names\n  int32 n",
            )
            .unwrap(),
        );
        let mut m = MessageBuilder::new(&schema, "a/msg/M").unwrap();
        m.set_strings("names", &["left", "", "right"]).unwrap();
        m.set_i64("t.sec", -3).unwrap();
        m.set_u64("t.nanosec", 250_000_000).unwrap();
        let d = schema.decode("a/msg/M", &m.encode().unwrap()).unwrap();
        assert_eq!(d.strings("names").unwrap(), ["left", "", "right"]);
        assert_eq!(d.time_sec("t"), Some(-3. + 250_000_000. * 1e-9));
        assert_eq!(d.strings("n"), None);
        assert_eq!(d.time_sec("n"), None);
        assert_eq!(d.time_sec("names"), None);
    }
}
