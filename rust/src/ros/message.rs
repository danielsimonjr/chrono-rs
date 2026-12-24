//! Schema-driven ROS 2 messages without ROS: a port of `core/ChROSSchema`
//! and `core/ChROSMessageCodec`. A [Schema] holds message types. A
//! [MessageBuilder] sets fields by dot path (`"header.frame_id"`) and writes
//! CDR; [super::MessageReader] reads fields by path from CDR bytes. A field that is not set gets the default value (zero, empty string,
//! empty sequence). [Decoded] reads a message back into a tree.

use super::cdr::{CdrError, CdrReader, CdrWriter};
use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Bool,
    /// `byte`, 8 bits on the wire.
    Octet,
    /// `char`, an unsigned byte on the wire.
    Char,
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
    /// `wstring`: known, but no message with one can be written or read.
    WStr,
    Msg(usize),
}

impl Kind {
    /// `FieldKindName` of core/ChROSSchema.cpp.
    pub fn name(self) -> &'static str {
        match self {
            Kind::Bool => "bool",
            Kind::Octet => "octet",
            Kind::Char => "char",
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
            Kind::WStr => "wstring",
            Kind::Msg(_) => "message",
        }
    }

    /// Wire size and alignment, 0 for a string or a message.
    pub(super) fn size(self) -> usize {
        match self {
            Kind::Bool | Kind::Octet | Kind::Char | Kind::U8 | Kind::I8 => 1,
            Kind::U16 | Kind::I16 => 2,
            Kind::U32 | Kind::I32 | Kind::F32 => 4,
            Kind::U64 | Kind::I64 | Kind::F64 => 8,
            Kind::Str | Kind::WStr | Kind::Msg(_) => 0,
        }
    }

    /// `IsPrimitive`: true for a kind with a fixed wire size.
    pub fn primitive(self) -> bool {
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

/// The text of the C++ exceptions: `SchemaError`, `FieldError` and `CdrError`.
impl std::fmt::Display for FieldError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FieldError::UnknownType(t) => write!(f, "schema error: no type '{t}'"),
            FieldError::Syntax(t) => write!(f, "schema error: {t}"),
            FieldError::UnknownField(t) | FieldError::Mismatch(t) | FieldError::Range(t) => {
                write!(f, "field error: {t}")
            }
            FieldError::Cdr(e) => write!(
                f,
                "CDR error: {}",
                match e {
                    CdrError::Short => "input truncated",
                    CdrError::Encapsulation => "unsupported CDR encapsulation",
                    CdrError::String => "malformed CDR string",
                    CdrError::Length => "a length does not fit the data",
                }
            ),
        }
    }
}

impl std::error::Error for FieldError {}

impl From<CdrError> for FieldError {
    fn from(e: CdrError) -> Self {
        FieldError::Cdr(e)
    }
}

/// Deepest nesting of messages: C++ has no limit and overflows its stack on a type that
/// holds itself.
pub(super) const MAX_DEPTH: usize = 32;

/// Most bytes of one encoded message.
const MAX_MESSAGE: usize = 1 << 30;

/// Counts the messages of one walk that take no bytes. The data does not bound their
/// number, so a walk stops above 65536 of them.
#[derive(Default)]
pub(super) struct Empties(usize);

impl Empties {
    pub(super) fn charge(&mut self, start: usize, end: usize) -> Result<(), FieldError> {
        self.0 += usize::from(start == end);
        if self.0 > 1 << 16 {
            return Err(FieldError::Range(
                "more than 65536 messages without data".into(),
            ));
        }
        Ok(())
    }
}

/// `SplitPath`: the segments of a dot path, none of them empty.
pub(super) fn split_path(path: &str) -> Result<Vec<&str>, FieldError> {
    let segments: Vec<&str> = path.split('.').collect();
    if segments.iter().any(|s| s.is_empty()) {
        return Err(FieldError::UnknownField(format!(
            "malformed field path '{path}' (empty segment)"
        )));
    }
    Ok(segments)
}

/// `DescribeArray` of core/ChROSMessageCodec.cpp.
pub(super) fn array_text(shape: Shape) -> String {
    match shape {
        Shape::Single => "a scalar".into(),
        Shape::Array(n) => format!("a fixed array of {n}"),
        Shape::Sequence(Some(n)) => format!("a sequence bounded by {n}"),
        Shape::Sequence(None) => "a sequence".into(),
    }
}

fn reject_wstring(field: &Field, at: &str) -> Result<(), FieldError> {
    if field.kind == Kind::WStr {
        return Err(FieldError::Mismatch(format!(
            "field '{at}' is a wstring, which chrono_ros does not support (no real-world \
             message uses it; choose a message type without wstring fields)"
        )));
    }
    Ok(())
}

/// A CDR stream of at most `limit` bytes.
struct Sink {
    w: CdrWriter,
    limit: usize,
    empties: Empties,
}

impl Sink {
    /// Refuse a stream that `more` bytes would take over the limit.
    fn room(&self, more: usize) -> Result<(), FieldError> {
        if more > self.limit.saturating_sub(self.w.bytes_written()) {
            return Err(FieldError::Range(format!(
                "the message takes more than {} bytes",
                self.limit
            )));
        }
        Ok(())
    }
}

/// Message types, and the root type when the schema is that of one message.
#[derive(Debug, Clone)]
pub struct Schema {
    types: Vec<TypeDef>,
    root: Option<usize>,
}

impl Schema {
    pub(super) fn new(types: Vec<TypeDef>, root: Option<usize>) -> Self {
        Self { types, root }
    }

    /// `RootIndex()`; `None` for a set of types without a root, such as [Schema::standard].
    pub fn root_index(&self) -> Option<usize> {
        self.root
    }

    /// `Root()`.
    pub fn root(&self) -> Option<&TypeDef> {
        self.types.get(self.root?)
    }

    /// `At()`: the type at `index`, or an error out of range.
    pub fn at(&self, index: usize) -> Result<&TypeDef, FieldError> {
        self.types.get(index).ok_or_else(|| {
            FieldError::Syntax(format!(
                "type index {index} out of range (have {} types)",
                self.types.len()
            ))
        })
    }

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
                            s.parse::<u32>()
                                .map(|n| n as usize)
                                .map_err(|_| FieldError::Syntax(ty.clone()))
                        };
                        let shape = if inner.is_empty() {
                            Shape::Sequence(None)
                        } else if let Some(bound) = inner.strip_prefix("<=") {
                            Shape::Sequence(Some(number(bound)?))
                        } else {
                            match number(inner)? {
                                0 => return Err(FieldError::Syntax(ty.clone())),
                                n => Shape::Array(n),
                            }
                        };
                        (&ty[..i], shape)
                    }
                };
                let kind = match base {
                    "bool" => Kind::Bool,
                    "byte" | "octet" => Kind::Octet,
                    "char" => Kind::Char,
                    "uint8" => Kind::U8,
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
                    "wstring" => Kind::WStr,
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
        Ok(Schema::new(types, None))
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

    /// The schema of one message: `type_name` as the root, then the types nested in it in
    /// the order a depth-first walk of the fields meets them, as `AddTypeRecursive` of
    /// ChROSNodeTypeSupport.cpp builds it. `None` for an unknown type.
    pub fn rooted(&self, type_name: &str) -> Option<Schema> {
        let root = self.find(type_name)?;
        let mut order = vec![root];
        let mut place = vec![None; self.types.len()];
        place[root] = Some(0);
        // Pre-order: a type is listed before the types its fields nest.
        let mut stack = vec![(root, 0)];
        while let Some((ty, field)) = stack.pop() {
            let Some(f) = self.types[ty].fields.get(field) else {
                continue;
            };
            stack.push((ty, field + 1));
            if let Kind::Msg(inner) = f.kind {
                if place[inner].is_none() {
                    place[inner] = Some(order.len());
                    order.push(inner);
                    stack.push((inner, 0));
                }
            }
        }
        let mut types: Vec<TypeDef> = order.iter().map(|&t| self.types[t].clone()).collect();
        for field in types.iter_mut().flat_map(|t| &mut t.fields) {
            if let Kind::Msg(inner) = &mut field.kind {
                *inner = place[*inner]?;
            }
        }
        Some(Schema::new(types, Some(0)))
    }

    /// The field layout of `type_name` and of every type nested in it, as
    /// `ChROSMessage::DescribeType` prints it. `None` for an unknown type.
    pub fn describe(&self, type_name: &str) -> Option<String> {
        self.rooted(type_name).map(|s| s.to_text())
    }

    /// `ToString()`: every type with its fields, in a layout like a .msg file.
    pub fn to_text(&self) -> String {
        let mut out = String::new();
        for (i, t) in self.types.iter().enumerate() {
            if i > 0 {
                out.push('\n');
            }
            if self.root != Some(i) {
                out.push_str("  # nested type\n");
            }
            out.push_str(&t.name);
            out.push('\n');
            for f in &t.fields {
                out.push_str("  ");
                out.push_str(match f.kind {
                    Kind::Msg(inner) => &self.types[inner].name,
                    k => k.name(),
                });
                match f.shape {
                    Shape::Single => {}
                    Shape::Array(n) => out.push_str(&format!("[{n}]")),
                    Shape::Sequence(Some(n)) => out.push_str(&format!("[<={n}]")),
                    Shape::Sequence(None) => out.push_str("[]"),
                }
                out.push(' ');
                out.push_str(&f.name);
                out.push('\n');
            }
        }
        out
    }

    pub(super) fn field_index(&self, ty: usize, name: &str) -> Result<usize, FieldError> {
        let t = &self.types[ty];
        t.fields.iter().position(|f| f.name == name).ok_or_else(|| {
            let fields: Vec<&str> = t.fields.iter().map(|f| f.name.as_str()).collect();
            FieldError::UnknownField(format!(
                "no field '{name}' in {} (available fields: {})",
                t.name,
                fields.join(", ")
            ))
        })
    }

    // The value of an unset field, as C++ SerializeDefaultField writes it.
    fn write_default(&self, s: &mut Sink, field: &Field, depth: usize) -> Result<(), FieldError> {
        reject_wstring(field, &field.name)?;
        let count = match field.shape {
            Shape::Single => 1,
            Shape::Array(n) => n,
            Shape::Sequence(_) => {
                s.w.u32(0);
                return Ok(());
            }
        };
        match field.kind {
            Kind::Msg(t) => {
                for _ in 0..count {
                    self.write_default_body(s, t, depth + 1)?;
                }
            }
            Kind::Str => {
                for _ in 0..count {
                    s.room(8)?;
                    s.w.string("")?;
                }
            }
            kind => {
                s.w.align(kind.size());
                let bytes = count.saturating_mul(kind.size());
                s.room(bytes)?;
                s.w.zeros(bytes);
            }
        }
        Ok(())
    }

    fn write_default_body(&self, s: &mut Sink, ty: usize, depth: usize) -> Result<(), FieldError> {
        if depth > MAX_DEPTH {
            return Err(too_deep());
        }
        let start = s.w.bytes_written();
        for field in &self.types[ty].fields {
            s.room(8)?;
            self.write_default(s, field, depth)?;
        }
        s.empties.charge(start, s.w.bytes_written())
    }

    /// Read a message of type `type_name` from an encapsulated CDR buffer.
    pub fn decode(&self, type_name: &str, bytes: &[u8]) -> Result<Decoded, FieldError> {
        let ty = self
            .find(type_name)
            .ok_or_else(|| FieldError::UnknownType(type_name.to_owned()))?;
        let mut r = CdrReader::new(bytes)?;
        self.read_body(&mut r, ty, 0, &mut Empties::default())
    }

    fn read_body(
        &self,
        r: &mut CdrReader,
        ty: usize,
        depth: usize,
        empties: &mut Empties,
    ) -> Result<Decoded, FieldError> {
        if depth > MAX_DEPTH {
            return Err(too_deep());
        }
        let start = r.position();
        let def = &self.types[ty];
        let mut fields = Vec::with_capacity(def.fields.len());
        for field in &def.fields {
            fields.push((
                field.name.clone(),
                self.read_field(r, field, depth, empties)?,
            ));
        }
        empties.charge(start, r.position())?;
        Ok(Decoded {
            type_name: def.name.clone(),
            fields,
        })
    }

    fn read_one(
        &self,
        r: &mut CdrReader,
        kind: Kind,
        depth: usize,
        empties: &mut Empties,
    ) -> Result<Val, FieldError> {
        Ok(match kind {
            Kind::Bool => Val::Bool(r.bool()?),
            Kind::U8 | Kind::Char | Kind::Octet => Val::UInt(r.u8()?.into()),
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
            Kind::WStr => return Err(FieldError::Mismatch("wstring is not supported".into())),
            Kind::Msg(t) => Val::Msg(self.read_body(r, t, depth + 1, empties)?),
        })
    }

    fn read_field(
        &self,
        r: &mut CdrReader,
        field: &Field,
        depth: usize,
        empties: &mut Empties,
    ) -> Result<Val, FieldError> {
        let count = match field.shape {
            Shape::Single => return self.read_one(r, field.kind, depth, empties),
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
                    if let Val::Msg(m) = self.read_one(r, field.kind, depth, empties)? {
                        items.push(m);
                    }
                }
                Ok(Val::Msgs(items))
            }
            Kind::WStr => Err(FieldError::Mismatch("wstring is not supported".into())),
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

/// A message under construction. Setters take a dot path from this message. An error
/// carries the text of the C++ `FieldError`, and the message keeps its earlier values.
#[derive(Debug, Clone)]
pub struct MessageBuilder {
    schema: Arc<Schema>,
    ty: usize,
    depth: usize,
    values: BTreeMap<usize, Value>,
}

fn too_deep() -> FieldError {
    FieldError::Mismatch(format!("messages nest deeper than {MAX_DEPTH}"))
}

/// A field and the message that holds it, found by `Resolve`.
struct Target<'a> {
    owner: &'a mut MessageBuilder,
    index: usize,
    field: Field,
}

impl<'a> Target<'a> {
    /// `Where`: "type.field" for an error text.
    fn at(&self) -> String {
        format!("{}.{}", self.owner.type_name(), self.field.name)
    }

    fn set(self, value: Value) {
        self.owner.values.insert(self.index, value);
    }

    /// "'type.field' is SHAPE of KIND" and what a setter wanted.
    fn mismatch(&self, wanted: &str) -> FieldError {
        FieldError::Mismatch(format!(
            "'{}' is {} of {}{wanted}",
            self.at(),
            array_text(self.field.shape),
            self.field.kind.name()
        ))
    }

    fn out_of_range(&self, value: impl std::fmt::Display) -> FieldError {
        FieldError::Range(format!(
            "value {value} out of range for '{}' ({})",
            self.at(),
            self.field.kind.name()
        ))
    }

    /// The count of an array or sequence against its size or bound.
    fn fits(&self, count: usize, items: &str) -> Result<(), FieldError> {
        let (n, what) = match self.field.shape {
            Shape::Array(n) if count != n => (n, "is a fixed array of"),
            Shape::Sequence(Some(n)) if count > n => (n, "is bounded by"),
            _ => return Ok(()),
        };
        Err(FieldError::Range(format!(
            "'{}' {what} {n} {items}; got {count}",
            self.at()
        )))
    }

    fn primitive_array(&self) -> Result<(), FieldError> {
        reject_wstring(&self.field, &self.at())?;
        if !self.field.kind.primitive() || self.field.shape == Shape::Single {
            return Err(self.mismatch("; SetBlob applies to primitive arrays/sequences"));
        }
        Ok(())
    }

    /// The nested builder of a single message field, made on first use.
    fn nested(self, inner: usize) -> Result<&'a mut MessageBuilder, FieldError> {
        let fresh = self.owner.child(inner)?;
        match self
            .owner
            .values
            .entry(self.index)
            .or_insert_with(|| Value::Msg(Box::new(fresh)))
        {
            Value::Msg(b) => Ok(b),
            _ => unreachable!("a single message field holds a builder"),
        }
    }
}

impl MessageBuilder {
    pub fn new(schema: &Arc<Schema>, type_name: &str) -> Result<Self, FieldError> {
        let ty = schema
            .find(type_name)
            .ok_or_else(|| FieldError::UnknownType(type_name.to_owned()))?;
        Ok(Self::of(schema, ty, 0))
    }

    /// A builder for the root type of a schema, as the C++ constructor.
    pub fn root(schema: &Arc<Schema>) -> Result<Self, FieldError> {
        let ty = schema.root_index().ok_or_else(|| {
            FieldError::Syntax("MessageBuilder requires a finalized schema".into())
        })?;
        Ok(Self::of(schema, ty, 0))
    }

    /// A builder for a type of the standard schema.
    pub fn standard(type_name: &str) -> Result<Self, FieldError> {
        Self::new(&Schema::standard(), type_name)
    }

    fn of(schema: &Arc<Schema>, ty: usize, depth: usize) -> Self {
        Self {
            schema: schema.clone(),
            ty,
            depth,
            values: BTreeMap::new(),
        }
    }

    pub fn type_name(&self) -> &str {
        &self.schema.types[self.ty].name
    }

    /// `TypeIndex()`: the index of this message type in [Self::schema].
    pub fn type_index(&self) -> usize {
        self.ty
    }

    /// `GetSchema()`.
    pub fn schema(&self) -> &Arc<Schema> {
        &self.schema
    }

    /// `ChROSMessage::Clear`: remove every value set so far, so that each
    /// field encodes as its default again.
    pub fn clear(&mut self) {
        self.values.clear();
    }

    /// `ChROSMessage::DescribeType`: the field layout of the root type of the schema and
    /// its nested types. A schema without a root describes this message type.
    pub fn describe_type(&self) -> String {
        match self.schema.root {
            Some(_) => self.schema.to_text(),
            None => self.schema.describe(self.type_name()).unwrap_or_default(),
        }
    }

    fn child(&self, ty: usize) -> Result<MessageBuilder, FieldError> {
        if self.depth == MAX_DEPTH {
            return Err(too_deep());
        }
        Ok(Self::of(&self.schema, ty, self.depth + 1))
    }

    fn target(&mut self, name: &str) -> Result<Target<'_>, FieldError> {
        let index = self.schema.field_index(self.ty, name)?;
        let field = self.schema.types[self.ty].fields[index].clone();
        Ok(Target {
            owner: self,
            index,
            field,
        })
    }

    /// `Resolve`: the builder that owns the last segment of `path`, and its field. Makes
    /// the nested builders on the way.
    fn locate(&mut self, path: &str) -> Result<Target<'_>, FieldError> {
        let mut segments = split_path(path)?;
        let last = segments.pop().unwrap_or_default();
        let mut owner = self;
        for name in segments {
            let t = owner.target(name)?;
            let inner = match (t.field.kind, t.field.shape) {
                (Kind::Msg(inner), Shape::Single) => inner,
                (kind, shape) => {
                    return Err(FieldError::Mismatch(format!(
                        "cannot descend through '{}': it is {} of {}",
                        t.at(),
                        array_text(shape),
                        match kind {
                            Kind::Msg(_) => "messages (use AppendMessage to add elements)",
                            k => k.name(),
                        }
                    )))
                }
            };
            owner = t.nested(inner)?;
        }
        owner.target(last)
    }

    /// `SetBool`.
    pub fn set_bool(&mut self, path: &str, v: bool) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        if t.field.kind != Kind::Bool || t.field.shape != Shape::Single {
            return Err(t.mismatch(", not a bool scalar"));
        }
        t.set(Value::Bool(v));
        Ok(())
    }

    /// `SetInt`: any integer or float field. An integer field checks the range.
    pub fn set_i64(&mut self, path: &str, v: i64) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        reject_wstring(&t.field, &t.at())?;
        if t.field.shape != Shape::Single {
            return Err(FieldError::Mismatch(format!(
                "'{}' is {}; use SetBlob for primitive arrays",
                t.at(),
                array_text(t.field.shape)
            )));
        }
        let signed = |fits: bool| fits.then_some(Value::Int(v));
        let unsigned = |fits: bool| fits.then_some(Value::UInt(v as u64));
        let value = match t.field.kind {
            Kind::I8 => signed(i8::try_from(v).is_ok()),
            Kind::I16 => signed(i16::try_from(v).is_ok()),
            Kind::I32 => signed(i32::try_from(v).is_ok()),
            Kind::I64 => signed(true),
            Kind::U8 | Kind::Char | Kind::Octet => unsigned(u8::try_from(v).is_ok()),
            Kind::U16 => unsigned(u16::try_from(v).is_ok()),
            Kind::U32 => unsigned(u32::try_from(v).is_ok()),
            Kind::U64 => unsigned(v >= 0),
            Kind::F32 | Kind::F64 => Some(Value::Float(v as f64)),
            Kind::Bool | Kind::Str | Kind::WStr | Kind::Msg(_) => {
                return Err(FieldError::Mismatch(format!(
                    "'{}' is a {}, not a numeric field",
                    t.at(),
                    t.field.kind.name()
                )))
            }
        };
        match value {
            Some(value) => t.set(value),
            None => return Err(t.out_of_range(v)),
        }
        Ok(())
    }

    /// `SetUInt`: as [Self::set_i64]; only a uint64 field takes a value above the int64
    /// range.
    pub fn set_u64(&mut self, path: &str, v: u64) -> Result<(), FieldError> {
        if let Ok(v) = i64::try_from(v) {
            return self.set_i64(path, v);
        }
        let t = self.locate(path)?;
        if t.field.kind != Kind::U64 || t.field.shape != Shape::Single {
            return Err(t.out_of_range(v));
        }
        t.set(Value::UInt(v));
        Ok(())
    }

    /// `SetDouble`: a float32 or float64 field. An integer field refuses a float.
    pub fn set_f64(&mut self, path: &str, v: f64) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        if !matches!(t.field.kind, Kind::F32 | Kind::F64) || t.field.shape != Shape::Single {
            return Err(t.mismatch(
                "; SetDouble applies to float scalars only (use SetInt for integer fields)",
            ));
        }
        t.set(Value::Float(v));
        Ok(())
    }

    /// `SetString`.
    pub fn set_string(&mut self, path: &str, v: &str) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        reject_wstring(&t.field, &t.at())?;
        if t.field.kind != Kind::Str || t.field.shape != Shape::Single {
            return Err(t.mismatch(", not a string scalar"));
        }
        t.set(Value::Str(v.to_owned()));
        Ok(())
    }

    /// A `builtin_interfaces/Time` field from seconds (ChROSMessage::SetTime).
    pub fn set_time(&mut self, path: &str, seconds: f64) -> Result<(), FieldError> {
        if !seconds.is_finite() || seconds < 0. {
            return Err(FieldError::Range(format!(
                "SetTime('{path}'): time must be finite and non-negative, got {}",
                if seconds.is_nan() {
                    "nan".to_owned()
                } else {
                    format!("{seconds:.6}")
                }
            )));
        }
        let whole = seconds as i64;
        let nanos = ((seconds - whole as f64) * 1e9).round() as i64;
        let stamp = self.nested(path)?;
        stamp.set_i64("sec", whole.saturating_add(nanos / 1_000_000_000))?;
        stamp.set_i64("nanosec", nanos % 1_000_000_000)
    }

    /// A string array or sequence (ChROSMessage::SetStringArray).
    pub fn set_strings(&mut self, path: &str, items: &[&str]) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        reject_wstring(&t.field, &t.at())?;
        if t.field.kind != Kind::Str || t.field.shape == Shape::Single {
            return Err(t.mismatch(", not a string array/sequence"));
        }
        t.fits(items.len(), "strings")?;
        t.set(Value::Strs(items.iter().map(|s| (*s).to_owned()).collect()));
        Ok(())
    }

    /// `SetBlobCopy`: a primitive array or sequence from the little-endian bytes of
    /// `count` elements. `SetBlob`, which borrows the bytes, is the same function.
    pub fn set_blob(&mut self, path: &str, bytes: &[u8], count: usize) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        t.primitive_array()?;
        t.fits(count, "elements")?;
        if count.checked_mul(t.field.kind.size()) != Some(bytes.len()) {
            return Err(FieldError::Mismatch(format!(
                "SetBlob for '{}': {} bytes for {count} elements",
                t.at(),
                bytes.len()
            )));
        }
        if t.field.kind == Kind::Bool && bytes.iter().any(|v| *v > 1) {
            return Err(FieldError::Range(format!(
                "SetBlob for '{}': a bool element is not 0 or 1",
                t.at()
            )));
        }
        t.set(Value::Blob {
            bytes: bytes.to_vec(),
            count,
        });
        Ok(())
    }

    /// `SetBlobBytes`: as [Self::set_blob], with the element count from the byte count.
    pub fn set_bytes(&mut self, path: &str, bytes: &[u8]) -> Result<(), FieldError> {
        let t = self.locate(path)?;
        t.primitive_array()?;
        let size = t.field.kind.size();
        if !bytes.len().is_multiple_of(size) {
            return Err(FieldError::Mismatch(format!(
                "'{}': a buffer of {} bytes is not a whole number of {size}-byte {} elements",
                t.at(),
                bytes.len(),
                t.field.kind.name()
            )));
        }
        self.set_blob(path, bytes, bytes.len() / size)
    }

    /// `GetNested`: the builder of a single nested message, made on first use.
    pub fn nested(&mut self, path: &str) -> Result<&mut MessageBuilder, FieldError> {
        let t = self.locate(path)?;
        match (t.field.kind, t.field.shape) {
            (Kind::Msg(inner), Shape::Single) => t.nested(inner),
            _ => Err(t.mismatch(", not a singular nested message")),
        }
    }

    pub fn set_f64_slice(&mut self, path: &str, v: &[f64]) -> Result<(), FieldError> {
        let bytes: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
        self.set_blob(path, &bytes, v.len())
    }

    pub fn set_f32_slice(&mut self, path: &str, v: &[f32]) -> Result<(), FieldError> {
        let bytes: Vec<u8> = v.iter().flat_map(|x| x.to_le_bytes()).collect();
        self.set_blob(path, &bytes, v.len())
    }

    /// `AppendMessage`: append an element to a message array or sequence and return its
    /// builder.
    pub fn append(&mut self, path: &str) -> Result<&mut MessageBuilder, FieldError> {
        let t = self.locate(path)?;
        let inner = match (t.field.kind, t.field.shape) {
            (Kind::Msg(inner), Shape::Array(_) | Shape::Sequence(_)) => inner,
            _ => return Err(t.mismatch(", not a message array/sequence")),
        };
        let fresh = t.owner.child(inner)?;
        let full = |n: usize| {
            FieldError::Range(format!("'{}' cannot hold more than {n} elements", t.at()))
        };
        let limit = match t.field.shape {
            Shape::Array(n) | Shape::Sequence(Some(n)) => Some((n, full(n))),
            _ => None,
        };
        let Value::Msgs(items) = t
            .owner
            .values
            .entry(t.index)
            .or_insert_with(|| Value::Msgs(Vec::new()))
        else {
            unreachable!("a message sequence holds builders");
        };
        if let Some((_, error)) = limit.filter(|(n, _)| items.len() >= *n) {
            return Err(error);
        }
        items.push(fresh);
        Ok(items.last_mut().expect("just pushed"))
    }

    /// The encapsulated CDR bytes of the message, at most 1 GiB.
    pub fn encode(&self) -> Result<Vec<u8>, FieldError> {
        self.encode_within(MAX_MESSAGE)
    }

    /// As [Self::encode], with an error for a message of more than `limit` bytes. A fixed
    /// array takes its whole size even when it is not set.
    pub fn encode_within(&self, limit: usize) -> Result<Vec<u8>, FieldError> {
        let mut s = Sink {
            w: CdrWriter::new(),
            limit,
            empties: Empties::default(),
        };
        self.write_body(&mut s)?;
        s.room(0)?;
        Ok(s.w.finish())
    }

    fn write_body(&self, s: &mut Sink) -> Result<(), FieldError> {
        let start = s.w.bytes_written();
        for (i, field) in self.schema.types[self.ty].fields.iter().enumerate() {
            match self.values.get(&i) {
                None => self.schema.write_default(s, field, self.depth)?,
                Some(v) => self.write_field(s, field, v)?,
            }
        }
        s.empties.charge(start, s.w.bytes_written())
    }

    fn write_field(&self, s: &mut Sink, field: &Field, value: &Value) -> Result<(), FieldError> {
        let bad = || FieldError::Mismatch(format!("stored value of '{}'", field.name));
        let w = &mut s.w;
        match (field.shape, value) {
            (Shape::Single, Value::Msg(m)) => m.write_body(s),
            (Shape::Single, Value::Str(text)) => Ok(w.string(text)?),
            (Shape::Single, v) => {
                match (field.kind, v) {
                    (Kind::Bool, Value::Bool(x)) => w.bool(*x),
                    (Kind::I8, Value::Int(x)) => w.i8(*x as i8),
                    (Kind::I16, Value::Int(x)) => w.i16(*x as i16),
                    (Kind::I32, Value::Int(x)) => w.i32(*x as i32),
                    (Kind::I64, Value::Int(x)) => w.i64(*x),
                    (Kind::U8 | Kind::Char | Kind::Octet, Value::UInt(x)) => w.u8(*x as u8),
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
                    item.write_body(s)?;
                }
                if let Shape::Array(n) = shape {
                    for _ in items.len()..n {
                        self.schema.write_default_body(s, inner, self.depth + 1)?;
                    }
                }
                Ok(())
            }
            (shape, Value::Strs(items)) => {
                if let Shape::Sequence(_) = shape {
                    w.u32(items.len() as u32);
                }
                for text in items {
                    w.string(text)?;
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

    /// The header schema of the C++ case "root-last" of ros-message.sh.
    fn header_schema() -> Arc<Schema> {
        Arc::new(
            Schema::parse(
                "type Time\n  int32 sec\n  uint32 nanosec\n\
                 type Header\n  Time stamp\n  string frame_id",
            )
            .unwrap(),
        )
    }

    fn hex(bytes: &[u8]) -> String {
        bytes.iter().map(|b| format!("{b:02x}")).collect()
    }

    fn sink() -> Sink {
        Sink {
            w: CdrWriter::new(),
            limit: MAX_MESSAGE,
            empties: Empties::default(),
        }
    }

    // Resolve, Field and Where of core::MessageBuilder: the owner of the last
    // segment, the index of its field, and the texts of fail,paths of
    // ros-message.csv.
    #[test]
    fn locate_target_and_at_resolve_a_path() {
        let schema = header_schema();
        let mut m = MessageBuilder::new(&schema, "Header").unwrap();
        let t = m.target("frame_id").unwrap();
        assert_eq!((t.index, t.at().as_str()), (1, "Header.frame_id"));
        let t = m.target("stamp").unwrap();
        assert_eq!((t.index, t.at().as_str()), (0, "Header.stamp"));
        assert_eq!(
            m.target("none").err().unwrap().to_string(),
            "field error: no field 'none' in Header (available fields: stamp, frame_id)"
        );
        let t = m.locate("stamp.nanosec").unwrap();
        assert_eq!((t.index, t.at().as_str()), (1, "Time.nanosec"));
        assert_eq!(t.owner.type_name(), "Time");
        // Resolve made the nested builder of stamp on the way.
        assert!(matches!(m.values.get(&0), Some(Value::Msg(_))));
        assert_eq!(
            m.locate("stamp.sec.x").err().unwrap().to_string(),
            "field error: cannot descend through 'Time.sec': it is a scalar of int32"
        );
        for path in ["", "stamp.", ".stamp", "stamp..sec"] {
            assert_eq!(
                m.locate(path).err().unwrap().to_string(),
                format!("field error: malformed field path '{path}' (empty segment)")
            );
        }
    }

    // SerializeBody and SerializeField write the set values; SerializeDefaultBody
    // and SerializeDefaultField the unset ones. Bytes of build,header and
    // build,header-2 of ros-message.csv.
    #[test]
    fn write_body_field_and_defaults_equal_cpp() {
        let schema = header_schema();
        let mut m = MessageBuilder::new(&schema, "Header").unwrap();
        m.set_time("stamp", 1.5).unwrap();
        m.set_string("frame_id", "base_link").unwrap();
        let mut s = sink();
        m.write_body(&mut s).unwrap();
        assert_eq!(
            hex(&s.w.finish()),
            "00010000010000000065cd1d0a000000626173655f6c696e6b00"
        );
        // One field alone: the string after the encapsulation header.
        let mut s = sink();
        let field = schema.type_def(1).fields[1].clone();
        m.write_field(&mut s, &field, &Value::Str("ab".into()))
            .unwrap();
        assert_eq!(hex(&s.w.finish()), "0001000003000000616200");
        // A value that does not fit the field is refused.
        let mut s = sink();
        assert!(m.write_field(&mut s, &field, &Value::Bool(true)).is_err());
        // Defaults: a zero time and an empty string.
        let mut s = sink();
        schema.write_default_body(&mut s, 1, 0).unwrap();
        assert_eq!(hex(&s.w.finish()), "0001000000000000000000000100000000");
        let mut s = sink();
        schema
            .write_default(&mut s, &schema.type_def(0).fields[1], 0)
            .unwrap();
        assert_eq!(hex(&s.w.finish()), "0001000000000000");
        // Past the depth limit the default body fails, as the C++.
        let mut s = sink();
        assert_eq!(
            schema.write_default_body(&mut s, 1, MAX_DEPTH + 1).err(),
            Some(too_deep())
        );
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
