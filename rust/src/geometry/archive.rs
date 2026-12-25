//! ChArchiveOutJSON fields of the geometry classes, with GCC class names.
//! Fields keep the C++ order. A class version appears only at the first use
//! of the class in a document, so one `Writer` or `Reader` serves a whole
//! document.
use crate::{
    math::{Frame, Quat, Vec3},
    vehicle_json::Object,
};
use std::{
    cell::Cell,
    collections::{BTreeMap, BTreeSet},
    fmt::Write as _,
};

// The parsed fields take about 30 times the memory of the text, which must
// stay below the 96 MiB that one Wasm call may use.
pub(crate) const MAX_BYTES: usize = 2 << 20;
const FIRST_ID: u32 = 1_000_000_001;

/// Classes that C++ registers in the object factory use their plain names;
/// the others use the mangled type name.
pub(crate) mod class {
    pub const GEOMETRY: &str = "N6chrono10ChGeometryE";
    pub const VOLUME: &str = "N6chrono8ChVolumeE";
    pub const LINE: &str = "N6chrono6ChLineE";
    pub const VECTOR: &str = "N6chrono9ChVector3IdEE";
    pub const VECTOR2: &str = "N6chrono9ChVector2IdEE";
    pub const COORDSYS: &str = "N6chrono10ChCoordsysIdEE";
    pub const QUATERNION: &str = "N6chrono12ChQuaternionIdEE";
    pub const FRAME: &str = "N6chrono7ChFrameIdEE";
    pub const MATRIX: &str = "N6chrono26ChMatrix_dense_version_tagE";
}

/// Builds one JSON document in field order.
pub(crate) struct Writer {
    out: String,
    seen: BTreeSet<&'static str>,
    next_id: u32,
}

impl Writer {
    /// Write the document `{"root": {...}}`.
    pub fn document(root: &str, fields: impl FnOnce(&mut Self) -> Option<()>) -> Option<String> {
        let mut w = Self {
            out: "{".into(),
            seen: BTreeSet::new(),
            next_id: FIRST_ID,
        };
        w.object(root, fields)?;
        w.out.push('}');
        (w.out.len() <= MAX_BYTES).then_some(w.out)
    }

    fn separate(&mut self) {
        if !self.out.ends_with(['{', '[']) {
            self.out.push(',');
        }
    }

    fn key(&mut self, key: &str) {
        self.separate();
        let _ = write!(self.out, "\"{key}\":");
    }

    /// A field whose JSON text is `value`.
    pub fn raw(&mut self, key: &str, value: impl std::fmt::Display) {
        self.key(key);
        let _ = write!(self.out, "{value}");
    }

    pub fn number(&mut self, key: &str, value: f64) -> Option<()> {
        value.is_finite().then(|| self.raw(key, value))
    }

    /// Text without quotes, escapes or control characters.
    pub fn text(&mut self, key: &str, value: &str) {
        self.raw(key, format_args!("\"{value}\""));
    }

    pub fn object(
        &mut self,
        key: &str,
        fields: impl FnOnce(&mut Self) -> Option<()>,
    ) -> Option<()> {
        self.key(key);
        self.braces(fields)
    }

    fn braces(&mut self, fields: impl FnOnce(&mut Self) -> Option<()>) -> Option<()> {
        self.out.push('{');
        fields(self)?;
        self.out.push('}');
        Some(())
    }

    /// An array of objects.
    pub fn objects<T>(
        &mut self,
        key: &str,
        items: impl IntoIterator<Item = T>,
        mut fields: impl FnMut(&mut Self, T) -> Option<()>,
    ) -> Option<()> {
        self.key(key);
        self.out.push('[');
        for item in items {
            self.separate();
            self.braces(|w| fields(w, item))?;
        }
        self.out.push(']');
        Some(())
    }

    pub fn numbers(&mut self, key: &str, values: &[f64]) -> Option<()> {
        self.key(key);
        self.out.push('[');
        for &x in values {
            x.is_finite().then_some(())?;
            self.separate();
            let _ = write!(self.out, "{x}");
        }
        self.out.push(']');
        Some(())
    }

    pub fn version(&mut self, class: &'static str, version: u32) {
        if self.seen.insert(class) {
            self.raw(&format!("_version_{class}"), version);
        }
    }

    /// The `_type` and `_object_ID` of an object kept by pointer. Returns the ID.
    pub fn identity(&mut self, class: &str) -> u32 {
        self.text("_type", class);
        self.object_id()
    }

    /// The `_object_ID` of an object whose class C++ does not write. Returns the ID.
    pub fn object_id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        self.raw("_object_ID", id);
        id
    }

    /// Whether the text is still within the limit of a document.
    pub fn fits(&self) -> bool {
        self.out.len() <= MAX_BYTES
    }

    pub fn null(&mut self, key: &str) {
        self.raw(key, "{\"_reference_ID\":0}");
    }

    fn xyz(&mut self, v: Vec3) -> Option<()> {
        self.version(class::VECTOR, 0);
        self.number("x", v.x)?;
        self.number("y", v.y)?;
        self.number("z", v.z)
    }

    pub fn vector(&mut self, key: &str, v: Vec3) -> Option<()> {
        self.object(key, |w| w.xyz(v))
    }

    pub fn vectors(&mut self, key: &str, values: &[Vec3]) -> Option<()> {
        self.objects(key, values, |w, &v| w.xyz(v))
    }

    /// ChVector2d.
    pub fn vector2(&mut self, key: &str, [x, y]: [f64; 2]) -> Option<()> {
        self.object(key, |w| {
            w.version(class::VECTOR2, 0);
            w.number("x", x)?;
            w.number("y", y)
        })
    }

    /// ChCoordsys.
    pub fn coordsys(&mut self, key: &str, frame: Frame) -> Option<()> {
        self.object(key, |w| {
            w.version(class::COORDSYS, 0);
            w.vector("pos", frame.position)?;
            w.object("rot", |w| {
                let q = frame.rotation;
                w.version(class::QUATERNION, 0);
                w.number("e0", q.w)?;
                w.number("e1", q.x)?;
                w.number("e2", q.y)?;
                w.number("e3", q.z)
            })
        })
    }

    /// ChFrame.
    pub fn frame(&mut self, key: &str, frame: Frame) -> Option<()> {
        self.object(key, |w| {
            w.version(class::FRAME, 0);
            w.coordsys("m_csys", frame)
        })
    }

    /// A column of a dense matrix.
    pub fn column(&mut self, key: &str, values: &[f64]) -> Option<()> {
        self.object(key, |w| {
            w.version(class::MATRIX, 1);
            w.raw("rows", values.len());
            w.raw("columns", 1);
            w.numbers("data", values)
        })
    }
}

/// One JSON object. Every accessor counts the field it finds, and `done`
/// rejects an object with fields that were not read.
pub(crate) struct Node<'a> {
    object: &'a Object,
    used: Cell<usize>,
}

impl<'a> Node<'a> {
    fn new(object: &'a Object) -> Self {
        Self {
            object,
            used: Cell::new(0),
        }
    }

    fn count<T>(&self, value: Option<T>) -> Option<T> {
        self.used
            .set(self.used.get() + usize::from(value.is_some()));
        value
    }

    pub fn done(&self) -> Option<()> {
        (self.used.get() == self.object.keys().count()).then_some(())
    }

    pub fn has(&self, key: &str) -> bool {
        self.object.contains(key)
    }
    pub fn node(&self, key: &str) -> Option<Node<'a>> {
        self.count(self.object.object(key)).map(Node::new)
    }
    pub fn nodes(&self, key: &str) -> Option<Vec<Node<'a>>> {
        let list = self.count(self.object.objects(key))?;
        Some(list.iter().map(Node::new).collect())
    }
    pub fn number(&self, key: &str) -> Option<f64> {
        self.count(self.object.number(key).filter(|x| x.is_finite()))
    }
    pub fn boolean(&self, key: &str) -> Option<bool> {
        self.count(self.object.boolean(key))
    }
    pub fn id(&self, key: &str) -> Option<u32> {
        self.count(self.object.id(key))
    }
    pub fn signed(&self, key: &str) -> Option<i32> {
        self.count(self.object.signed(key))
    }
    pub fn text(&self, key: &str) -> Option<&'a str> {
        self.count(self.object.string(key))
    }
    pub fn expect(&self, key: &str, text: &str) -> Option<()> {
        (self.text(key)? == text).then_some(())
    }
    pub fn numbers(&self, key: &str) -> Option<Vec<f64>> {
        self.count(self.object.numbers(key).map(<[f64]>::to_vec))
    }
    /// This object as JSON text, which reads every field.
    pub fn whole(&self) -> Option<String> {
        self.used.set(self.object.keys().count());
        self.object.to_archive()
    }
    /// The field as its own JSON text.
    pub fn json(&self, key: &str) -> Option<String> {
        self.count(self.object.object(key))?.to_archive()
    }
}

/// Reads one document, tracking the class versions and shared objects.
#[derive(Default)]
pub(crate) struct Reader {
    seen: BTreeSet<&'static str>,
    ids: BTreeSet<u32>,
    pub materials: BTreeMap<u32, crate::physics::contact_material::ContactMaterial>,
    /// Geometries and collision shapes read so far by `_object_ID`, for the
    /// `_reference_ID` that C++ writes at a second use of one pointer.
    pub geometries: BTreeMap<u32, super::AnyGeometry>,
    pub shapes: BTreeMap<u32, crate::collision::CollisionShape>,
}

impl Reader {
    /// Read `{"any name": {...}}` of at most 2 MiB.
    pub fn document<T>(
        text: &str,
        fields: impl FnOnce(&mut Self, &Node) -> Option<T>,
    ) -> Option<T> {
        Self::named_document(text, None, fields)
    }

    /// `document` that requires `name`, if given.
    pub fn named_document<T>(
        text: &str,
        name: Option<&str>,
        fields: impl FnOnce(&mut Self, &Node) -> Option<T>,
    ) -> Option<T> {
        if text.len() > MAX_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let mut keys = root.keys();
        let key = keys.next()?;
        if keys.next().is_some() || name.is_some_and(|name| name != key) {
            return None;
        }
        let node = Node::new(root.object(key)?);
        let value = fields(&mut Self::default(), &node)?;
        node.done()?;
        Some(value)
    }

    /// Read a nested object completely.
    pub fn object<T>(
        &mut self,
        node: &Node,
        key: &str,
        fields: impl FnOnce(&mut Self, &Node) -> Option<T>,
    ) -> Option<T> {
        let inner = node.node(key)?;
        let value = fields(self, &inner)?;
        inner.done()?;
        Some(value)
    }

    pub fn objects<T>(
        &mut self,
        node: &Node,
        key: &str,
        mut fields: impl FnMut(&mut Self, &Node) -> Option<T>,
    ) -> Option<Vec<T>> {
        node.nodes(key)?
            .iter()
            .map(|inner| {
                let value = fields(self, inner)?;
                inner.done()?;
                Some(value)
            })
            .collect()
    }

    pub fn version(&mut self, node: &Node, class: &'static str, version: u32) -> Option<()> {
        let key = format!("_version_{class}");
        if self.seen.insert(class) {
            (node.id(&key)? == version).then_some(())
        } else {
            (!node.has(&key)).then_some(())
        }
    }

    /// The new, unique `_object_ID` of an object kept by pointer.
    pub fn identity(&mut self, node: &Node) -> Option<u32> {
        let id = node.id("_object_ID")?;
        (id != 0 && self.ids.insert(id)).then_some(id)
    }

    /// Whether a pointer field is null.
    pub fn is_null(node: &Node, key: &str) -> Option<bool> {
        Some(node.object.object(key)?.id("_reference_ID") == Some(0))
    }

    /// Consume a null pointer field.
    pub fn null(&mut self, node: &Node, key: &str) -> Option<()> {
        self.object(node, key, |_, n| {
            (n.id("_reference_ID")? == 0).then_some(())
        })
    }

    fn xyz(&mut self, n: &Node) -> Option<Vec3> {
        self.version(n, class::VECTOR, 0)?;
        Some(Vec3::new(n.number("x")?, n.number("y")?, n.number("z")?))
    }

    pub fn vector(&mut self, node: &Node, key: &str) -> Option<Vec3> {
        self.object(node, key, Self::xyz)
    }

    pub fn vectors(&mut self, node: &Node, key: &str) -> Option<Vec<Vec3>> {
        self.objects(node, key, Self::xyz)
    }

    pub fn vector2(&mut self, node: &Node, key: &str) -> Option<[f64; 2]> {
        self.object(node, key, |r, n| {
            r.version(n, class::VECTOR2, 0)?;
            Some([n.number("x")?, n.number("y")?])
        })
    }

    /// A ChCoordsys. A zero quaternion (CSYSNULL) is not a rotation; it is
    /// read as the identity. [Reader::arc_origin] keeps it.
    pub fn coordsys(&mut self, node: &Node, key: &str) -> Option<Frame> {
        self.coordsys_with(node, key, false)
    }

    /// The origin of a ChLineArc, whose default is CSYSNULL: a zero
    /// quaternion is kept, as [crate::line_path::Piece::Arc] evaluates it.
    pub fn arc_origin(&mut self, node: &Node, key: &str) -> Option<Frame> {
        self.coordsys_with(node, key, true)
    }

    fn coordsys_with(&mut self, node: &Node, key: &str, keep_null: bool) -> Option<Frame> {
        let (position, rotation) = self.coordsys_rate(node, key)?;
        let norm = rotation.norm();
        if norm == 0. {
            return Some(Frame {
                position,
                rotation: if keep_null { rotation } else { Quat::IDENTITY },
            });
        }
        // Unit up to the digits that the C++ writer keeps.
        ((norm - 1.).abs() < 1e-9).then_some(Frame { position, rotation })
    }

    /// A ChCoordsys that holds the derivative of a position and of a quaternion, which has any length.
    pub fn coordsys_rate(&mut self, node: &Node, key: &str) -> Option<(Vec3, Quat)> {
        self.object(node, key, |r, n| {
            r.version(n, class::COORDSYS, 0)?;
            let position = r.vector(n, "pos")?;
            let rotation = r.object(n, "rot", |r, n| {
                r.version(n, class::QUATERNION, 0)?;
                Some(Quat::new(
                    n.number("e0")?,
                    n.number("e1")?,
                    n.number("e2")?,
                    n.number("e3")?,
                ))
            })?;
            Some((position, rotation))
        })
    }

    pub fn frame(&mut self, node: &Node, key: &str) -> Option<Frame> {
        self.object(node, key, |r, n| {
            r.version(n, class::FRAME, 0)?;
            r.coordsys(n, "m_csys")
        })
    }

    pub fn column(&mut self, node: &Node, key: &str) -> Option<Vec<f64>> {
        self.object(node, key, |r, n| {
            r.version(n, class::MATRIX, 1)?;
            let data = n.numbers("data")?;
            (n.id("rows")? as usize == data.len() && n.id("columns")? == 1).then_some(data)
        })
    }
}
