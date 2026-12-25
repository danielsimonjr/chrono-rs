//! ChArchiveOutJSON fields of the geometry classes, with GCC class names.
//! Fields keep the C++ order. A class version appears only at the first use
//! of the class in a document, so one `Writer` or `Reader` serves a whole
//! document.
use crate::{
    json::write_string,
    math::{Frame, Quat, Vec3},
    vehicle_json::Object,
};
use std::{
    any::Any,
    cell::Cell,
    collections::{BTreeMap, BTreeSet},
    fmt::Write as _,
    sync::Arc,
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
    pub const COLOR: &str = "ChColor";
}

// The shortest digits that read back as `x`. Rust writes 1e300 without an exponent.
fn digits(x: f64) -> String {
    if x == 0. || (1e-5..1e16).contains(&x.abs()) {
        x.to_string()
    } else {
        format!("{x:?}")
    }
}

/// Builds one JSON document in field order.
pub(crate) struct Writer {
    out: String,
    seen: BTreeSet<&'static str>,
    next_id: u32,
    // The IDs of the shared objects written so far, by address.
    shared: BTreeMap<usize, u32>,
}

impl Writer {
    /// Write the document `{"root": {...}}` of at most 2 MiB.
    pub fn document(root: &str, fields: impl FnOnce(&mut Self) -> Option<()>) -> Option<String> {
        Self::document_within(MAX_BYTES, root, fields)
    }

    /// `document` of at most `limit` bytes.
    pub fn document_within(
        limit: usize,
        root: &str,
        fields: impl FnOnce(&mut Self) -> Option<()>,
    ) -> Option<String> {
        let mut w = Self {
            out: "{".into(),
            seen: BTreeSet::new(),
            next_id: FIRST_ID,
            shared: BTreeMap::new(),
        };
        w.object(root, fields)?;
        w.out.push('}');
        (w.out.len() <= limit).then_some(w.out)
    }

    fn separate(&mut self) {
        if !self.out.ends_with(['{', '[']) {
            self.out.push(',');
        }
    }

    fn key(&mut self, key: &str) {
        self.separate();
        write_string(key, &mut self.out);
        self.out.push(':');
    }

    /// A field whose JSON text is `value`.
    pub fn raw(&mut self, key: &str, value: impl std::fmt::Display) {
        self.key(key);
        let _ = write!(self.out, "{value}");
    }

    pub fn number(&mut self, key: &str, value: f64) -> Option<()> {
        value.is_finite().then(|| self.raw(key, digits(value)))
    }

    /// Text, with the escapes of JSON. C++ writes it as it is.
    pub fn text(&mut self, key: &str, value: &str) {
        self.key(key);
        write_string(value, &mut self.out);
    }

    /// A `float`, in its own shortest digits.
    pub fn float(&mut self, key: &str, value: f64) -> Option<()> {
        let value = value as f32;
        let plain = value == 0. || (1e-5..1e16).contains(&value.abs());
        value.is_finite().then(|| {
            if plain {
                self.raw(key, value);
            } else {
                self.raw(key, format_args!("{value:?}"));
            }
        })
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
            self.out.push_str(&digits(x));
        }
        self.out.push(']');
        Some(())
    }

    pub fn version(&mut self, class: &'static str, version: u32) {
        if self.seen.insert(class) {
            self.raw(&format!("_version_{class}"), version);
        }
    }

    /// The `_type` and `_object_ID` of an object kept by pointer. Returns the ID. An
    /// unregistered class, with the empty name, has no `_type`.
    pub fn identity(&mut self, class: &str) -> u32 {
        if !class.is_empty() {
            self.text("_type", class);
        }
        self.object_id()
    }

    /// The `_object_ID` of an object whose class C++ does not write. Returns the ID.
    pub fn object_id(&mut self) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        self.raw("_object_ID", id);
        id
    }

    /// A `std::shared_ptr` field: the object with its identity at the first use of the
    /// pointer, a reference to it after that, and null for None.
    pub fn shared<T>(
        &mut self,
        key: &str,
        class: &str,
        object: Option<&Arc<T>>,
        fields: impl FnOnce(&mut Self, &T) -> Option<()>,
    ) -> Option<()> {
        match object {
            None => {
                self.null(key);
                Some(())
            }
            Some(object) => self.object(key, |w| w.pointer(class, object, fields)),
        }
    }

    /// The fields of a [Writer::shared] object, inside its braces.
    pub fn pointer<T>(
        &mut self,
        class: &str,
        object: &Arc<T>,
        fields: impl FnOnce(&mut Self, &T) -> Option<()>,
    ) -> Option<()> {
        let address = Arc::as_ptr(object) as usize;
        if let Some(&id) = self.shared.get(&address) {
            self.text("_type", class);
            self.raw("_reference_ID", id);
            return Some(());
        }
        let id = self.identity(class);
        self.shared.insert(address, id);
        fields(self, object)
    }

    /// Whether the text is still within the limit of a document.
    pub fn fits(&self) -> bool {
        self.out.len() <= MAX_BYTES
    }

    pub fn null(&mut self, key: &str) {
        self.raw(key, "{\"_reference_ID\":0}");
    }

    pub fn xyz(&mut self, v: Vec3) -> Option<()> {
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
        self.object(key, |w| w.xy([x, y]))
    }

    pub fn xy(&mut self, [x, y]: [f64; 2]) -> Option<()> {
        self.version(class::VECTOR2, 0);
        self.number("x", x)?;
        self.number("y", y)
    }

    /// A ChColor, whose channels are floats.
    pub fn color(&mut self, key: &str, rgb: [f32; 3]) -> Option<()> {
        self.object(key, |w| w.rgb(rgb))
    }

    pub fn rgb(&mut self, rgb: [f32; 3]) -> Option<()> {
        self.version(class::COLOR, 0);
        for (key, x) in ["R", "G", "B"].into_iter().zip(rgb) {
            self.float(key, x.into())?;
        }
        Some(())
    }

    pub fn quaternion(&mut self, q: [f64; 4]) -> Option<()> {
        self.version(class::QUATERNION, 0);
        for (key, x) in ["e0", "e1", "e2", "e3"].into_iter().zip(q) {
            self.number(key, x)?;
        }
        Some(())
    }

    /// ChCoordsys.
    pub fn coordsys(&mut self, key: &str, frame: Frame) -> Option<()> {
        self.object(key, |w| {
            w.version(class::COORDSYS, 0);
            w.vector("pos", frame.position)?;
            w.object("rot", |w| {
                let q = frame.rotation;
                w.quaternion([q.w, q.x, q.y, q.z])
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
        self.matrix(key, [values.len(), 1], |w| w.numbers("data", values))
    }

    /// A dense matrix of `[rows, columns]`, whose field `data` is written by `data`.
    pub fn matrix(
        &mut self,
        key: &str,
        size: [usize; 2],
        data: impl FnOnce(&mut Self) -> Option<()>,
    ) -> Option<()> {
        self.object(key, |w| {
            w.version(class::MATRIX, 1);
            w.raw("rows", size[0]);
            w.raw("columns", size[1]);
            data(w)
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

    /// Takes back the count of one field that is read a second time.
    pub fn unread(&self) {
        self.used.set(self.used.get() - 1);
    }
    pub fn has(&self, key: &str) -> bool {
        self.object.contains(key)
    }
    pub fn node(&self, key: &str) -> Option<Node<'a>> {
        self.count(self.object.object(key)).map(Node::new)
    }
    /// [Node::node] without counting it as read.
    pub fn peek(&self, key: &str) -> Option<Node<'a>> {
        self.object.object(key).map(Node::new)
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
    /// The first of `keys` that the first object of a list has.
    pub fn first_of<'k>(&self, key: &str, keys: &[&'k str]) -> Option<&'k str> {
        let first = self.object.objects(key)?.first()?;
        keys.iter().find(|k| first.contains(k)).copied()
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
    /// The document may leave out the class versions and the `_object_ID` of an object
    /// that is not referenced.
    lenient: bool,
    // The objects read by [Reader::shared], by `_object_ID`.
    shared: BTreeMap<u32, Arc<dyn Any + Send + Sync>>,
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
        Self::default().read_document(MAX_BYTES, text, name, |r, n, _| fields(r, n))
    }

    /// A reader of plain records: class versions and unused object IDs are optional.
    pub fn lenient() -> Self {
        Self {
            lenient: true,
            ..Self::default()
        }
    }

    /// Read `{"name": {...}}` of at most `limit` bytes, with the name.
    pub fn read_document<T>(
        mut self,
        limit: usize,
        text: &str,
        name: Option<&str>,
        fields: impl FnOnce(&mut Self, &Node, &str) -> Option<T>,
    ) -> Option<T> {
        if text.len() > limit {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let mut keys = root.keys();
        let key = keys.next()?;
        if keys.next().is_some() || name.is_some_and(|name| name != key) {
            return None;
        }
        let node = Node::new(root.object(key)?);
        let value = fields(&mut self, &node, key)?;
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
        if self.lenient && !node.has(&key) {
            return Some(());
        }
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

    /// Whether the document has one object, with the ID that C++ gives it.
    pub fn single_object(&self) -> bool {
        self.ids.len() == 1 && self.ids.contains(&FIRST_ID)
    }

    /// A `std::shared_ptr` field: the object that `fields` reads, or the one read before
    /// under the ID of a reference. Some(None) for the null pointer.
    pub fn shared<T: Any + Send + Sync>(
        &mut self,
        node: &Node,
        key: &str,
        fields: impl FnOnce(&mut Self, &Node) -> Option<T>,
    ) -> Option<Option<Arc<T>>> {
        self.object(node, key, |r, n| r.pointer(n, fields))
    }

    /// [Reader::shared] of the object itself.
    pub fn pointer<T: Any + Send + Sync>(
        &mut self,
        n: &Node,
        fields: impl FnOnce(&mut Self, &Node) -> Option<T>,
    ) -> Option<Option<Arc<T>>> {
        if n.has("_reference_ID") {
            if n.has("_type") {
                n.text("_type")?;
            }
            let id = n.id("_reference_ID")?;
            if id == 0 {
                return Some(None);
            }
            let object = self.shared.get(&id)?.clone();
            return object.downcast().ok().map(Some);
        }
        let id = self.optional_identity(n)?;
        let object = Arc::new(fields(self, n)?);
        if let Some(id) = id {
            self.shared.insert(id, object.clone());
        }
        Some(Some(object))
    }

    /// [Reader::identity], or Some(None) for a plain record without one.
    pub fn optional_identity(&mut self, node: &Node) -> Option<Option<u32>> {
        if self.lenient && !node.has("_object_ID") {
            Some(None)
        } else {
            self.identity(node).map(Some)
        }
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
        self.object(node, key, Self::xy)
    }

    pub fn xy(&mut self, n: &Node) -> Option<[f64; 2]> {
        self.version(n, class::VECTOR2, 0)?;
        Some([n.number("x")?, n.number("y")?])
    }

    /// The channels of a ChColor, each in `[0, 1]`.
    pub fn color(&mut self, node: &Node, key: &str) -> Option<[f32; 3]> {
        self.object(node, key, Self::rgb)
    }

    pub fn rgb(&mut self, n: &Node) -> Option<[f32; 3]> {
        self.version(n, class::COLOR, 0)?;
        let rgb = [n.number("R")?, n.number("G")?, n.number("B")?];
        rgb.iter()
            .all(|x| (0.0..=1.).contains(x))
            .then(|| rgb.map(|x| x as f32))
    }

    pub fn quaternion(&mut self, n: &Node) -> Option<[f64; 4]> {
        self.version(n, class::QUATERNION, 0)?;
        Some([
            n.number("e0")?,
            n.number("e1")?,
            n.number("e2")?,
            n.number("e3")?,
        ])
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
                let [w, x, y, z] = r.quaternion(n)?;
                Some(Quat::new(w, x, y, z))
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
        let ([_, columns], data) = self.matrix(node, key, |_, n| n.numbers("data"))?;
        (columns == 1).then_some(data)
    }

    /// The `[rows, columns]` of a dense matrix and its field `data`, read by `data`.
    pub fn matrix<T>(
        &mut self,
        node: &Node,
        key: &str,
        data: impl FnOnce(&mut Self, &Node) -> Option<Vec<T>>,
    ) -> Option<([usize; 2], Vec<T>)> {
        self.object(node, key, |r, n| {
            r.version(n, class::MATRIX, 1)?;
            let size = [n.id("rows")? as usize, n.id("columns")? as usize];
            let data = data(r, n)?;
            (size[0].checked_mul(size[1])? == data.len()).then_some((size, data))
        })
    }
}
