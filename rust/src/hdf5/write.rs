//! HDF5 writer for the layout that libhdf5 1.10 writes by default and that
//! `ChOutputHDF5` produces: superblock version 0 with 8-byte offsets, version 1
//! object headers, groups as symbol tables (local heap, version 1 B-tree with
//! K = 16 and symbol nodes with K = 4), contiguous datasets, and attributes.
//!
//! Element types: `f64` (`H5T_IEEE_F64LE`), records of one `i32` and several `f64`
//! laid out as the C structs of `ChOutputHDF5.cpp` (`H5T_COMPOUND`), and
//! variable-length ASCII strings in a global heap. The output is deterministic, so
//! equal inputs give equal bytes. libhdf5, h5py and [super::read] read it.
use super::{Error, Result};

const UNDEF: u64 = u64::MAX;
/// Symbol node capacity `2 * leaf K` and B-tree node capacity `2 * internal K`.
const LEAF: usize = 8;
const FANOUT: usize = 32;

/// Element type of a written dataset.
#[derive(Clone, Debug, PartialEq)]
enum Kind {
    F64,
    /// Member names: an `i32` at offset 0, then `f64` at 8, 16, ...
    Record(Vec<String>),
}

#[derive(Clone, Debug, PartialEq)]
enum AttrValue {
    F64(f64),
    Str(String),
}

#[derive(Clone, Debug, Default, PartialEq)]
struct GroupNode {
    children: Vec<(String, Node)>,
    attributes: Vec<(String, AttrValue)>,
}

#[derive(Clone, Debug, PartialEq)]
struct DatasetNode {
    kind: Kind,
    /// Empty for a scalar.
    shape: Vec<u64>,
    bytes: Vec<u8>,
    attributes: Vec<(String, AttrValue)>,
}

#[derive(Clone, Debug, PartialEq)]
enum Node {
    Group(GroupNode),
    Dataset(DatasetNode),
}

/// An HDF5 file being built in memory. Paths are `/`-separated; parents must exist.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Writer {
    root: GroupNode,
}

/// A link name that the writer accepts: 1 to 4096 bytes, not `.`, without `/` or NUL.
pub(crate) fn check_name(name: &str) -> Result<()> {
    if name.is_empty() || name == "." || name.contains(['/', '\0']) || name.len() > 4096 {
        return Err(Error::Format("link name"));
    }
    Ok(())
}

fn split(path: &str) -> Result<(Vec<&str>, &str)> {
    let mut parts: Vec<&str> = path.split('/').filter(|p| !p.is_empty()).collect();
    let last = parts.pop().ok_or(Error::Format("empty path"))?;
    check_name(last)?;
    Ok((parts, last))
}

impl Writer {
    pub fn new() -> Self {
        Self::default()
    }

    fn group_mut(&mut self, parts: &[&str]) -> Result<&mut GroupNode> {
        let mut g = &mut self.root;
        for part in parts {
            let child = g
                .children
                .iter_mut()
                .find(|(n, _)| n == part)
                .ok_or_else(|| Error::NotFound((*part).to_owned()))?;
            match &mut child.1 {
                Node::Group(next) => g = next,
                Node::Dataset(_) => return Err(Error::Type("path component is not a group")),
            }
        }
        Ok(g)
    }

    fn node_mut(&mut self, path: &str) -> Result<&mut Vec<(String, AttrValue)>> {
        let parts: Vec<&str> = path.split('/').filter(|p| !p.is_empty()).collect();
        let Some((last, parents)) = parts.split_last() else {
            return Ok(&mut self.root.attributes);
        };
        let g = self.group_mut(parents)?;
        let child = g
            .children
            .iter_mut()
            .find(|(n, _)| n == last)
            .ok_or_else(|| Error::NotFound(path.to_owned()))?;
        Ok(match &mut child.1 {
            Node::Group(n) => &mut n.attributes,
            Node::Dataset(d) => &mut d.attributes,
        })
    }

    fn insert(&mut self, path: &str, node: Node) -> Result<()> {
        let (parents, name) = split(path)?;
        let g = self.group_mut(&parents)?;
        if g.children.iter().any(|(n, _)| n == name) {
            return Err(Error::Format("link name already exists"));
        }
        if g.children.len() >= 1 << 20 {
            return Err(Error::Limit("group links"));
        }
        g.children.push((name.to_owned(), node));
        Ok(())
    }

    /// Whether a group or dataset exists at a path.
    pub fn exists(&self, path: &str) -> bool {
        let mut g = &self.root;
        let parts: Vec<&str> = path.split('/').filter(|p| !p.is_empty()).collect();
        for (i, part) in parts.iter().enumerate() {
            match g.children.iter().find(|(n, _)| n == part).map(|c| &c.1) {
                Some(Node::Group(next)) => g = next,
                Some(Node::Dataset(_)) => return i + 1 == parts.len(),
                None => return false,
            }
        }
        true
    }

    /// `createGroup`: a new, empty group.
    pub fn create_group(&mut self, path: &str) -> Result<()> {
        self.insert(path, Node::Group(GroupNode::default()))
    }

    /// A dataset of doubles with the given dimensions (empty for a scalar).
    pub fn create_f64(&mut self, path: &str, shape: &[u64], values: &[f64]) -> Result<()> {
        let n = shape
            .iter()
            .try_fold(1u64, |a, &d| a.checked_mul(d))
            .ok_or(Error::Limit("size"))?;
        if n != values.len() as u64 {
            return Err(Error::Format("dataset size"));
        }
        let bytes = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        self.insert(
            path,
            Node::Dataset(DatasetNode {
                kind: Kind::F64,
                shape: shape.to_vec(),
                bytes,
                attributes: Vec::new(),
            }),
        )
    }

    /// A one-dimensional dataset of records `{ int id; double fields[n]; }`. `names`
    /// holds the member names, the integer first. Every row has `names.len() - 1`
    /// values.
    pub fn create_records(
        &mut self,
        path: &str,
        names: &[&str],
        rows: &[(i32, Vec<f64>)],
    ) -> Result<()> {
        if names.len() < 2 || names.iter().any(|n| n.is_empty() || n.contains('\0')) {
            return Err(Error::Format("record member names"));
        }
        let fields = names.len() - 1;
        let mut bytes = Vec::with_capacity(rows.len() * 8 * names.len());
        for (id, values) in rows {
            if values.len() != fields {
                return Err(Error::Format("record size"));
            }
            bytes.extend(id.to_le_bytes());
            bytes.extend([0; 4]);
            bytes.extend(values.iter().flat_map(|v| v.to_le_bytes()));
        }
        let kind = Kind::Record(names.iter().map(|n| (*n).to_owned()).collect());
        self.insert(
            path,
            Node::Dataset(DatasetNode {
                kind,
                shape: vec![rows.len() as u64],
                bytes,
                attributes: Vec::new(),
            }),
        )
    }

    fn attribute(&mut self, path: &str, name: &str, value: AttrValue) -> Result<()> {
        if name.is_empty() || name.contains('\0') {
            return Err(Error::Format("attribute name"));
        }
        let list = self.node_mut(path)?;
        if list.iter().any(|(n, _)| n == name) {
            return Err(Error::Format("attribute already exists"));
        }
        list.push((name.to_owned(), value));
        Ok(())
    }

    /// A scalar `double` attribute of a group or dataset.
    pub fn attribute_f64(&mut self, path: &str, name: &str, value: f64) -> Result<()> {
        self.attribute(path, name, AttrValue::F64(value))
    }

    /// A scalar variable-length string attribute (`H5T_C_S1`, `H5T_VARIABLE`).
    pub fn attribute_str(&mut self, path: &str, name: &str, value: &str) -> Result<()> {
        if value.len() > u32::MAX as usize {
            return Err(Error::Limit("string length"));
        }
        self.attribute(path, name, AttrValue::Str(value.to_owned()))
    }

    /// Serialize the file.
    pub fn finish(&self) -> Vec<u8> {
        let mut e = Emitter {
            out: vec![0; 96],
            strings: Vec::new(),
            heaps: Vec::new(),
        };
        collect_strings(&self.root, &mut e.strings);
        e.emit_global_heaps();
        let (header, tree, heap) = e.group_at(&self.root, 0);
        let eof = e.out.len() as u64;
        let mut sb = Vec::with_capacity(96);
        sb.extend([0x89, b'H', b'D', b'F', b'\r', b'\n', 0x1a, b'\n']);
        sb.extend([0, 0, 0, 0, 0, 8, 8, 0]);
        sb.extend(4u16.to_le_bytes());
        sb.extend(16u16.to_le_bytes());
        sb.extend(0u32.to_le_bytes());
        for v in [0, UNDEF, eof, UNDEF] {
            sb.extend(v.to_le_bytes());
        }
        sb.extend(entry(0, header, Some((tree, heap))));
        e.out[..96].copy_from_slice(&sb);
        e.out
    }
}

fn collect_strings(g: &GroupNode, out: &mut Vec<String>) {
    let attrs = |list: &[(String, AttrValue)], out: &mut Vec<String>| {
        for (_, v) in list {
            if let AttrValue::Str(s) = v {
                out.push(s.clone());
            }
        }
    };
    attrs(&g.attributes, out);
    for (_, child) in &g.children {
        match child {
            Node::Group(c) => collect_strings(c, out),
            Node::Dataset(d) => attrs(&d.attributes, out),
        }
    }
}

fn pad8(v: &mut Vec<u8>) {
    v.resize(v.len().div_ceil(8) * 8, 0);
}

/// Symbol table entry: name offset, header address, cache type 1 for groups.
fn entry(name: u64, header: u64, group: Option<(u64, u64)>) -> Vec<u8> {
    let mut v = Vec::with_capacity(40);
    v.extend(name.to_le_bytes());
    v.extend(header.to_le_bytes());
    v.extend(u32::from(group.is_some()).to_le_bytes());
    v.extend([0; 4]);
    let (a, b) = group.unwrap_or((0, 0));
    v.extend(a.to_le_bytes());
    v.extend(b.to_le_bytes());
    v
}

fn f64_type() -> Vec<u8> {
    let mut v = vec![0x11, 0x20, 0x3f, 0x00];
    v.extend(8u32.to_le_bytes());
    v.extend([0, 0, 64, 0, 52, 11, 0, 52]);
    v.extend(1023u32.to_le_bytes());
    v
}

fn i32_type() -> Vec<u8> {
    let mut v = vec![0x10, 0x08, 0x00, 0x00];
    v.extend(4u32.to_le_bytes());
    v.extend([0, 0, 32, 0]);
    v
}

fn vlen_string_type() -> Vec<u8> {
    let mut v = vec![0x19, 0x01, 0x00, 0x00];
    v.extend(16u32.to_le_bytes());
    v.extend([0x10, 0, 0, 0, 1, 0, 0, 0, 0, 0, 8, 0]);
    v
}

fn kind_type(kind: &Kind) -> Vec<u8> {
    match kind {
        Kind::F64 => f64_type(),
        Kind::Record(names) => {
            let size = 8 * names.len() as u32;
            let n = names.len() as u16;
            let mut v = vec![0x16, n as u8, (n >> 8) as u8, 0];
            v.extend(size.to_le_bytes());
            for (i, name) in names.iter().enumerate() {
                let start = v.len();
                v.extend(name.as_bytes());
                v.push(0);
                v.resize(start + (v.len() - start).div_ceil(8) * 8, 0);
                v.extend(if i == 0 { 0u32 } else { 8 * i as u32 }.to_le_bytes());
                v.extend([0; 28]);
                v.extend(if i == 0 { i32_type() } else { f64_type() });
            }
            v
        }
    }
}

fn dataspace(shape: &[u64]) -> Vec<u8> {
    let mut v = vec![1, shape.len() as u8, 0, 0, 0, 0, 0, 0];
    for d in shape {
        v.extend(d.to_le_bytes());
    }
    v
}

struct Emitter {
    out: Vec<u8>,
    strings: Vec<String>,
    /// Global heap address and object index of each string, in collection order.
    heaps: Vec<(u64, u32)>,
}

impl Emitter {
    fn at(&self) -> u64 {
        self.out.len() as u64
    }

    fn emit_global_heaps(&mut self) {
        for chunk in self.strings.clone().chunks(65000) {
            let start = self.at();
            let mut v = b"GCOL".to_vec();
            v.extend([1, 0, 0, 0]);
            v.extend([0; 8]);
            for (i, s) in chunk.iter().enumerate() {
                v.extend((i as u16 + 1).to_le_bytes());
                v.extend([0; 6]);
                v.extend((s.len() as u64).to_le_bytes());
                v.extend(s.as_bytes());
                pad8(&mut v);
                self.heaps.push((start, i as u32 + 1));
            }
            let size = (v.len() + 16).max(4096);
            let free = size - v.len();
            v.extend([0; 8]);
            v.extend((free as u64).to_le_bytes());
            v.resize(size, 0);
            v[8..16].copy_from_slice(&(size as u64).to_le_bytes());
            self.out.extend(v);
        }
    }

    fn attribute_messages(
        &mut self,
        attrs: &[(String, AttrValue)],
        next_string: &mut usize,
    ) -> Vec<(u16, Vec<u8>)> {
        let mut out = Vec::new();
        for (name, value) in attrs {
            let (dt, data) = match value {
                AttrValue::F64(x) => (f64_type(), x.to_le_bytes().to_vec()),
                AttrValue::Str(s) => {
                    let (addr, index) = self.heaps[*next_string];
                    *next_string += 1;
                    let mut d = (s.len() as u32).to_le_bytes().to_vec();
                    d.extend(addr.to_le_bytes());
                    d.extend(index.to_le_bytes());
                    (vlen_string_type(), d)
                }
            };
            let ds = dataspace(&[]);
            let mut m = vec![1, 0];
            m.extend((name.len() as u16 + 1).to_le_bytes());
            m.extend((dt.len() as u16).to_le_bytes());
            m.extend((ds.len() as u16).to_le_bytes());
            for part in [[name.as_bytes(), &[0]].concat(), dt, ds] {
                m.extend(&part);
                pad8(&mut m);
            }
            m.extend(data);
            out.push((0x0c, m));
        }
        out
    }

    fn header(&mut self, messages: &[(u16, Vec<u8>)]) -> u64 {
        let start = self.at();
        let mut body = Vec::new();
        for (kind, data) in messages {
            let mut d = data.clone();
            pad8(&mut d);
            body.extend(kind.to_le_bytes());
            body.extend((d.len() as u16).to_le_bytes());
            body.extend([0; 4]);
            body.extend(d);
        }
        self.out.extend([1, 0]);
        self.out.extend((messages.len() as u16).to_le_bytes());
        self.out.extend(1u32.to_le_bytes());
        self.out.extend((body.len() as u32).to_le_bytes());
        self.out.extend([0; 4]);
        self.out.extend(body);
        start
    }

    fn strings_before(&self, node: &GroupNode) -> usize {
        let mut v = Vec::new();
        collect_strings(node, &mut v);
        v.len()
    }

    /// Emit a group and everything below it; returns the header, B-tree and heap
    /// addresses. Strings are numbered in `collect_strings` order, from `first_string`.
    fn group_at(&mut self, g: &GroupNode, first_string: usize) -> (u64, u64, u64) {
        let own = g
            .attributes
            .iter()
            .filter(|(_, v)| matches!(v, AttrValue::Str(_)))
            .count();
        let mut next = first_string + own;
        let mut entries: Vec<(String, Vec<u8>)> = Vec::new();
        for (name, child) in &g.children {
            let header_and_cache = match child {
                Node::Group(c) => {
                    let (h, t, l) = self.group_at(c, next);
                    next += self.strings_before(c);
                    (h, Some((t, l)))
                }
                Node::Dataset(d) => {
                    let mut s = next;
                    let h = self.dataset(d, &mut s);
                    next = s;
                    (h, None)
                }
            };
            entries.push((
                name.clone(),
                entry(0, header_and_cache.0, header_and_cache.1),
            ));
        }
        entries.sort_by(|a, b| a.0.as_bytes().cmp(b.0.as_bytes()));
        // Local heap: the empty name at offset 0, then the sorted names.
        let mut data = vec![0u8; 8];
        let mut offsets = Vec::new();
        for (name, _) in &entries {
            offsets.push(data.len() as u64);
            data.extend(name.as_bytes());
            data.push(0);
            pad8(&mut data);
        }
        let heap = self.at();
        self.out.extend(b"HEAP");
        self.out.extend([0; 4]);
        self.out.extend((data.len() as u64).to_le_bytes());
        self.out.extend(1u64.to_le_bytes());
        self.out.extend((heap + 32).to_le_bytes());
        self.out.extend(data);
        // Symbol nodes of up to 8 entries; keys are the last name of each child.
        let mut level: Vec<(u64, u64)> = Vec::new();
        for (k, chunk) in entries.chunks(LEAF).enumerate() {
            let at = self.at();
            self.out.extend(b"SNOD");
            self.out.extend([1, 0]);
            self.out.extend((chunk.len() as u16).to_le_bytes());
            for (i, (_, e)) in chunk.iter().enumerate() {
                let mut e = e.clone();
                e[..8].copy_from_slice(&offsets[k * LEAF + i].to_le_bytes());
                self.out.extend(e);
            }
            self.out.resize(at as usize + 8 + 40 * LEAF, 0);
            level.push((at, offsets[k * LEAF + chunk.len() - 1]));
        }
        let mut depth = 0u8;
        let tree = loop {
            let mut parents = Vec::new();
            let groups: Vec<&[(u64, u64)]> = if level.is_empty() {
                vec![&[]]
            } else {
                level.chunks(FANOUT).collect()
            };
            let starts: Vec<u64> = (0..groups.len())
                .map(|i| self.at() + (i * (24 + 8 * (2 * FANOUT + 1))) as u64)
                .collect();
            for (i, children) in groups.iter().enumerate() {
                let at = self.at();
                self.out.extend(b"TREE");
                self.out.extend([0, depth]);
                self.out.extend((children.len() as u16).to_le_bytes());
                let left = if i > 0 { starts[i - 1] } else { UNDEF };
                let right = starts.get(i + 1).copied().unwrap_or(UNDEF);
                self.out.extend(left.to_le_bytes());
                self.out.extend(right.to_le_bytes());
                self.out.extend(0u64.to_le_bytes());
                for (child, key) in children.iter() {
                    self.out.extend(child.to_le_bytes());
                    self.out.extend(key.to_le_bytes());
                }
                self.out.resize(at as usize + 24 + 8 * (2 * FANOUT + 1), 0);
                parents.push((at, children.last().map_or(0, |c| c.1)));
            }
            if parents.len() == 1 {
                break parents[0].0;
            }
            level = parents;
            depth += 1;
        };
        let mut messages = vec![(0x11u16, [tree.to_le_bytes(), heap.to_le_bytes()].concat())];
        let mut s = first_string;
        messages.extend(self.attribute_messages(&g.attributes, &mut s));
        (self.header(&messages), tree, heap)
    }

    fn dataset(&mut self, d: &DatasetNode, next_string: &mut usize) -> u64 {
        let address = if d.bytes.is_empty() { UNDEF } else { self.at() };
        self.out.extend(&d.bytes);
        pad8(&mut self.out);
        let mut layout = vec![3, 1];
        layout.extend(address.to_le_bytes());
        layout.extend((d.bytes.len() as u64).to_le_bytes());
        let mut messages = vec![
            (0x01u16, dataspace(&d.shape)),
            (0x03, kind_type(&d.kind)),
            (0x08, layout),
        ];
        messages.extend(self.attribute_messages(&d.attributes, next_string));
        self.header(&messages)
    }
}
