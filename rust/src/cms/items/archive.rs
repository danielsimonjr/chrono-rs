//! Archive of the item lists (`ChCmsAssembly::ArchiveOut` and `ArchiveIn` of an assembly that is not
//! reduced) in the shared checkpoint envelope of [crate::archive] (kind `CMSI`): the next
//! identifier, then the boundary and the internal lists of bodies, links, meshes and other items,
//! each item with its identifier, its state flag, its nodes, blocks and rows. Chrono archives the
//! internal lists as objects and does not hold the nodes and elements of its FEA meshes
//! (ChCmsAssembly.cpp:3176 refuses such an archive); the archive here holds them.
use super::{
    slot, CmsBlock, CmsItem, CmsItems, CmsNode, CmsRow, ItemError, ItemKind, NodeRef, MAX_BLOCKS,
    MAX_BLOCK_ENTRIES, MAX_NODES, MAX_ROWS,
};
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
};

const KIND: [u8; 4] = *b"CMSI";
const KINDS: [ItemKind; 4] = [
    ItemKind::Body,
    ItemKind::Link,
    ItemKind::Mesh,
    ItemKind::Other,
];

fn write_ref(w: &mut Writer, r: &NodeRef) -> Option<()> {
    w.usize(r.item as usize)?;
    w.usize(r.node)
}

fn read_ref(r: &mut Reader) -> Option<NodeRef> {
    Some(NodeRef {
        item: u32::try_from(r.usize()?).ok()?,
        node: r.usize()?,
    })
}

fn write_node(w: &mut Writer, n: &CmsNode) -> Option<()> {
    w.vec3(n.position)?;
    w.quat(n.rotation)?;
    w.vec3(n.velocity)?;
    w.vec3(n.angular_velocity)?;
    w.f64(n.mass)?;
    n.inertia.iter().flatten().try_for_each(|&v| w.f64(v))?;
    w.bool(n.fixed)
}

fn read_node(r: &mut Reader) -> Option<CmsNode> {
    let (position, rotation) = (r.vec3()?, r.quat()?);
    let (velocity, angular_velocity): (Vec3, Vec3) = (r.vec3()?, r.vec3()?);
    let mass = r.f64()?;
    let mut inertia = [[0.; 3]; 3];
    for v in inertia.iter_mut().flatten() {
        *v = r.f64()?;
    }
    Some(CmsNode {
        position,
        rotation,
        velocity,
        angular_velocity,
        mass,
        inertia,
        fixed: r.bool()?,
    })
}

fn read_values(r: &mut Reader, n: usize) -> Option<Vec<f64>> {
    (0..n).map(|_| r.f64()).collect()
}

impl CmsItems {
    /// Archive the item lists (`ArchiveOut`). Fails only on a non-finite value, which a valid item
    /// does not hold.
    pub fn archive_out(&self) -> Result<Vec<u8>, ItemError> {
        self.write().ok_or(ItemError::InvalidItem)
    }

    fn write(&self) -> Option<Vec<u8>> {
        let mut w = Writer::new(KIND);
        w.usize(self.next as usize)?;
        for lists in [&self.boundary, &self.internal] {
            for list in lists {
                w.usize(list.len())?;
                for (id, item) in list {
                    w.usize(*id as usize)?;
                    w.bool(item.active)?;
                    w.usize(item.nodes.len())?;
                    item.nodes.iter().try_for_each(|n| write_node(&mut w, n))?;
                    w.usize(item.blocks.len())?;
                    for b in &item.blocks {
                        w.usize(b.nodes.len())?;
                        b.nodes.iter().try_for_each(|r| write_ref(&mut w, r))?;
                        for m in [&b.stiffness, &b.damping, &b.mass] {
                            m.iter().try_for_each(|&v| w.f64(v))?;
                        }
                    }
                    w.usize(item.rows.len())?;
                    for row in &item.rows {
                        row.nodes.iter().try_for_each(|r| write_ref(&mut w, r))?;
                        row.jacobian.iter().flatten().try_for_each(|&v| w.f64(v))?;
                        w.bool(row.unilateral)?;
                    }
                }
            }
        }
        Some(w.finish())
    }

    /// Replace the item lists by an archive of [Self::archive_out] (`ArchiveIn`). Rejects a damaged,
    /// truncated or foreign archive, an invalid item (as the add functions do), a disabled body or
    /// mesh, repeated identifiers or identifiers from the next one on, and lists beyond the limits
    /// of the container; the lists are unchanged then.
    pub fn archive_in(&mut self, bytes: &[u8]) -> Result<(), ItemError> {
        let items = Self::read(bytes).ok_or(ItemError::InvalidItem)?;
        let [n, b, r, e] = items.totals();
        if n > MAX_NODES || b > MAX_BLOCKS || r > MAX_ROWS || e > MAX_BLOCK_ENTRIES {
            return Err(ItemError::TooLarge);
        }
        *self = items;
        Ok(())
    }

    fn read(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, KIND)?;
        let mut items = Self {
            next: u32::try_from(r.usize()?).ok()?,
            ..Self::default()
        };
        let mut seen = std::collections::HashSet::new();
        for internal in [false, true] {
            for kind in KINDS {
                let count = r.count(9)?;
                for _ in 0..count {
                    let id = u32::try_from(r.usize()?).ok()?;
                    if id >= items.next || !seen.insert(id) {
                        return None;
                    }
                    let active = r.bool()?;
                    let nodes = (0..r.count(100)?)
                        .map(|_| read_node(&mut r))
                        .collect::<Option<Vec<_>>>()?;
                    let blocks = (0..r.count(4)?)
                        .map(|_| {
                            let k = r.count(8)?;
                            if k == 0 || k > MAX_NODES {
                                return None;
                            }
                            let refs = (0..k)
                                .map(|_| read_ref(&mut r))
                                .collect::<Option<Vec<_>>>()?;
                            let n = 36 * k * k;
                            Some(CmsBlock {
                                nodes: refs,
                                stiffness: read_values(&mut r, n)?,
                                damping: read_values(&mut r, n)?,
                                mass: read_values(&mut r, n)?,
                            })
                        })
                        .collect::<Option<Vec<_>>>()?;
                    let rows = (0..r.count(113)?)
                        .map(|_| {
                            let nodes = [read_ref(&mut r)?, read_ref(&mut r)?];
                            let mut jacobian = [[0.; 6]; 2];
                            for v in jacobian.iter_mut().flatten() {
                                *v = r.f64()?;
                            }
                            Some(CmsRow {
                                nodes,
                                jacobian,
                                unilateral: r.bool()?,
                            })
                        })
                        .collect::<Option<Vec<_>>>()?;
                    let item = CmsItem {
                        kind,
                        nodes,
                        blocks,
                        rows,
                        active,
                    };
                    let can_disable = matches!(kind, ItemKind::Link | ItemKind::Other);
                    if !item.valid() || (!active && !can_disable) {
                        return None;
                    }
                    let lists = if internal {
                        &mut items.internal
                    } else {
                        &mut items.boundary
                    };
                    lists[slot(kind)].push((id, item));
                }
            }
        }
        r.done().then_some(items)
    }
}
