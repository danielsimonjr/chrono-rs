//! Item lists of `ChCmsAssembly`: the boundary items of its `ChAssembly` base and the internal
//! items that the reduction replaces, with the counts of `ChCmsAssembly::Setup` and the full matrices
//! of `GetSubassemblyMatrices`.
//!
//! An item describes itself by what it gives the system descriptor, as a `ChPhysicsItem` does:
//! nodes of 6 velocity and 7 position coordinates with their own mass (a `ChBody` or the
//! `ChNodeFEAxyzrot` nodes of a `ChMesh`, `ChVariablesBodyOwnMass`), blocks of stiffness, damping
//! and mass on nodes of any item (the elements of a mesh, the Jacobians of a load,
//! `ChKRMBlock`), and constraint rows on two nodes (a link, `ChConstraintTwoBodies`). The physics
//! of the elements, links and loads belongs to their own modules; the container assembles them in
//! the order of Chrono's descriptor. SI units.
pub(super) mod archive;

use super::{matrix::Mat, reduction::FullModel};
use crate::{
    cxx_text::scientific_point,
    math::{Quat, Vec3},
};

/// Identifier of an item of a [CmsItems] container, unique in the container: the identity of the
/// `shared_ptr` of Chrono.
pub type ItemId = u32;

/// Largest number of nodes, blocks and constraint rows of one container. The dense full matrices
/// of 120 nodes (720 coordinates) take 4 MiB each.
pub const MAX_NODES: usize = 120;
pub const MAX_BLOCKS: usize = 1000;
pub const MAX_ROWS: usize = 720;
/// Largest number of stiffness, damping and mass entries of all blocks of one container (16 MiB).
pub const MAX_BLOCK_ENTRIES: usize = 1 << 21;

/// Node of 6 velocity coordinates (translation in the absolute frame, rotation in the node frame)
/// and 7 position coordinates, with its own mass: the state and the `ChVariablesBodyOwnMass` of a
/// `ChBody` or a `ChNodeFEAxyzrot`. A fixed node has no coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CmsNode {
    pub position: Vec3,
    pub rotation: Quat,
    /// Velocity in the absolute frame (m/s) and angular velocity in the node frame (rad/s).
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    /// Mass (kg) and inertia tensor about the node in the node frame (kg m²).
    pub mass: f64,
    pub inertia: [[f64; 3]; 3],
    pub fixed: bool,
}

impl CmsNode {
    /// A node at rest with the given mass and inertia.
    pub fn new(position: Vec3, rotation: Quat, mass: f64, inertia: [[f64; 3]; 3]) -> Self {
        Self {
            position,
            rotation,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            mass,
            inertia,
            fixed: false,
        }
    }

    fn valid(&self) -> bool {
        let finite = |v: Vec3| v.is_finite();
        finite(self.position)
            && self.rotation.is_finite()
            && (self.rotation.norm() - 1.).abs() <= 1e-9
            && finite(self.velocity)
            && finite(self.angular_velocity)
            && self.mass.is_finite()
            && self.mass >= 0.
            && self.inertia.iter().flatten().all(|v| v.is_finite())
    }

    // The 6 x 6 mass of ChVariablesBodyOwnMass: m I for the translation, the inertia for the rotation.
    fn mass_matrix(&self) -> Vec<f64> {
        let mut m = vec![0.; 36];
        for i in 0..3 {
            m[i * 6 + i] = self.mass;
            for j in 0..3 {
                m[(i + 3) * 6 + j + 3] = self.inertia[i][j];
            }
        }
        m
    }
}

/// Mass, centre of mass (m) and its frame with principal axes, and the inertia tensor about the
/// centre of mass in the absolute frame (kg m²), of [CmsItems::mass_center_frame].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassCenterFrame {
    pub mass: f64,
    pub position: Vec3,
    pub rotation: Quat,
    pub inertia: [[f64; 3]; 3],
}

/// A node of an item: the item and the index of the node in it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NodeRef {
    pub item: ItemId,
    pub node: usize,
}

/// Stiffness, damping and mass (`ChKRMBlock`) on the nodes of an element or a load: row-major,
/// size 6 (nodes), with the coordinates of each node in the order of `nodes`.
#[derive(Clone, Debug, PartialEq)]
pub struct CmsBlock {
    pub nodes: Vec<NodeRef>,
    pub stiffness: Vec<f64>,
    pub damping: Vec<f64>,
    pub mass: Vec<f64>,
}

/// A scalar constraint between two nodes (`ChConstraintTwoBodies`): the Jacobian on the 6
/// coordinates of each node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CmsRow {
    pub nodes: [NodeRef; 2],
    pub jacobian: [[f64; 6]; 2],
    pub unilateral: bool,
}

/// The list an item belongs to, as `ChCmsAssembly::AddInternal` sorts it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ItemKind {
    /// `ChBody`: one node.
    Body,
    /// `ChLinkBase`: constraint rows.
    Link,
    /// `fea::ChMesh`: nodes and element blocks.
    Mesh,
    /// Any other `ChPhysicsItem`, for example a `ChLoadContainer`: blocks only.
    Other,
}

/// One item of the assembly.
#[derive(Clone, Debug, PartialEq)]
pub struct CmsItem {
    kind: ItemKind,
    nodes: Vec<CmsNode>,
    blocks: Vec<CmsBlock>,
    rows: Vec<CmsRow>,
    active: bool,
}

impl CmsItem {
    /// A rigid body (`ChBody`); a fixed node gives a fixed body.
    pub fn body(node: CmsNode) -> Self {
        Self {
            kind: ItemKind::Body,
            nodes: vec![node],
            blocks: Vec::new(),
            rows: Vec::new(),
            active: true,
        }
    }

    /// A mesh of `ChNodeFEAxyzrot` nodes and the blocks of its elements.
    pub fn mesh(nodes: Vec<CmsNode>, elements: Vec<CmsBlock>) -> Self {
        Self {
            kind: ItemKind::Mesh,
            nodes,
            blocks: elements,
            rows: Vec::new(),
            active: true,
        }
    }

    /// A link with its constraint rows.
    pub fn link(rows: Vec<CmsRow>) -> Self {
        Self {
            kind: ItemKind::Link,
            nodes: Vec::new(),
            blocks: Vec::new(),
            rows,
            active: true,
        }
    }

    /// Another item with blocks only, for example the Jacobians of the loads of a `ChLoadContainer`.
    pub fn other(blocks: Vec<CmsBlock>) -> Self {
        Self {
            kind: ItemKind::Other,
            nodes: Vec::new(),
            blocks,
            rows: Vec::new(),
            active: true,
        }
    }

    pub fn kind(&self) -> ItemKind {
        self.kind
    }

    pub fn nodes(&self) -> &[CmsNode] {
        &self.nodes
    }

    pub fn blocks(&self) -> &[CmsBlock] {
        &self.blocks
    }

    pub fn rows(&self) -> &[CmsRow] {
        &self.rows
    }

    /// False for a disabled link or item (`SetDisabled(true)`); a fixed body is inactive too.
    pub fn is_active(&self) -> bool {
        match self.kind {
            ItemKind::Body => !self.nodes[0].fixed,
            _ => self.active,
        }
    }

    /// Disable or enable a link or another item (`ChLinkBase::SetDisabled`). Bodies and meshes have
    /// no such switch: fix their nodes instead. Returns false and changes nothing for them.
    pub fn set_disabled(&mut self, disabled: bool) -> bool {
        if matches!(self.kind, ItemKind::Link | ItemKind::Other) {
            self.active = !disabled;
            true
        } else {
            false
        }
    }

    // Nodes, blocks, rows and block entries.
    fn sizes(&self) -> [usize; 4] {
        let entries = self.blocks.iter().map(|b| 3 * b.mass.len()).sum();
        [
            self.nodes.len(),
            self.blocks.len(),
            self.rows.len(),
            entries,
        ]
    }

    fn valid(&self) -> bool {
        let block_ok = |b: &CmsBlock| {
            let n = 6 * b.nodes.len();
            !b.nodes.is_empty()
                && [&b.stiffness, &b.damping, &b.mass]
                    .iter()
                    .all(|m| m.len() == n * n && m.iter().all(|v| v.is_finite()))
        };
        let shape = match self.kind {
            ItemKind::Body => {
                self.nodes.len() == 1 && self.blocks.is_empty() && self.rows.is_empty()
            }
            ItemKind::Mesh => self.rows.is_empty(),
            ItemKind::Link => self.nodes.is_empty() && self.blocks.is_empty(),
            ItemKind::Other => self.nodes.is_empty() && self.rows.is_empty(),
        };
        shape
            && self.nodes.iter().all(CmsNode::valid)
            && self.blocks.iter().all(block_ok)
            && self
                .rows
                .iter()
                .all(|r| r.jacobian.iter().flatten().all(|v| v.is_finite()))
    }
}

/// Counts of `ChCmsAssembly::Setup` for one part of the assembly (internal, boundary or all).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ItemCounts {
    /// Active bodies (neither fixed nor sleeping).
    pub bodies: usize,
    /// Active links.
    pub links: usize,
    /// Meshes.
    pub meshes: usize,
    /// Active other items.
    pub other_items: usize,
    /// Coordinates at position level (7 per free node) and velocity level (6 per free node).
    pub coords_pos: usize,
    pub coords_vel: usize,
    /// Constraints of the active links, bilateral and unilateral.
    pub constraints: usize,
    pub constraints_bilateral: usize,
    pub constraints_unilateral: usize,
}

/// Sizes of the item lists (`GetBodies`, `GetLinks`, `GetMeshes`, `GetOtherPhysicsItems`):
/// boundary and internal items, active or not.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ListSizes {
    pub bodies: usize,
    pub links: usize,
    pub meshes: usize,
    pub other_items: usize,
}

/// Failure of a list operation; the container stays unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ItemError {
    /// The item is malformed: wrong sizes, non-finite values or a non-unit quaternion.
    InvalidItem,
    /// The item is not in the list (Chrono asserts).
    NotFound,
    /// The item would exceed [MAX_NODES], [MAX_BLOCKS], [MAX_ROWS] or [MAX_BLOCK_ENTRIES].
    TooLarge,
    /// The list operation needs the item of another kind.
    WrongKind,
    /// A block or a row names a node that is not in the assembly.
    UnknownNode,
}

/// The boundary and internal item lists of a `ChCmsAssembly` in its full state. Items keep the
/// order of insertion inside each list.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CmsItems {
    next: ItemId,
    // Indexed by ItemKind as usize.
    boundary: [Vec<(ItemId, CmsItem)>; 4],
    internal: [Vec<(ItemId, CmsItem)>; 4],
}

fn slot(kind: ItemKind) -> usize {
    kind as usize
}

impl CmsItems {
    pub fn new() -> Self {
        Self::default()
    }

    /// The identifier that the next added item gets, to name the nodes of an item before adding it
    /// (an element of a mesh on its own nodes).
    pub fn next_id(&self) -> ItemId {
        self.next
    }

    // Nodes, blocks, rows and block entries of all items.
    fn totals(&self) -> [usize; 4] {
        let mut t = [0; 4];
        for (_, item) in self.boundary.iter().chain(&self.internal).flatten() {
            let s = item.sizes();
            (0..4).for_each(|k| t[k] += s[k]);
        }
        t
    }

    fn insert(
        &mut self,
        internal: bool,
        kind: ItemKind,
        item: CmsItem,
    ) -> Result<ItemId, ItemError> {
        if item.kind != kind {
            return Err(ItemError::WrongKind);
        }
        if !item.valid() {
            return Err(ItemError::InvalidItem);
        }
        let [n, b, r, e] = self.totals();
        let [dn, db, dr, de] = item.sizes();
        if n + dn > MAX_NODES
            || b + db > MAX_BLOCKS
            || r + dr > MAX_ROWS
            || e + de > MAX_BLOCK_ENTRIES
        {
            return Err(ItemError::TooLarge);
        }
        let id = self.next;
        self.next = self.next.checked_add(1).ok_or(ItemError::TooLarge)?;
        let list = if internal {
            &mut self.internal
        } else {
            &mut self.boundary
        };
        list[slot(kind)].push((id, item));
        Ok(id)
    }

    /// Add a boundary body (`ChAssembly::AddBody`).
    pub fn add_body(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(false, ItemKind::Body, item)
    }

    /// Add a boundary link, between boundary items (`ChAssembly::AddLink`).
    pub fn add_link(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(false, ItemKind::Link, item)
    }

    /// Add a boundary mesh (`ChAssembly::AddMesh`).
    pub fn add_mesh(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(false, ItemKind::Mesh, item)
    }

    /// Add a boundary item of another kind (`ChAssembly::AddOtherPhysicsItem`).
    pub fn add_other_item(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(false, ItemKind::Other, item)
    }

    /// `AddInternalBody`.
    pub fn add_internal_body(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(true, ItemKind::Body, item)
    }

    /// `AddInternalLink`: a link between boundary and internal items or between internal items.
    pub fn add_internal_link(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(true, ItemKind::Link, item)
    }

    /// `AddInternalMesh`.
    pub fn add_internal_mesh(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(true, ItemKind::Mesh, item)
    }

    /// `AddInternalOtherPhysicsItem`.
    pub fn add_internal_other_item(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        self.insert(true, ItemKind::Other, item)
    }

    /// `AddInternal`: the internal list of the kind of the item.
    pub fn add_internal(&mut self, item: CmsItem) -> Result<ItemId, ItemError> {
        let kind = item.kind;
        self.insert(true, kind, item)
    }

    fn take(
        &mut self,
        internal: bool,
        kind: Option<ItemKind>,
        id: ItemId,
    ) -> Result<CmsItem, ItemError> {
        let lists = if internal {
            &mut self.internal
        } else {
            &mut self.boundary
        };
        for (k, list) in lists.iter_mut().enumerate() {
            if kind.is_some_and(|kind| slot(kind) != k) {
                continue;
            }
            if let Some(at) = list.iter().position(|(i, _)| *i == id) {
                return Ok(list.remove(at).1);
            }
        }
        Err(ItemError::NotFound)
    }

    /// `RemoveInternalBody`; returns the removed item.
    pub fn remove_internal_body(&mut self, id: ItemId) -> Result<CmsItem, ItemError> {
        self.take(true, Some(ItemKind::Body), id)
    }

    /// `RemoveInternalLink`.
    pub fn remove_internal_link(&mut self, id: ItemId) -> Result<CmsItem, ItemError> {
        self.take(true, Some(ItemKind::Link), id)
    }

    /// `RemoveInternalMesh`.
    pub fn remove_internal_mesh(&mut self, id: ItemId) -> Result<CmsItem, ItemError> {
        self.take(true, Some(ItemKind::Mesh), id)
    }

    /// `RemoveInternalOtherPhysicsItem`.
    pub fn remove_internal_other_item(&mut self, id: ItemId) -> Result<CmsItem, ItemError> {
        self.take(true, Some(ItemKind::Other), id)
    }

    /// `RemoveInternal`: from the internal list that holds the item.
    pub fn remove_internal(&mut self, id: ItemId) -> Result<CmsItem, ItemError> {
        self.take(true, None, id)
    }

    /// Remove a boundary item of any kind (`ChAssembly::Remove`).
    pub fn remove(&mut self, id: ItemId) -> Result<CmsItem, ItemError> {
        self.take(false, None, id)
    }

    /// `RemoveAllInternalBodies`.
    pub fn remove_all_internal_bodies(&mut self) {
        self.internal[slot(ItemKind::Body)].clear();
    }

    /// `RemoveAllInternalLinks`.
    pub fn remove_all_internal_links(&mut self) {
        self.internal[slot(ItemKind::Link)].clear();
    }

    /// `RemoveAllInternalMeshes`.
    pub fn remove_all_internal_meshes(&mut self) {
        self.internal[slot(ItemKind::Mesh)].clear();
    }

    /// `RemoveAllInternalOtherPhysicsItems`.
    pub fn remove_all_internal_other_items(&mut self) {
        self.internal[slot(ItemKind::Other)].clear();
    }

    /// `Clear`: remove all boundary and internal items. Identifiers are not reused.
    pub fn clear(&mut self) {
        self.boundary
            .iter_mut()
            .chain(&mut self.internal)
            .for_each(Vec::clear);
    }

    /// The item with this identifier, boundary or internal, and whether it is internal.
    pub fn item(&self, id: ItemId) -> Option<(&CmsItem, bool)> {
        self.boundary
            .iter()
            .flatten()
            .map(|e| (e, false))
            .chain(self.internal.iter().flatten().map(|e| (e, true)))
            .find(|((i, _), _)| *i == id)
            .map(|((_, item), internal)| (item, internal))
    }

    /// Change an item in place (for example its state or `set_disabled`), keeping its list and its
    /// identifier. The change is rejected, with the item unchanged, if it makes the item invalid or
    /// changes its kind or its number of nodes, blocks or rows.
    pub fn update_item(
        &mut self,
        id: ItemId,
        change: impl FnOnce(&mut CmsItem),
    ) -> Result<(), ItemError> {
        let entry = self
            .boundary
            .iter_mut()
            .chain(&mut self.internal)
            .flatten()
            .find(|(i, _)| *i == id)
            .ok_or(ItemError::NotFound)?;
        let mut changed = entry.1.clone();
        change(&mut changed);
        let same = changed.kind == entry.1.kind
            && changed.nodes.len() == entry.1.nodes.len()
            && changed.blocks.len() == entry.1.blocks.len()
            && changed.rows.len() == entry.1.rows.len();
        if !same || !changed.valid() {
            return Err(ItemError::InvalidItem);
        }
        entry.1 = changed;
        Ok(())
    }

    fn ids(list: &[(ItemId, CmsItem)]) -> Vec<ItemId> {
        list.iter().map(|(i, _)| *i).collect()
    }

    fn all(&self, kind: ItemKind) -> Vec<ItemId> {
        let mut ids = Self::ids(&self.boundary[slot(kind)]);
        ids.extend(Self::ids(&self.internal[slot(kind)]));
        ids
    }

    /// Boundary then internal bodies (`GetBodies`).
    pub fn bodies(&self) -> Vec<ItemId> {
        self.all(ItemKind::Body)
    }

    /// Boundary then internal links (`GetLinks`).
    pub fn links(&self) -> Vec<ItemId> {
        self.all(ItemKind::Link)
    }

    /// Boundary then internal meshes (`GetMeshes`).
    pub fn meshes(&self) -> Vec<ItemId> {
        self.all(ItemKind::Mesh)
    }

    /// Boundary then internal other items (`GetOtherPhysicsItems`).
    pub fn other_items(&self) -> Vec<ItemId> {
        self.all(ItemKind::Other)
    }

    /// `GetBodiesInternal`.
    pub fn bodies_internal(&self) -> Vec<ItemId> {
        Self::ids(&self.internal[slot(ItemKind::Body)])
    }

    /// `GetLinksInternal`.
    pub fn links_internal(&self) -> Vec<ItemId> {
        Self::ids(&self.internal[slot(ItemKind::Link)])
    }

    /// `GetMeshesInternal`.
    pub fn meshes_internal(&self) -> Vec<ItemId> {
        Self::ids(&self.internal[slot(ItemKind::Mesh)])
    }

    /// `GetOtherPhysicsItemsInternal`.
    pub fn other_items_internal(&self) -> Vec<ItemId> {
        Self::ids(&self.internal[slot(ItemKind::Other)])
    }

    /// Whether the unreduced items can be saved by a `ChSystem` checkpoint
    /// (`ChCmsAssembly::SupportsCheckpoint` before the reduction, `ChAssembly::SupportsCheckpoint`):
    /// true, as every item supports it when no body can sleep (`ChBody::SupportsCheckpoint`); the
    /// items have no sleeping state. A reduced assembly does not
    /// ([super::CmsAssembly::supports_checkpoint]).
    pub fn supports_checkpoint(&self) -> bool {
        true
    }

    /// Sizes of all lists, boundary and internal, active or not.
    pub fn list_sizes(&self) -> ListSizes {
        let size = |k: ItemKind| self.boundary[slot(k)].len() + self.internal[slot(k)].len();
        ListSizes {
            bodies: size(ItemKind::Body),
            links: size(ItemKind::Link),
            meshes: size(ItemKind::Mesh),
            other_items: size(ItemKind::Other),
        }
    }

    fn count(lists: &[Vec<(ItemId, CmsItem)>; 4]) -> ItemCounts {
        let mut c = ItemCounts::default();
        for (_, item) in lists.iter().flatten() {
            match item.kind {
                ItemKind::Body if item.is_active() => c.bodies += 1,
                ItemKind::Link if item.is_active() => c.links += 1,
                ItemKind::Mesh => c.meshes += 1,
                ItemKind::Other if item.is_active() => c.other_items += 1,
                _ => continue,
            }
            let free = item.nodes.iter().filter(|n| !n.fixed).count();
            c.coords_pos += 7 * free;
            c.coords_vel += 6 * free;
            if item.kind == ItemKind::Link {
                let unilateral = item.rows.iter().filter(|r| r.unilateral).count();
                c.constraints += item.rows.len();
                c.constraints_unilateral += unilateral;
                c.constraints_bilateral += item.rows.len() - unilateral;
            }
        }
        c
    }

    /// Counts of the internal items (`GetNumBodiesInternal` ... `GetNumConstraintsUnilateralInternal`).
    pub fn counts_internal(&self) -> ItemCounts {
        Self::count(&self.internal)
    }

    /// Counts of the boundary items (`GetNumBodiesBoundary` ... `GetNumConstraintsUnilateralBoundary`).
    pub fn counts_boundary(&self) -> ItemCounts {
        Self::count(&self.boundary)
    }

    /// Counts of the whole assembly in its full state (`GetNumCoordsPosLevel`, `GetNumCoordsVelLevel`,
    /// `GetNumConstraints` and their bilateral and unilateral parts): boundary plus internal.
    pub fn counts(&self) -> ItemCounts {
        let (b, i) = (self.counts_boundary(), self.counts_internal());
        ItemCounts {
            bodies: b.bodies + i.bodies,
            links: b.links + i.links,
            meshes: b.meshes + i.meshes,
            other_items: b.other_items + i.other_items,
            coords_pos: b.coords_pos + i.coords_pos,
            coords_vel: b.coords_vel + i.coords_vel,
            constraints: b.constraints + i.constraints,
            constraints_bilateral: b.constraints_bilateral + i.constraints_bilateral,
            constraints_unilateral: b.constraints_unilateral + i.constraints_unilateral,
        }
    }

    // Items in the order of Chrono's descriptor: the boundary bodies, links, meshes and other
    // items (ChAssembly), then the internal ones.
    fn ordered(&self) -> Vec<(&ItemId, &CmsItem, bool)> {
        let order = [
            ItemKind::Body,
            ItemKind::Link,
            ItemKind::Mesh,
            ItemKind::Other,
        ];
        let mut items = Vec::new();
        for (lists, internal) in [(&self.boundary, false), (&self.internal, true)] {
            for k in order {
                items.extend(lists[slot(k)].iter().map(|(i, item)| (i, item, internal)));
            }
        }
        items
    }

    // The free nodes, boundary then internal, in the order of Chrono's descriptor, with the global
    // offset of each node (None for a fixed node).
    #[allow(clippy::type_complexity)]
    fn layout(
        &self,
    ) -> (
        Vec<CmsNode>,
        std::collections::HashMap<(ItemId, usize), Option<usize>>,
    ) {
        let mut free = Vec::new();
        let mut offset = std::collections::HashMap::new();
        for (&id, item, _) in self.ordered() {
            for (k, node) in item.nodes.iter().enumerate() {
                offset.insert((id, k), (!node.fixed).then(|| 6 * free.len()));
                if !node.fixed {
                    free.push(*node);
                }
            }
        }
        (free, offset)
    }

    // The structural entries of K, R, M and Cq in the order in which ChSystemDescriptor pastes them
    // (the masses of the variables, scaled by the mass factor, then the blocks; the Jacobian rows
    // of the active links): (rows, columns, entries by rows), the entries of one position summed.
    #[allow(clippy::type_complexity)]
    fn sparse_matrices(&self) -> Result<[(usize, usize, Vec<(usize, usize, f64)>); 4], ItemError> {
        let (free, offset) = self.layout();
        let n = 6 * free.len();
        let find = |r: &NodeRef| {
            offset
                .get(&(r.item, r.node))
                .copied()
                .ok_or(ItemError::UnknownNode)
        };
        // (stored value, structural) of each matrix.
        let mut krm = [0, 1, 2].map(|_| vec![(0., false); n * n]);
        for (i, node) in free.iter().enumerate() {
            let m = node.mass_matrix();
            for a in 0..6 {
                for b in 0..6 {
                    let at = (6 * i + a) * n + 6 * i + b;
                    // The mass factor is 0 for K and R: their entries stay structural zeros.
                    krm[0][at].1 = true;
                    krm[1][at].1 = true;
                    krm[2][at] = (m[a * 6 + b], true);
                }
            }
        }
        let mut rows = Vec::new();
        for (_, item, _) in self.ordered() {
            if !item.is_active() && item.kind != ItemKind::Mesh {
                continue;
            }
            for block in &item.blocks {
                let slots = block
                    .nodes
                    .iter()
                    .map(find)
                    .collect::<Result<Vec<_>, _>>()?;
                let width = 6 * slots.len();
                for (bi, ri) in slots.iter().enumerate() {
                    let Some(ri) = ri else { continue };
                    for (bj, rj) in slots.iter().enumerate() {
                        let Some(rj) = rj else { continue };
                        for a in 0..6 {
                            for b in 0..6 {
                                let local = (6 * bi + a) * width + 6 * bj + b;
                                let at = (ri + a) * n + rj + b;
                                for (m, part) in krm.iter_mut().zip([
                                    &block.stiffness,
                                    &block.damping,
                                    &block.mass,
                                ]) {
                                    m[at].0 += part[local];
                                    m[at].1 = true;
                                }
                            }
                        }
                    }
                }
            }
            for r in &item.rows {
                rows.push((find(&r.nodes[0])?, find(&r.nodes[1])?, r.jacobian));
            }
        }
        if krm.iter().flatten().any(|(v, _)| !v.is_finite()) {
            return Err(ItemError::InvalidItem);
        }
        let entries = |m: &[(f64, bool)], cols: usize| -> Vec<(usize, usize, f64)> {
            m.iter()
                .enumerate()
                .filter(|(_, (_, s))| *s)
                .map(|(at, (v, _))| (at / cols, at % cols, *v))
                .collect()
        };
        let mut cq = vec![(0., false); rows.len() * n];
        for (i, (a, b, jacobian)) in rows.iter().enumerate() {
            for (side, start) in [a, b].into_iter().enumerate() {
                if let Some(start) = start {
                    for (j, v) in jacobian[side].iter().enumerate() {
                        cq[i * n + start + j] = (*v, true);
                    }
                }
            }
        }
        let [k, r, m] = krm;
        Ok([
            (n, n, entries(&k, n)),
            (n, n, entries(&r, n)),
            (n, n, entries(&m, n)),
            (rows.len(), n, entries(&cq, n.max(1))),
        ])
    }

    /// Stiffness, damping, mass and constraint Jacobian of the full assembly
    /// (`GetSubassemblyMatrices`): coordinates of the free nodes of the boundary items then of the
    /// internal items, rows of the active boundary links then of the active internal links. Blocks
    /// and rows on fixed nodes lose those columns. An empty assembly gives empty matrices.
    pub fn subassembly_matrices(&self) -> Result<[Mat; 4], ItemError> {
        let dense = |(rows, cols, entries): (usize, usize, Vec<(usize, usize, f64)>)| {
            let mut m = Mat::zeros(rows, cols);
            for (i, j, v) in entries {
                m.set(i, j, v);
            }
            m
        };
        Ok(self.sparse_matrices()?.map(dense))
    }

    /// The matrices of [Self::subassembly_matrices] as the files of `WriteSubassemblyMatrices`
    /// (`path_M.dat`, `path_K.dat`, `path_R.dat`, `path_Cq.dat`): one line per nonzero entry,
    /// "row column value" with 12 digits in scientific notation, indices from 1 if `one_indexed`.
    /// Returns (suffix, text) for each selected matrix.
    pub fn write_subassembly_matrices(
        &self,
        save: [bool; 4],
        one_indexed: bool,
    ) -> Result<Vec<(&'static str, String)>, ItemError> {
        let [k, r, m, cq] = self.sparse_matrices()?;
        let mut files = Vec::new();
        for ((name, matrix), keep) in [("_M.dat", m), ("_K.dat", k), ("_R.dat", r), ("_Cq.dat", cq)]
            .into_iter()
            .zip(save)
        {
            if keep {
                files.push((name, stream_out(&matrix, one_indexed)));
            }
        }
        Ok(files)
    }

    /// Mass properties of the items and the frame of their centre of mass with principal axes
    /// (`ChCmsAssembly::ComputeMassCenterFrame`), which Chrono takes as the initial floating frame
    /// F0. Free bodies (boundary and internal) count with their mass and inertia; the nodes of the
    /// meshes, fixed ones included, as point masses: their own mass plus the mass that the blocks
    /// of the meshes lump at them, the sum of the translational x entries of the node's row of the
    /// block mass (half the element mass at each node of a beam, as `ComputeNodalMass`). Without
    /// mass, the frame is the first free node, as in Chrono.
    ///
    /// The principal axes are the eigenvectors of the inertia about the centre of mass in
    /// ascending order of the moments, right-handed. Chrono takes them in the order of the
    /// unsymmetric `Eigen::EigenSolver`, which is not specified, so its rotation can differ by a
    /// signed permutation of the axes (both are principal frames; F0 is an input of
    /// [Self::full_model]). Chrono adds the inertia of each body in the body frame to the
    /// tensor in the absolute frame (ChCmsAssembly.cpp:297-298), unrotated; `compiled_quirks`
    /// keeps that, the default rotates it. Returns None without free node or for non-finite
    /// mass properties.
    pub fn mass_center_frame(&self, compiled_quirks: bool) -> Option<MassCenterFrame> {
        let mut mass = 0.;
        let mut weighted = Vec3::ZERO;
        let mut j = [[0.; 3]; 3];
        let point = |j: &mut [[f64; 3]; 3], m: f64, p: Vec3| {
            let r = [p.x, p.y, p.z];
            let r2 = p.dot(p);
            for (a, row) in j.iter_mut().enumerate() {
                for (b, v) in row.iter_mut().enumerate() {
                    *v += m * (if a == b { r2 } else { 0. } - r[a] * r[b]);
                }
            }
            m
        };
        for id in self.bodies() {
            let (item, _) = self.item(id)?;
            let node = item.nodes()[0];
            if node.fixed {
                continue;
            }
            let inertia = if compiled_quirks {
                node.inertia
            } else {
                let r = crate::rotation::raw_quat_matrix(node.rotation);
                let mut out = [[0.; 3]; 3];
                for (a, row) in out.iter_mut().enumerate() {
                    for (b, v) in row.iter_mut().enumerate() {
                        *v = (0..3)
                            .flat_map(|k| (0..3).map(move |l| (k, l)))
                            .map(|(k, l)| r[a][k] * node.inertia[k][l] * r[b][l])
                            .sum();
                    }
                }
                out
            };
            for (row, add) in j.iter_mut().zip(inertia) {
                row.iter_mut().zip(add).for_each(|(v, x)| *v += x);
            }
            mass += point(&mut j, node.mass, node.position);
            weighted += node.position * node.mass;
        }
        let meshes = self.meshes();
        let mut lumped = std::collections::HashMap::new();
        for &id in &meshes {
            let (item, _) = self.item(id)?;
            for block in item.blocks() {
                let n = 6 * block.nodes.len();
                for (a, r) in block.nodes.iter().enumerate() {
                    let m: f64 = (0..block.nodes.len())
                        .map(|b| block.mass[6 * a * n + 6 * b])
                        .sum();
                    *lumped.entry((r.item, r.node)).or_insert(0.) += m;
                }
            }
        }
        for &id in &meshes {
            let (item, _) = self.item(id)?;
            for (k, node) in item.nodes().iter().enumerate() {
                let m = node.mass + lumped.get(&(id, k)).copied().unwrap_or(0.);
                mass += point(&mut j, m, node.position);
                weighted += node.position * m;
            }
        }
        let first = *self.layout().0.first()?;
        if mass == 0. {
            return Some(MassCenterFrame {
                mass,
                position: first.position,
                rotation: first.rotation,
                inertia: [[0.; 3]; 3],
            });
        }
        let c = weighted * (1. / mass);
        point(&mut j, -mass, c);
        let (_, axes) = crate::eigen3::symmetric_eigen(j)?;
        let rotation = crate::mbd_matrix::Matrix(axes).quaternion()?;
        (mass.is_finite() && c.is_finite()).then_some(MassCenterFrame {
            mass,
            position: c,
            rotation,
            inertia: j,
        })
    }

    /// The full model of the reduction: the matrices of [Self::subassembly_matrices], the boundary
    /// and internal free nodes and the floating frame F0 given by its position and rotation.
    pub fn full_model(
        &self,
        frame_position: Vec3,
        frame_rotation: Quat,
    ) -> Result<FullModel, ItemError> {
        let (nodes, _) = self.layout();
        let [k, _, m, cq] = self.subassembly_matrices()?;
        let (b, i) = (self.counts_boundary(), self.counts_internal());
        let mut positions = Vec::with_capacity(7 * nodes.len());
        for node in &nodes {
            let (p, q) = (node.position, node.rotation);
            positions.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        }
        Ok(FullModel {
            boundary_items: b.coords_vel / 6,
            internal_items: i.coords_vel / 6,
            boundary_constraints: b.constraints,
            internal_constraints: i.constraints,
            mass: m.data().to_vec(),
            stiffness: k.data().to_vec(),
            jacobian: cq.data().to_vec(),
            positions,
            frame_position,
            frame_rotation,
        })
    }
}

// StreamOut of a sparse matrix (ChMatrix.h) after `std::setprecision(12) << std::scientific`: the
// nonzero structural entries by rows, then the last entry as zero if no structural entry is in the
// last row or the last column.
fn stream_out(matrix: &(usize, usize, Vec<(usize, usize, f64)>), one_indexed: bool) -> String {
    let (rows, cols, entries) = matrix;
    let base = usize::from(one_indexed);
    let mut text = String::new();
    let (mut last_row, mut last_col) = (false, false);
    for &(i, j, v) in entries {
        if v != 0. {
            text.push_str(&format!(
                "{} {} {}\n",
                i + base,
                j + base,
                scientific_point(v, 12)
            ));
        }
        last_row |= i + 1 == *rows;
        last_col |= j + 1 == *cols;
    }
    if *rows > 0 && *cols > 0 && (!last_row || !last_col) {
        text.push_str(&format!(
            "{} {} {}\n",
            rows - 1 + base,
            cols - 1 + base,
            scientific_point(0., 12)
        ));
    }
    text
}
