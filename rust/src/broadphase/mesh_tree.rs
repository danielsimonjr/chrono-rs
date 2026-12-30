//! Incremental scalar broadphase for mesh bodies.
//! The sweep still decides which narrow phases to run.
use super::{Aabb, Body, Vec3};

const NONE: usize = usize::MAX;

#[derive(Clone, Copy, Debug)]
struct Node {
    bounds: Aabb,
    parent: usize,
    children: [usize; 2],
}

impl Node {
    fn leaf(bounds: Aabb) -> Self {
        Self {
            bounds,
            parent: NONE,
            children: [NONE; 2],
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct MeshTree {
    // Bullet binds only collision models. Leaves use compact indices in
    // insertion order. Pair caches and queued setters retain public body IDs.
    pub(crate) body_ids: Vec<usize>,
    nodes: Vec<Node>,
    root: usize,
    path: u32,
    pub(crate) cleanup: usize,
    // Filters at the last committed collision pass, indexed by leaf.
    pub(crate) filters: Vec<(u8, u16)>,
    // Relative Bullet proxy IDs by leaf. Empty denotes insertion order.
    pub(crate) binding_ranks: Vec<usize>,
    // Ordered setter calls made after binding, including repeated IDs.
    pub(crate) filter_edits: Vec<(usize, u8, u16)>,
    // Fixed pairs participate in cleanup and dispatch but not the solver.
    pub(crate) fixed_slots: Vec<(usize, usize, usize)>,
}

pub(super) fn intersects(a: Aabb, b: Aabb) -> bool {
    a.min.x <= b.max.x
        && a.max.x >= b.min.x
        && a.min.y <= b.max.y
        && a.max.y >= b.min.y
        && a.min.z <= b.max.z
        && a.max.z >= b.min.z
}

fn contains(a: Aabb, b: Aabb) -> bool {
    a.min.x <= b.min.x
        && a.max.x >= b.max.x
        && a.min.y <= b.min.y
        && a.max.y >= b.max.y
        && a.min.z <= b.min.z
        && a.max.z >= b.max.z
}

fn proximity(a: Aabb, b: Aabb) -> f32 {
    let delta =
        |x: f64, y: f64, u: f64, v: f64| ((x as f32 + y as f32) - (u as f32 + v as f32)).abs();
    delta(a.min.x, a.max.x, b.min.x, b.max.x)
        + delta(a.min.y, a.max.y, b.min.y, b.max.y)
        + delta(a.min.z, a.max.z, b.min.z, b.max.z)
}

fn expand(bounds: Aabb) -> Aabb {
    // Chrono disables the extra contact-threshold padding in updateSingleAabb.
    let pad = |v: Vec3, d: f32| {
        Vec3::new(
            f64::from(v.x as f32 + d),
            f64::from(v.y as f32 + d),
            f64::from(v.z as f32 + d),
        )
    };
    Aabb {
        min: pad(bounds.min, -0.05),
        max: pad(bounds.max, 0.05),
    }
}

impl MeshTree {
    fn empty(n: usize) -> Self {
        Self {
            body_ids: Vec::with_capacity(n),
            nodes: vec![Node::leaf(Aabb::default()); 2 * n - 1],
            root: 0,
            path: 0,
            cleanup: 0,
            binding_ranks: Vec::new(),
            filters: Vec::new(),
            filter_edits: Vec::new(),
            fixed_slots: Vec::new(),
        }
    }

    pub(crate) fn order_faces(body: &Body) -> usize {
        if let Some(shapes) = &body.shapes {
            return shapes.len();
        }
        body.mesh.as_ref().map_or_else(
            || {
                usize::from(
                    body.cuboid.is_some()
                        || body.cylinder.is_some()
                        || body.capsule.is_some()
                        || body.radius > 0.,
                )
            },
            |mesh| mesh.faces().len(),
        )
    }

    /// The narrow phase of a list of shapes follows the retained proxies.
    pub(super) fn listed(body: &Body) -> bool {
        body.shapes.is_some()
    }

    pub(super) fn rounded(body: &Body) -> bool {
        body.capsule.is_some() || body.radius > 0.
    }

    pub(crate) fn direct_pair(a: &Body, b: &Body) -> bool {
        let valid = |body: &Body| body.mesh.is_none() && Self::order_faces(body) == 1;
        valid(a) && valid(b)
    }

    /// A single-face mesh is itself the collision object, so its Bullet
    /// pair with a convex primitive exists only while the proxies overlap.
    pub(crate) fn face_pair(a: &Body, b: &Body) -> bool {
        let face = |body: &Body| body.mesh.as_ref().is_some_and(|m| m.faces().len() == 1);
        let convex = |body: &Body| body.mesh.is_none() && Self::order_faces(body) == 1;
        (face(a) && convex(b)) || (face(b) && convex(a))
    }

    fn colliders(bodies: &[Body]) -> impl Iterator<Item = usize> + '_ {
        bodies
            .iter()
            .enumerate()
            .filter_map(|(id, b)| (Self::order_faces(b) != 0).then_some(id))
    }

    pub(crate) fn supports(bodies: &[Body]) -> bool {
        Self::colliders(bodies).nth(1).is_some()
            && Self::colliders(bodies).all(|id| bodies[id].family < 16)
    }

    pub(crate) fn supports_filters(bodies: &[Body], filters: &[(u8, u16)]) -> bool {
        filters.len() >= 2
            && filters.len() == Self::colliders(bodies).count()
            && filters.iter().all(|&(family, _)| family < 16)
    }

    pub(crate) fn leaf_index(&self, id: usize) -> Option<usize> {
        if self.body_ids.get(id) == Some(&id) {
            Some(id)
        } else {
            self.body_ids.binary_search(&id).ok()
        }
    }

    pub(crate) fn binding_rank(&self, id: usize) -> usize {
        let Some(leaf) = self.leaf_index(id) else {
            return id;
        };
        self.binding_ranks.get(leaf).copied().unwrap_or(leaf)
    }

    // A new Bullet proxy ID follows every surviving proxy. Compact IDs
    // after the pass to keep the checkpoint independent of elapsed time.
    fn update_ranks(&mut self, existing: usize, rebound: &[usize], changes: usize) {
        if changes != 0 {
            let mut order = vec![NONE; existing + changes];
            for (id, &edit) in rebound.iter().enumerate() {
                let rank = if edit == 0 {
                    self.binding_ranks.get(id).copied().unwrap_or(id)
                } else {
                    existing + edit - 1
                };
                order[rank] = id;
            }
            self.binding_ranks.resize(existing, 0);
            for (rank, id) in order.into_iter().filter(|&id| id != NONE).enumerate() {
                self.binding_ranks[id] = rank;
            }
            if self.binding_ranks.iter().copied().eq(0..existing) {
                self.binding_ranks.clear();
            }
        }
        if !self.binding_ranks.is_empty() {
            self.binding_ranks.extend(existing..self.leaf_count());
        }
    }

    pub(crate) fn filter_changed(&self, id: usize, body: &Body) -> bool {
        self.leaf_index(id)
            .and_then(|leaf| self.filters.get(leaf))
            .is_some_and(|&old| old != (body.family, body.partners()))
    }

    pub(super) fn bounds(b: &Body, nsc: bool) -> Option<Aabb> {
        if let Some(shapes) = &b.shapes {
            return shapes.bounds(b.collision_frame(), b.active_envelope(nsc));
        }
        let envelope = b.active_envelope(nsc) as f32;
        if let Some(mesh) = &b.mesh {
            return mesh.scalar_proxy_bounds(
                b.collision_frame(),
                envelope,
                b.mesh_sweep_radius as f32,
            );
        }
        let (shape, frame) = b.primitive()?;
        shape.scalar_proxy_bounds(frame, envelope, b.scalar_margin() as f32)
    }

    pub(crate) fn compatible(&self, bodies: &[Body]) -> bool {
        self.body_ids.len() == self.leaf_count()
            && Self::colliders(bodies).eq(self.body_ids.iter().copied())
            && Self::supports(bodies)
            // Pending edits replay against the previously committed filters.
            && (self.filters.is_empty() || Self::supports_filters(bodies, &self.filters))
    }

    pub(crate) fn leaf_count(&self) -> usize {
        self.nodes.len() / 2 + 1
    }

    pub(crate) fn can_extend(&self, bodies: &[Body]) -> bool {
        let Some(&last) = self.body_ids.last() else {
            return false;
        };
        last < bodies.len()
            && Self::colliders(&bodies[last + 1..]).next().is_some()
            && self.compatible(&bodies[..=last])
            && Self::supports(bodies)
    }

    // Appended bodies need contiguous leaf IDs. Move only the branches,
    // preserving topology, fat bounds, optimization path and cleanup cursor.
    fn grow(&mut self, n: usize) -> Option<()> {
        let old = self.leaf_count();
        let extra = n.checked_sub(old)?;
        if extra == 0 {
            return Some(());
        }
        let shift = |i: usize| if i >= old && i != NONE { i + extra } else { i };
        self.root = shift(self.root);
        for node in &mut self.nodes {
            node.parent = shift(node.parent);
            node.children = node.children.map(shift);
        }
        self.nodes.try_reserve_exact(2 * extra).ok()?;
        self.nodes.resize(2 * n - 1, Node::leaf(Aabb::default()));
        self.nodes.copy_within(old..2 * old - 1, n);
        self.nodes[old..n].fill(Node::leaf(Aabb::default()));
        Some(())
    }

    fn branch(&self, i: usize) -> bool {
        i > self.nodes.len() / 2
    }

    fn replace(&mut self, parent: usize, old: usize, new: usize) {
        if parent == NONE {
            self.root = new;
        } else {
            let side = usize::from(self.nodes[parent].children[1] == old);
            self.nodes[parent].children[side] = new;
        }
        self.nodes[new].parent = parent;
    }

    fn refit(&mut self, mut i: usize) {
        while i != NONE {
            let [a, b] = self.nodes[i].children;
            self.nodes[i].bounds = self.nodes[a].bounds.union(self.nodes[b].bounds);
            i = self.nodes[i].parent;
        }
    }

    fn insert(&mut self, leaf: usize, slot: usize, budget: &mut usize) -> Option<()> {
        let mut i = self.root;
        let bounds = self.nodes[leaf].bounds;
        while self.branch(i) {
            *budget = budget.checked_sub(1)?;
            let [a, b] = self.nodes[i].children;
            i = if proximity(bounds, self.nodes[a].bounds) < proximity(bounds, self.nodes[b].bounds)
            {
                a
            } else {
                b
            };
        }
        self.replace(self.nodes[i].parent, i, slot);
        self.nodes[slot].children = [i, leaf];
        self.nodes[i].parent = slot;
        self.nodes[leaf].parent = slot;
        self.refit(slot);
        Some(())
    }

    fn reinsert(&mut self, leaf: usize, budget: &mut usize) -> Option<()> {
        let parent = self.nodes[leaf].parent;
        let [a, b] = self.nodes[parent].children;
        let sibling = if a == leaf { b } else { a };
        let grand = self.nodes[parent].parent;
        self.replace(grand, parent, sibling);
        self.refit(grand);
        self.insert(leaf, parent, budget)
    }

    // cbtDbvt::optimizeIncremental follows consecutive bits of a path
    // counter, even on steps where no proxy has moved outside its bounds.
    fn optimize(&mut self, budget: &mut usize) -> Option<()> {
        let mut i = self.root;
        let mut bits = self.path;
        while self.branch(i) {
            i = self.nodes[i].children[(bits & 1) as usize];
            bits = bits.rotate_right(1);
        }
        self.path = self.path.wrapping_add(1);
        self.reinsert(i, budget)
    }

    fn add_leaf(
        &mut self,
        id: usize,
        ordinal: usize,
        bounds: Aabb,
        budget: &mut usize,
    ) -> Option<()> {
        self.nodes[id].bounds = bounds;
        if ordinal == 0 {
            self.root = id;
        } else {
            self.insert(id, self.leaf_count() + ordinal - 1, budget)?;
        }
        Some(())
    }

    fn move_leaf(&mut self, id: usize, bounds: Aabb, budget: &mut usize) -> Option<bool> {
        let old = self.nodes[id].bounds;
        if contains(old, bounds) {
            return Some(false);
        }
        self.nodes[id].bounds = if intersects(old, bounds) {
            expand(bounds)
        } else {
            bounds
        };
        self.reinsert(id, budget)?;
        Some(true)
    }

    fn query(
        &self,
        id: usize,
        stack: &mut Vec<usize>,
        budget: &mut usize,
        mut visit: impl FnMut(usize) -> Option<()>,
    ) -> Option<()> {
        let region = self.nodes[id].bounds;
        stack.push(self.root);
        while let Some(i) = stack.pop() {
            *budget = budget.checked_sub(1)?;
            let node = self.nodes[i];
            if !intersects(region, node.bounds) {
                continue;
            }
            if self.branch(i) {
                stack.extend(node.children);
            } else if i != id {
                visit(i)?;
            }
        }
        Some(())
    }

    fn allowed(&self, a: usize, b: usize) -> bool {
        let (fa, ma) = self.filters[a];
        let (fb, mb) = self.filters[b];
        ma & (1 << fb) != 0 && mb & (1 << fa) != 0
    }

    pub(crate) const MAX_FILTER_EDITS: usize = 1 << 16;

    pub(crate) const MAX_FIXED_SLOTS: usize = 1 << 20;

    // Bullet keeps the same proxy slot when SetFixed changes either role.
    // Only the Rust lookup key changes. Child IDs use ascending body IDs.
    pub(crate) fn pair_key(bodies: &[Body], a: usize, b: usize) -> (usize, usize) {
        match (bodies[a].fixed, bodies[b].fixed) {
            (true, true) => (a.min(b), a.max(b)),
            (false, false) => (a.max(b), a.min(b)),
            (false, true) => (a, b),
            (true, false) => (b, a),
        }
    }

    pub(crate) fn retained_pairs<'a>(
        &'a self,
        bodies: &'a [Body],
        previous: &'a [(usize, usize)],
    ) -> impl Iterator<Item = (usize, usize)> + 'a {
        let mut fixed = self.fixed_slots.iter().peekable();
        let mut moving = previous.iter().copied();
        (0..previous.len() + self.fixed_slots.len()).filter_map(move |slot| {
            let (a, b) = match fixed.next_if(|entry| entry.0 == slot) {
                Some(&(_, a, b)) => (a, b),
                None => moving.next()?,
            };
            // Drop pairs invalidated by collider replacements.
            let (first, second) = (bodies.get(a)?, bodies.get(b)?);
            (Self::order_faces(first) > 0 && Self::order_faces(second) > 0)
                .then(|| Self::pair_key(bodies, a, b))
        })
    }

    pub(crate) fn retained_fixed_slots(
        &self,
        bodies: &[Body],
        previous: &[(usize, usize)],
    ) -> Vec<(usize, usize, usize)> {
        self.retained_pairs(bodies, previous)
            .enumerate()
            .filter_map(|(slot, (a, b))| bodies[a].fixed.then_some((slot, a, b)))
            .collect()
    }

    pub(crate) fn advance(
        prior: Option<&Self>,
        bodies: &[Body],
        previous: &[(usize, usize)],
        order: &mut Vec<(usize, usize)>,
        removed: &mut Vec<(usize, usize)>,
        nsc: bool,
        registration: Option<&[usize]>,
    ) -> Option<Self> {
        let n = Self::colliders(bodies).count();
        if n < 2 {
            return None;
        }
        let mut budget = 1usize << 24;
        // Charge each referenced face, even when bodies share a mesh.
        for b in bodies {
            budget = budget.checked_sub(Self::order_faces(b))?;
        }
        let prior = prior.filter(|tree| tree.compatible(bodies) || tree.can_extend(bodies));
        let existing = prior.map_or(0, Self::leaf_count);
        let mut tree = prior.cloned().unwrap_or_else(|| Self::empty(n));
        tree.grow(n)?;
        tree.body_ids.extend(Self::colliders(bodies).skip(existing));
        order.extend(tree.retained_pairs(bodies, previous));
        let mut fixed_count = order.iter().filter(|pair| bodies[pair.0].fixed).count();
        let mut callbacks = 1;
        let mut stack = Vec::new();
        // Each moving pair may be discovered from either leaf. Index
        // existing pairs once instead of scanning every slot per mover.
        let mut cached: std::collections::BTreeSet<_> = order.iter().copied().collect();
        let mut changed = false;
        // Replay setters with the filter values in effect at each call.
        // Direct field edits have no recorded order, so reconcile remaining
        // differences by ID before appending leaves and updating poses.
        // Binding newly appended bodies must leave pending filter edits
        // and pose updates on existing leaves for the next actual step.
        let (sync, mut edits) = if registration.is_some() {
            (0, Vec::new())
        } else {
            (existing, std::mem::take(&mut tree.filter_edits))
        };
        for (id, _, _) in &mut edits {
            *id = tree.leaf_index(*id).filter(|&leaf| leaf < existing)?;
        }
        tree.filters.extend(
            tree.body_ids[tree.filters.len()..]
                .iter()
                .map(|&id| (bodies[id].family, bodies[id].partners())),
        );
        let mut rebound = vec![0; existing];
        let mut changes = 0;
        enum Update {
            Set(u8, u16),
            Reconcile,
            Pose(usize),
        }
        let setters = edits.into_iter().map(|(id, f, m)| (id, Update::Set(f, m)));
        let reconcile = (0..sync).map(|id| (id, Update::Reconcile));
        // Leaf slots stay in body ID order for binary search and checkpoints.
        // Only the sequence of insertions and relative proxy ranks change.
        let mut pending = Vec::new();
        if let Some(order) = registration {
            let start = bodies.len().checked_sub(order.len())?;
            let split = tree.body_ids.partition_point(|&id| id < start);
            if split < existing {
                return None;
            }
            pending.extend(existing..split);
            for &offset in order {
                if let Some(leaf) = tree.leaf_index(start.checked_add(offset)?) {
                    pending.push(leaf);
                }
            }
            if pending.len() != n - existing {
                return None;
            }
        }
        let poses = (existing..n)
            .map(|ordinal| {
                let id = pending.get(ordinal - existing).copied().unwrap_or(ordinal);
                (id, Update::Pose(ordinal))
            })
            .chain((0..sync).map(|id| (id, Update::Pose(id))));
        for (id, update) in setters.chain(reconcile).chain(poses) {
            let body_id = tree.body_ids[id];
            let b = &bodies[body_id];
            let filter = match update {
                Update::Set(f, m) => Some((f, m)),
                Update::Reconcile if tree.filters[id] != (b.family, b.partners()) => {
                    Some((b.family, b.partners()))
                }
                Update::Reconcile => continue,
                Update::Pose(_) if id < existing && rebound[id] != 0 => continue,
                Update::Pose(_) => None,
            };
            let rebind = filter.is_some();
            if let Some(filter) = filter {
                if rebound[id] != 0 {
                    budget = budget.checked_sub(Self::order_faces(b))?;
                }
                changes += 1;
                rebound[id] = changes;
                tree.filters[id] = filter;
            }
            let added = id >= existing || rebind;
            let new = Self::bounds(b, nsc)?;
            // createProxy queries the tree immediately after insertion.
            // Later leaves can change traversal order even among older pairs.
            if rebind {
                // Bullet fills each removed pair's slot from the tail.
                // Recheck the replacement before advancing the cursor.
                budget = budget.checked_sub(order.len())?;
                let mut slot = 0;
                while slot < order.len() {
                    let (a, b) = order[slot];
                    if a == body_id || b == body_id {
                        cached.remove(&(a, b));
                        fixed_count -= usize::from(bodies[a].fixed);
                        removed.push(order.swap_remove(slot));
                    } else {
                        slot += 1;
                    }
                }
                tree.nodes[id].bounds = new;
                tree.reinsert(id, &mut budget)?;
            } else if added {
                let Update::Pose(ordinal) = update else {
                    return None;
                };
                tree.add_leaf(id, ordinal, new, &mut budget)?;
            }
            let moved = !added && tree.move_leaf(id, new, &mut budget)?;
            changed |= moved;
            // A fixed body may be repositioned between steps. Query its
            // updated proxy even if earlier movers have already run.
            if b.fixed && !moved && !added {
                continue;
            }
            // Query before updating the next mover. Its reinsertion
            // can change the order in which this mover sees the floor.
            tree.query(id, &mut stack, &mut budget, |i| {
                callbacks += usize::from(moved || added);
                if tree.allowed(id, i) {
                    let pair = Self::pair_key(bodies, body_id, tree.body_ids[i]);
                    if cached.insert(pair) {
                        if bodies[pair.0].fixed {
                            fixed_count += 1;
                            if fixed_count > Self::MAX_FIXED_SLOTS {
                                return None;
                            }
                        }
                        order.push(pair);
                    }
                }
                Some(())
            })?;
        }
        let present = |(m, f): (usize, usize)| {
            let (Some(m), Some(f)) = (tree.leaf_index(m), tree.leaf_index(f)) else {
                return false;
            };
            intersects(tree.nodes[m].bounds, tree.nodes[f].bounds) && tree.allowed(m, f)
        };
        if changed {
            tree.cleanup = cleanup_pairs(order, tree.cleanup, callbacks, present);
        }
        tree.fixed_slots.clear();
        let mut index = 0;
        order.retain(|&(a, b)| {
            let fixed = bodies[a].fixed;
            if fixed {
                tree.fixed_slots.push((index, a, b));
            }
            index += 1;
            !fixed
        });
        tree.update_ranks(existing, &rebound, changes);
        if registration.is_none() {
            tree.optimize(&mut budget)?;
        } else if !pending.iter().copied().eq(existing..n) {
            if tree.binding_ranks.is_empty() {
                tree.binding_ranks.extend(0..n);
            }
            for (rank, id) in pending.into_iter().enumerate() {
                tree.binding_ranks[id] = existing + rank;
            }
        }
        Some(tree)
    }
}

fn cleanup_pairs(
    order: &mut Vec<(usize, usize)>,
    cursor: usize,
    callbacks: usize,
    mut present: impl FnMut((usize, usize)) -> bool,
) -> usize {
    // cbtDbvtBroadphase::collide checks a cyclic slice of the pair
    // cache on updates. A separated pair retains its slot until the
    // cursor reaches it. The last slot fills each vacancy, even
    // when one of those slots belongs to a fixed pair.
    let mut size = order.len();
    let mut count = size.min(callbacks.max(size / 10));
    let mut i = 0;
    while i < count {
        let slot = (cursor % size + i) % size;
        if present(order[slot]) {
            i += 1;
        } else {
            order.swap_remove(slot);
            size -= 1;
            count -= 1;
        }
    }
    if size == 0 {
        0
    } else {
        (cursor % size + count) % size
    }
}

/// Each deforming triangle has its own moving proxy. Slots for pairs on
/// the same surface affect cleanup order even if ignored by the solver.
#[derive(Clone, Debug, Default)]
pub(crate) struct TriangleProxies {
    tree: Option<MeshTree>,
    order: Vec<(usize, usize)>,
    manifolds: Vec<(usize, usize)>,
    excluded_prefix: usize,
}

impl TriangleProxies {
    /// Supply tight scalar bounds in stable face order. Append new faces
    /// at the end. A smaller list starts a fresh registration.
    pub(crate) fn advance(&mut self, bounds: &[Aabb]) -> Option<&[(usize, usize)]> {
        self.advance_except_prefix(bounds, 0)
    }

    /// Exclude pairs within a prefix of mutually masked rigid triangles.
    /// Keep their leaves in the tree so traversal order stays unchanged.
    pub(crate) fn advance_except_prefix(
        &mut self,
        bounds: &[Aabb],
        prefix: usize,
    ) -> Option<&[(usize, usize)]> {
        self.update(bounds, prefix, &[], |_, _| true, |_| {})?;
        Some(&self.manifolds)
    }

    /// Rebinding gives a proxy a newer Bullet ID but preserves the
    /// original index used in public contact reports.
    pub(crate) fn proxy_precedes(&self, a: usize, b: usize) -> bool {
        let rank = |id| {
            self.tree
                .as_ref()
                .and_then(|tree| tree.binding_ranks.get(id))
                .copied()
                .unwrap_or(id)
        };
        rank(a) < rank(b)
    }

    /// Return broadphase pairs in dispatch order, before child manifolds
    /// are allocated. Notify the caller in the actual cyclic cleanup order.
    /// Starting a fresh registration discards all slots without callbacks.
    /// Rebind edited leaves in the given order, using the final filters
    /// for all queries. New leaves are appended after these edits.
    pub(crate) fn advance_dispatch(
        &mut self,
        bounds: &[Aabb],
        prefix: usize,
        edits: &[usize],
        allow: impl Fn(usize, usize) -> bool,
        on_release: impl FnMut((usize, usize)),
    ) -> Option<&[(usize, usize)]> {
        self.update(bounds, prefix, edits, allow, on_release)?;
        Some(&self.order)
    }

    fn update(
        &mut self,
        bounds: &[Aabb],
        prefix: usize,
        edits: &[usize],
        allow: impl Fn(usize, usize) -> bool,
        mut on_release: impl FnMut((usize, usize)),
    ) -> Option<()> {
        let n = bounds.len();
        if prefix > n
            || edits.len() > 2 * crate::geometry::CollisionMesh::MAX_ELEMENTS
            || edits.iter().any(|&id| id >= n)
            || n > 2 * crate::geometry::CollisionMesh::MAX_ELEMENTS
            || bounds
                .iter()
                .any(|b| !b.min.is_finite() || !b.max.is_finite() || b.is_inverted())
        {
            return None;
        }
        if n < 2 {
            *self = Self::default();
            return Some(());
        }
        // On failure leave no partially updated topology for a later call.
        let mut order = std::mem::take(&mut self.order);
        let mut manifolds = std::mem::take(&mut self.manifolds);
        let tree = self
            .tree
            .take()
            .filter(|t| t.leaf_count() <= n && self.excluded_prefix == prefix);
        let old = tree.as_ref().map_or(0, MeshTree::leaf_count);
        let mut tree = tree.unwrap_or_else(|| {
            order.clear();
            manifolds.clear();
            MeshTree::empty(n)
        });
        tree.grow(n)?;
        let mut budget = 1usize << 24;
        let mut stack = Vec::new();
        let mut cached: std::collections::BTreeSet<_> = order.iter().copied().collect();
        let mut callbacks = 1;
        // The broadphase inserts new pairs before cleanup, but the
        // dispatcher allocates their manifolds only after cleanup.
        // releaseManifold fills each hole with the last existing manifold.
        let mut slots: std::collections::BTreeMap<_, _> = manifolds
            .iter()
            .copied()
            .enumerate()
            .map(|(slot, pair)| (pair, slot))
            .collect();
        let mut release = |pair| {
            // A pair inserted and removed within this pass has no
            // dispatched algorithm yet, so it releases no manifold.
            if let Some(slot) = slots.remove(&pair) {
                on_release(pair);
                manifolds.swap_remove(slot);
                if let Some(&last) = manifolds.get(slot) {
                    slots.insert(last, slot);
                }
            }
        };
        let mut moved = false;
        let mut rebound = vec![0; old];
        let mut changes = 0;
        let setters = edits
            .iter()
            .copied()
            .filter(|&id| id < old)
            .map(|id| (id, true));
        let poses = (old..n).chain(0..old).map(|id| (id, false));
        for (id, rebind) in setters.chain(poses) {
            if rebind {
                changes += 1;
                rebound[id] = changes;
                // cbtHashedOverlappingPairCache removes all incident pairs
                // before reinsertion, checking each swap replacement too.
                budget = budget.checked_sub(order.len())?;
                let mut slot = 0;
                while slot < order.len() {
                    let pair = order[slot];
                    if pair.0 == id || pair.1 == id {
                        cached.remove(&pair);
                        release(order.swap_remove(slot));
                    } else {
                        slot += 1;
                    }
                }
                tree.nodes[id].bounds = bounds[id];
                tree.reinsert(id, &mut budget)?;
            } else if id >= old {
                tree.add_leaf(id, id, bounds[id], &mut budget)?;
            } else if rebound[id] == 0 && tree.move_leaf(id, bounds[id], &mut budget)? {
                moved = true;
            } else {
                continue;
            }
            tree.query(id, &mut stack, &mut budget, |i| {
                callbacks += 1;
                let pair = (id.min(i), id.max(i));
                // Bullet counts overlap callbacks even when filtering
                // prevents the corresponding pair from entering the cache.
                if pair.1 >= prefix && allow(pair.0, pair.1) && cached.insert(pair) {
                    if order.len() >= crate::geometry::CollisionMesh::MAX_ELEMENTS {
                        return None;
                    }
                    order.push(pair);
                }
                Some(())
            })?;
        }
        if moved {
            tree.cleanup = cleanup_pairs(&mut order, tree.cleanup, callbacks, |(a, b)| {
                let present = intersects(tree.nodes[a].bounds, tree.nodes[b].bounds);
                if !present {
                    release((a, b));
                }
                present
            });
        }
        tree.update_ranks(old, &rebound, changes);
        manifolds.extend(order.iter().copied().filter(|key| !slots.contains_key(key)));
        tree.optimize(&mut budget)?;
        self.order = order;
        self.manifolds = manifolds;
        self.tree = Some(tree);
        self.excluded_prefix = prefix;
        Some(())
    }
}

type Snapshot = Vec<Option<(usize, Aabb)>>;

impl MeshTree {
    pub(crate) fn snapshot(&self) -> (u32, Snapshot) {
        let mut stack = vec![self.root];
        let mut nodes = Vec::with_capacity(self.nodes.len());
        while let Some(i) = stack.pop() {
            if self.branch(i) {
                nodes.push(None);
                stack.extend(self.nodes[i].children.into_iter().rev());
            } else {
                nodes.push(Some((i, self.nodes[i].bounds)));
            }
        }
        (self.path, nodes)
    }

    pub(crate) fn restore(path: u32, entries: Snapshot) -> Option<Self> {
        // Reverse preorder makes both children available before a branch.
        // Avoid recursion even for a malformed or skewed tree.
        let n = entries.len() / 2 + 1;
        if n < 2 || entries.len() != 2 * n - 1 {
            return None;
        }
        let mut nodes = vec![Node::leaf(Aabb::default()); n];
        let mut stack = Vec::<usize>::new();
        for entry in entries.into_iter().rev() {
            if let Some((id, bounds)) = entry {
                if id >= n
                    || !nodes[id].bounds.is_inverted()
                    || bounds.is_inverted()
                    || [bounds.min, bounds.max]
                        .iter()
                        .any(|p| [p.x, p.y, p.z].iter().any(|v| !(*v as f32).is_finite()))
                {
                    return None;
                }
                nodes[id].bounds = bounds;
                stack.push(id);
            } else {
                let a = stack.pop()?;
                let b = stack.pop()?;
                let parent = nodes.len();
                nodes[a].parent = parent;
                nodes[b].parent = parent;
                nodes.push(Node {
                    bounds: nodes[a].bounds.union(nodes[b].bounds),
                    parent: NONE,
                    children: [a, b],
                });
                stack.push(parent);
            }
        }
        if stack.len() != 1 || nodes.len() != 2 * n - 1 {
            return None;
        }
        Some(Self {
            body_ids: (0..n).collect(),
            nodes,
            root: stack[0],
            path,
            cleanup: 0,
            binding_ranks: Vec::new(),
            filters: Vec::new(),
            filter_edits: Vec::new(),
            fixed_slots: Vec::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{geometry::CollisionMesh, surface::TriangleMesh};

    fn interval(x: f64) -> Aabb {
        Aabb {
            min: Vec3::X * x,
            max: Vec3::X * (x + 1.),
        }
    }

    #[test]
    fn triangle_proxies_retain_all_slots_and_cleanup_in_cache_order() {
        let mut proxies = TriangleProxies::default();
        let mut bounds = [interval(0.), interval(0.25), interval(0.5)];
        // Appending after the first optimize pass visits 0 before 1.
        let mut appended = TriangleProxies::default();
        assert_eq!(appended.advance(&bounds[..2]).unwrap(), [(0, 1)]);
        assert_eq!(appended.advance(&bounds).unwrap(), [(0, 1), (0, 2), (1, 2)]);
        let initial = [(0, 1), (1, 2), (0, 2)];
        assert_eq!(proxies.advance(&bounds).unwrap(), initial);
        let saved = proxies.clone();

        // No new overlaps. The cleanup budget of one moves the last slot
        // to the front and postpones checking that replacement.
        bounds[0] = interval(4.);
        assert_eq!(proxies.advance(&bounds).unwrap(), [(0, 2), (1, 2)]);
        assert_eq!(proxies.advance(&bounds).unwrap(), [(0, 2), (1, 2)]);
        bounds[0] = interval(8.);
        assert_eq!(proxies.advance(&bounds).unwrap(), [(1, 2)]);
        assert_eq!(saved.order, initial);
        assert!(proxies.advance(&bounds[..1]).unwrap().is_empty());
        assert!(proxies.advance(&[]).unwrap().is_empty());
    }

    #[test]
    fn manifold_release_precedes_dispatch_of_new_pairs() {
        let mut proxies = TriangleProxies::default();
        let mut bounds = [interval(0.), interval(0.25), interval(4.), interval(4.25)];
        assert_eq!(proxies.advance(&bounds).unwrap(), [(0, 1), (2, 3)]);
        // The first proxy leaves one pair and joins two in a single pass.
        // Cleanup fills the first pair slot from the new pairs. Only the
        // surviving old manifold can fill the first dispatcher slot.
        bounds[0] = interval(4.5);
        let mut dispatcher = proxies.clone();
        let mut released = Vec::new();
        let raw = dispatcher
            .advance_dispatch(&bounds, 0, &[], |_, _| true, |pair| released.push(pair))
            .unwrap();
        let contacts = proxies.advance(&bounds).unwrap().to_vec();
        assert_eq!(released, [(0, 1)]);
        assert_eq!(raw, proxies.order);
        assert_eq!(dispatcher.advance(&bounds).unwrap(), contacts);
        assert_eq!(contacts[0], (2, 3));
        assert_eq!(proxies.order[1], (2, 3));
        assert_eq!(contacts[1..], [proxies.order[0], proxies.order[2]]);
        assert_eq!(proxies.advance(&bounds).unwrap(), contacts);
    }

    #[test]
    fn triangle_prefix_excludes_rigid_pairs_but_keeps_skin_pairs_in_order() {
        let mut proxies = TriangleProxies::default();
        let bounds = [interval(0.); 4];
        let all = proxies.advance(&bounds).unwrap().to_vec();
        assert_eq!(all.len(), 6);
        assert_eq!(all[0], (0, 1));
        for _ in 0..2 {
            assert_eq!(
                proxies.advance_except_prefix(&bounds, 2).unwrap(),
                &all[1..]
            );
        }
        assert!(proxies.advance_except_prefix(&bounds, 5).is_none());
        assert_eq!(proxies.order, &all[1..]);
        assert!(proxies
            .advance_except_prefix(&bounds, 4)
            .unwrap()
            .is_empty());
        assert_eq!(proxies.advance(&bounds).unwrap(), all);
        // Unfiltered, 363 coincident proxies would exhaust the 65536-slot cache.
        let mut dense = TriangleProxies::default();
        let pairs = dense
            .advance_except_prefix(&[interval(0.); 363], 362)
            .unwrap();
        assert_eq!(pairs.len(), 362);
        assert!(pairs.iter().all(|&(_, b)| b == 362));
    }

    #[test]
    fn filtered_triangle_dispatch_retains_every_proxy_before_pair_allocation() {
        let mut proxies = TriangleProxies::default();
        // All 65,703 pairs overlap. Only two are allowed, so the pair
        // cache stays bounded while all 363 leaves participate in traversal.
        let bounds = [interval(0.); 363];
        let pairs = proxies
            .advance_dispatch(
                &bounds,
                0,
                &[],
                |a, b| matches!((a, b), (5, 8) | (1, 362)),
                |_| unreachable!(),
            )
            .unwrap();
        assert_eq!(pairs, [(5, 8), (1, 362)]);
        assert_eq!(proxies.tree.as_ref().unwrap().leaf_count(), bounds.len());
    }

    #[test]
    fn triangle_rebind_releases_only_incident_pairs_before_rediscovery() {
        let mut proxies = TriangleProxies::default();
        let bounds = [interval(0.), interval(0.25), interval(0.5)];
        assert_eq!(proxies.advance(&bounds).unwrap(), [(0, 1), (1, 2), (0, 2)]);
        let mut released = Vec::new();
        let pairs = proxies
            .advance_dispatch(
                &bounds,
                0,
                &[0],
                |a, b| (a, b) != (0, 1),
                |pair| released.push(pair),
            )
            .unwrap();
        // Removing 01 moves 02 into its place, so it is released next.
        // Even though 02 still passes the mask, it gets a fresh slot.
        assert_eq!(pairs, [(1, 2), (0, 2)]);
        assert_eq!(released, [(0, 1), (0, 2)]);
        assert_eq!(proxies.manifolds, [(1, 2), (0, 2)]);
        assert!(proxies.proxy_precedes(1, 2));
        assert!(proxies.proxy_precedes(2, 0));
        assert!(!proxies.proxy_precedes(0, 1));
        let mut restored = proxies.clone();
        assert!(proxies
            .advance_dispatch(&bounds, 0, &[3], |_, _| true, |_| unreachable!())
            .is_none());
        let pairs = restored
            .advance_dispatch(&bounds, 0, &[], |a, b| (a, b) != (0, 1), |_| unreachable!())
            .unwrap();
        assert_eq!(pairs, [(1, 2), (0, 2)]);
        assert_eq!(proxies.order, restored.order);
        assert!(restored.proxy_precedes(2, 0));
    }

    #[test]
    fn repeated_triangle_edits_precede_appends_and_do_not_release_transient_slots() {
        let mut proxies = TriangleProxies::default();
        let bounds = [interval(0.), interval(0.25), interval(0.5), interval(10.)];
        proxies.advance(&bounds[..3]).unwrap();
        let mut released = Vec::new();
        let pairs = proxies
            .advance_dispatch(
                &bounds,
                0,
                &[0, 2, 0],
                |_, _| true,
                |pair| released.push(pair),
            )
            .unwrap();
        assert_eq!(pairs.len(), 3);
        assert!(pairs.contains(&(0, 1)) && pairs.contains(&(0, 2)) && pairs.contains(&(1, 2)));
        // Pairs discovered during setter processing have no manifold
        // until dispatch, even if a later edit removes them once more.
        assert_eq!(released, [(0, 1), (0, 2), (1, 2)]);
        assert!(proxies.proxy_precedes(1, 2));
        assert!(proxies.proxy_precedes(2, 0));
        assert!(proxies.proxy_precedes(0, 3));
        assert_eq!(proxies.manifolds, proxies.order);
    }

    #[test]
    fn dispatch_releases_multiple_pairs_in_cleanup_order_only_once() {
        let mut proxies = TriangleProxies::default();
        let mut bounds = [interval(0.), interval(0.25), interval(0.5), interval(4.)];
        let mut released = Vec::new();
        let mut release = |pair| released.push(pair);
        assert_eq!(
            proxies
                .advance_dispatch(&bounds, 0, &[], |_, _| true, &mut release)
                .unwrap(),
            [(0, 1), (1, 2), (0, 2)]
        );
        // Move two leaves together: (0,1) survives, new pairs fill the
        // holes left by (1,2) then (0,2), in the order cleanup sees them.
        bounds[0] = interval(4.25);
        bounds[1] = interval(4.5);
        for _ in 0..2 {
            assert_eq!(
                proxies
                    .advance_dispatch(&bounds, 0, &[], |_, _| true, &mut release)
                    .unwrap(),
                [(0, 1), (1, 3), (0, 3)]
            );
        }
        assert_eq!(released, [(1, 2), (0, 2)]);
    }

    #[test]
    fn moving_triangle_bounds_expand_only_on_incremental_updates() {
        let mut proxies = TriangleProxies::default();
        let other = interval(1.046875);
        assert!(proxies.advance(&[interval(0.), other]).unwrap().is_empty());
        // The moving proxy acquires 0.05 padding and keeps it on reversal.
        for x in [0.015625, 0.] {
            assert_eq!(proxies.advance(&[interval(x), other]).unwrap(), [(0, 1)]);
        }
        assert!(proxies.advance(&[interval(-4.), other]).unwrap().is_empty());
        // Teleports use tight bounds again.
        assert!(proxies.advance(&[interval(0.), other]).unwrap().is_empty());
    }

    #[test]
    fn triangle_proxies_reject_invalid_bounds_and_excessive_pair_counts() {
        let mut proxies = TriangleProxies::default();
        assert!(proxies.advance(&[Aabb::default(), interval(0.)]).is_none());
        assert!(proxies.advance(&[interval(f64::NAN)]).is_none());
        // 363 coincident leaves exceed the pair cap, independent of filters.
        assert!(proxies.advance(&vec![interval(0.); 363]).is_none());
        assert_eq!(
            proxies.advance(&[interval(0.), interval(1.)]).unwrap(),
            [(0, 1)]
        );
    }

    fn advance_nsc(
        prior: Option<&MeshTree>,
        bodies: &[Body],
        previous: &[(usize, usize)],
        order: &mut Vec<(usize, usize)>,
        removed: &mut Vec<(usize, usize)>,
    ) -> Option<MeshTree> {
        MeshTree::advance(prior, bodies, previous, order, removed, true, None)
    }

    fn triangles(heights: [f64; 3]) -> [Body; 3] {
        let face = TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]]).unwrap();
        let mesh = CollisionMesh::new(face).unwrap();
        heights.map(|z| {
            let mut body = Body::new(1., Vec3::Z * z).unwrap();
            body.mesh = Some(mesh.clone());
            body.mesh_sweep_radius = 1. / 32.;
            // mesh-proxies.sh uses no envelope.
            body.collision_envelope = 0.;
            body
        })
    }

    fn primitive(cylinder: bool) -> Body {
        let mut body = Body::new(1., Vec3::ZERO).unwrap();
        if cylinder {
            body.cylinder = crate::geometry::Cylinder::new(0.25, 1.);
            body.mesh_cylinder_margin = 0.0625;
        } else {
            body.cuboid = crate::geometry::Cuboid::new(Vec3::new(0.5, 0.5, 1.));
            body.mesh_box_margin = 0.0625;
        }
        body.family = 15;
        body.mask = 1;
        body
    }

    #[test]
    fn mixed_support_checks_every_primitive_pair_and_committed_filters() {
        let [mesh, ..] = triangles([0.; 3]);
        let mut bodies = [mesh, primitive(false), primitive(true), primitive(false)];
        assert!(MeshTree::supports(&bodies));
        assert!(MeshTree::supports(&bodies[1..]));
        assert!(MeshTree::supports(&bodies[1..3]));
        assert!(!MeshTree::supports(&bodies[1..2]));
        assert!(MeshTree::supports(&bodies[..2]));
        bodies[1].mask = u16::MAX;
        bodies[3].family = 7;
        assert!(MeshTree::supports(&bodies));
        // Enabling two matching boxes should allocate a direct slot.
        bodies[3].mask |= 1 << 15;
        assert!(MeshTree::supports(&bodies));
        let mut order = Vec::new();
        advance_nsc(None, &bodies, &[], &mut order, &mut Vec::new()).unwrap();
        assert!(order.contains(&(3, 1)));
        let old = [(0, u16::MAX), (15, 1), (15, 1), (7, 1)];
        assert!(MeshTree::supports_filters(&bodies, &old));
        assert!(!MeshTree::supports_filters(&bodies, &old[..3]));
        bodies[3].mask = 0;
        assert!(MeshTree::supports(&bodies));
        bodies[3].family = 16;
        assert!(!MeshTree::supports(&bodies));
        bodies[3] = Body::new(1., Vec3::ZERO).unwrap();
        bodies[3].radius = 1.;
        assert!(MeshTree::supports(&bodies));
    }

    #[test]
    fn rounded_tree_checks_both_masks_in_either_insertion_order() {
        let [mesh, ..] = triangles([0.; 3]);
        let mut sphere = Body::new(1., Vec3::ZERO).unwrap();
        sphere.radius = 0.25;
        sphere.family = 1;
        sphere.mask = 1;
        let capsule = Body::capsule(1., Vec3::ZERO, 0.25, 0.5).unwrap();
        for probe in [&sphere, &capsule] {
            for other in [
                primitive(false),
                primitive(true),
                capsule.clone(),
                sphere.clone(),
            ] {
                assert!(MeshTree::direct_pair(probe, &other));
                for reverse in [false, true] {
                    let mut bodies = [mesh.clone(), probe.clone(), other.clone()];
                    bodies[1].family = 1;
                    bodies[1].mask = 1;
                    bodies[2].family = 15;
                    bodies[2].mask = 1 | (1 << 1);
                    if reverse {
                        bodies.swap(1, 2);
                    }
                    let mut order = Vec::new();
                    let mut tree = None;
                    for (mask1, mask2, expected) in
                        [(1, 3, false), (0x8001, 3, true), (0x8001, 1, false)]
                    {
                        bodies[if reverse { 2 } else { 1 }].mask = mask1;
                        bodies[if reverse { 1 } else { 2 }].mask = mask2;
                        assert!(MeshTree::supports(&bodies));
                        let mut updated = Vec::new();
                        tree = Some(
                            advance_nsc(
                                tree.as_ref(),
                                &bodies,
                                &order,
                                &mut updated,
                                &mut Vec::new(),
                            )
                            .unwrap(),
                        );
                        order = updated;
                        assert_eq!(order.contains(&(2, 1)), expected);
                    }
                }
            }
        }
    }

    #[test]
    fn bullet_primitive_proxy_rotates_the_enlarged_box_in_the_reference_frame() {
        for cylinder in [false, true] {
            let mut body = primitive(cylinder);
            body.reference_to_com.position = Vec3::X;
            body.reference_to_com.rotation =
                crate::math::Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_4);
            body.collision_envelope = 0.125;
            let extent = 0.75_f32 * std::f32::consts::FRAC_1_SQRT_2;
            let bounds = MeshTree::bounds(&body, true).unwrap();
            // The stored NSC envelope must not enlarge a smooth-contact proxy.
            let smooth = MeshTree::bounds(&body, false).unwrap();
            assert_eq!((smooth.min.z, smooth.max.z), (-0.5, 0.5));
            assert_eq!(
                bounds.min,
                Vec3::new((1. - extent).into(), (-extent).into(), -0.625)
            );
            assert_eq!(
                bounds.max,
                Vec3::new((1. + extent).into(), extent.into(), 0.625)
            );
            body.position = Vec3::X * f64::MAX;
            assert!(MeshTree::bounds(&body, true).is_none());
        }
    }

    #[test]
    fn invalid_committed_family_prevents_tree_reuse() {
        let mut bodies = triangles([0.; 3]).to_vec();
        let mut tree = advance_nsc(None, &bodies, &[], &mut Vec::new(), &mut Vec::new()).unwrap();
        tree.filters[1].0 = 16;
        bodies[1] = primitive(false);
        bodies[2] = primitive(false);
        assert!(MeshTree::supports(&bodies));
        assert!(!tree.compatible(&bodies));
        bodies.push(bodies[0].clone());
        assert!(!tree.can_extend(&bodies));
    }

    #[test]
    fn mixed_tree_rebinds_before_appending_and_drops_transient_pairs() {
        let mut bodies = triangles([0.; 3]);
        let mut order = Vec::new();
        let mut tree = advance_nsc(None, &bodies[..2], &[], &mut order, &mut Vec::new()).unwrap();
        bodies[2] = primitive(true);
        assert!(tree.can_extend(&bodies));
        // An existing mesh and cylinder can also bind the third leaf.
        bodies.swap(1, 2);
        let mixed = advance_nsc(None, &bodies[..2], &[], &mut Vec::new(), &mut Vec::new()).unwrap();
        assert!(mixed.can_extend(&bodies));
        let mut invalid = bodies.clone();
        invalid[1] = Body::new(1., Vec3::ZERO).unwrap();
        assert!(!mixed.can_extend(&invalid));
        bodies.swap(1, 2);
        let mut next = Vec::new();
        tree = advance_nsc(Some(&tree), &bodies, &order, &mut next, &mut Vec::new()).unwrap();
        assert_eq!(next.len(), 3);
        let mut bodies = bodies.to_vec();
        bodies.push(primitive(false));
        let mut previous = Vec::new();
        tree = advance_nsc(Some(&tree), &bodies, &next, &mut previous, &mut Vec::new()).unwrap();
        assert_eq!(previous.len(), 5);
        bodies[3].mask = u16::MAX;
        tree.filter_edits = vec![(3, 15, u16::MAX), (2, 15, u16::MAX), (2, 15, 1)];
        let mut removed = Vec::new();
        let mut final_order = Vec::new();
        let tree = advance_nsc(
            Some(&tree),
            &bodies,
            &previous,
            &mut final_order,
            &mut removed,
        )
        .unwrap();
        assert!(removed.contains(&(3, 2)));
        assert!(!final_order.contains(&(3, 2)));
        assert_eq!(final_order.len(), 5);
        assert!(MeshTree::supports_filters(&bodies, &tree.filters));
    }

    #[test]
    fn sparse_leaf_indices_survive_rebinding_and_append() {
        let bare = Body::new(1., Vec3::ZERO).unwrap();
        let mut bodies = vec![bare.clone()];
        for collider in triangles([0.; 3]) {
            bodies.extend([collider, bare.clone()]);
        }
        let mut previous = Vec::new();
        let mut tree = advance_nsc(None, &bodies, &[], &mut previous, &mut Vec::new()).unwrap();
        assert_eq!(tree.body_ids, [1, 3, 5]);
        assert_eq!(tree.leaf_index(2), None);
        assert_eq!(tree.leaf_index(5), Some(2));
        assert_eq!(previous.len(), 3);
        assert!(previous.iter().all(|&(a, b)| a % 2 == 1 && b % 2 == 1));
        tree.filter_edits.push((3, 0, u16::MAX));
        bodies.push(bodies[1].clone());
        assert!(tree.can_extend(&bodies));
        let next = advance_nsc(
            Some(&tree),
            &bodies,
            &previous,
            &mut Vec::new(),
            &mut Vec::new(),
        )
        .unwrap();
        assert_eq!(next.binding_ranks, [0, 2, 1, 3]);
        bodies[2] = bodies[1].clone();
        assert!(!tree.can_extend(&bodies));
    }

    #[test]
    fn last_rebinding_precedes_new_leaves_and_can_restore_id_order() {
        let mut bodies = triangles([0.; 3]).to_vec();
        let mut previous = Vec::new();
        let mut tree = advance_nsc(None, &bodies, &[], &mut previous, &mut Vec::new()).unwrap();
        bodies.push(bodies[0].clone());
        for (edits, expected) in [
            (&[0, 1, 0][..], &[2, 1, 0, 3][..]),
            (&[][..], &[2, 1, 0, 3][..]),
            (&[0, 1, 2, 3][..], &[][..]),
        ] {
            tree.filter_edits
                .extend(edits.iter().map(|&id| (id, 0, u16::MAX)));
            let mut order = Vec::new();
            tree =
                advance_nsc(Some(&tree), &bodies, &previous, &mut order, &mut Vec::new()).unwrap();
            assert_eq!(tree.binding_ranks, expected);
            previous = order;
        }
    }

    #[test]
    fn appended_mover_keeps_prior_topology_and_fixed_slot() {
        let mut bodies = triangles([0.; 3]).to_vec();
        bodies[1].fixed = true;
        bodies[2].fixed = true;
        let mut previous = Vec::new();
        let mut tree = advance_nsc(None, &bodies, &[], &mut previous, &mut Vec::new()).unwrap();
        bodies.push(bodies[0].clone());
        // mesh-proxies.sh appends the fourth triangle after the first
        // optimization pass. A fresh tree would visit leaf 2 before 0.
        for (z, expected) in [
            (0., &[(0, 1), (0, 2), (3, 0), (3, 2), (3, 1)][..]),
            (2., &[(3, 1), (0, 2), (3, 0), (3, 2)][..]),
            (0., &[(3, 1), (0, 2), (3, 0), (3, 2), (0, 1)][..]),
        ] {
            bodies[0].position = Vec3::Z * z;
            let mut order = Vec::new();
            tree =
                advance_nsc(Some(&tree), &bodies, &previous, &mut order, &mut Vec::new()).unwrap();
            assert_eq!(order, expected);
            assert_eq!(tree.fixed_slots, [(1, 1, 2)]);
            previous = order;
        }
    }

    #[test]
    fn fixed_pair_keeps_its_slot_while_the_mover_leaves_and_returns() {
        let mut bodies = triangles([0.; 3]);
        bodies[1].fixed = true;
        bodies[2].fixed = true;
        let mut prior = None;
        let mut previous = Vec::new();
        // mesh-proxies.sh records all three stages in the Bullet cache.
        for (z, expected) in [
            (0., &[(0, 1), (0, 2)][..]),
            (2., &[(0, 2)][..]),
            (0., &[(0, 2), (0, 1)][..]),
        ] {
            bodies[0].position = Vec3::Z * z;
            let mut order = Vec::new();
            let tree = advance_nsc(
                prior.as_ref(),
                &bodies,
                &previous,
                &mut order,
                &mut Vec::new(),
            )
            .unwrap();
            assert_eq!(order, expected);
            assert_eq!(tree.fixed_slots, [(1, 1, 2)]);
            prior = Some(tree);
            previous = order;
        }
    }

    #[test]
    fn moved_fixed_proxy_queries_earlier_movers_on_the_same_step() {
        let mut bodies = triangles([0., 3. / 32., 2.]);
        bodies[2].fixed = true;
        let mut previous = Vec::new();
        let tree = advance_nsc(None, &bodies, &[], &mut previous, &mut Vec::new()).unwrap();
        assert!(previous.is_empty());

        // Both movers are queried before the last leaf changes position.
        // Bullet's setAabb queries that leaf on reinsertion. The first
        // optimization pass put leaf 0 to the right of 1, so the stack
        // visits 0 first. Both keys keep the moving body first.
        bodies[2].position = Vec3::Z * (3. / 64.);
        let mut order = Vec::new();
        advance_nsc(Some(&tree), &bodies, &previous, &mut order, &mut Vec::new()).unwrap();
        assert_eq!(order, [(0, 2), (1, 2)]);
    }

    #[test]
    fn initial_proxy_pairs_follow_each_insertion_query() {
        let mut bodies = triangles([0., 1. / 64., 2. / 64.]);

        // cbtDbvtBroadphase::createProxy runs collideTV after each insert.
        // Leaf 1 finds 0 first. Leaf 2 splits its nearer neighbor 1, so the
        // LIFO traversal visits 2 (self), 1, 0. Sorting by the larger ID
        // after querying all movers would put (2, 0) before (2, 1).
        let mut order = Vec::new();
        advance_nsc(None, &bodies, &[], &mut order, &mut Vec::new()).unwrap();
        assert_eq!(order, [(1, 0), (2, 1), (2, 0)]);

        // A newly inserted fixed proxy also queries earlier movers.
        bodies[2].fixed = true;
        order.clear();
        advance_nsc(None, &bodies, &[], &mut order, &mut Vec::new()).unwrap();
        assert_eq!(order, [(1, 0), (1, 2), (0, 2)]);
    }
}
