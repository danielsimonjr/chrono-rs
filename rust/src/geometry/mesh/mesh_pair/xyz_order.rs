//! Bullet allocates child manifolds in one dispatcher shared by all proxies.
//! Local child lists alone cannot predict which slot fills a vacancy.
use super::{face_bounds, Aabb, CollisionMesh, Frame, Transform};
use crate::broadphase::TriangleProxies;
use crate::geometry::child_key;
use std::collections::BTreeMap;

type Key = (usize, usize, u64);

pub(super) fn append_xyz(
    result: &mut Vec<Aabb>,
    xyz: &CollisionMesh,
    margins: &[[f32; 2]],
) -> Option<()> {
    let identity = Transform::new(Frame::IDENTITY)?;
    for j in 0..xyz.faces().len() {
        let margin = margins[if margins.len() == 1 { 0 } else { j }];
        result.push(face_bounds(xyz, j, &identity, margin)?);
    }
    Some(())
}

// Compound cache indices follow dispatch order. Public keys follow body IDs.
fn paired_key(proxies: &TriangleProxies, a: usize, b: usize, i: usize, j: usize) -> Key {
    (
        a,
        b,
        if proxies.proxy_precedes(a, b) {
            child_key(i, j)
        } else {
            child_key(j, i)
        },
    )
}

pub(super) struct Dispatch {
    proxies: TriangleProxies,
    edits: Vec<usize>,
    slots: Vec<Key>,
    positions: BTreeMap<Key, usize>,
}

impl Dispatch {
    pub(super) fn begin(
        previous: &super::RigidTriangleHistory,
        prefix: usize,
        filters: &[(u8, u16)],
        bounds: &[Aabb],
    ) -> Option<(Self, Vec<(usize, usize)>)> {
        let mut proxies = previous.proxies.clone();
        let order = &previous.order;
        // Resolve each snapshot independently: changing between a shared
        // filter and equivalent per-face entries must not rebind a proxy.
        let edits = if previous.filters.is_empty() || previous.filters == filters {
            Vec::new()
        } else {
            let previous_last = previous.filters.len() - 1;
            let last = filters.len().checked_sub(1)?;
            (0..bounds.len())
                .filter(|&id| previous.filters[id.min(previous_last)] != filters[id.min(last)])
                .collect()
        };
        let mut dispatch = Self {
            edits: Vec::new(),
            proxies: TriangleProxies::default(),
            slots: order.to_vec(),
            positions: order
                .iter()
                .copied()
                .enumerate()
                .map(|(i, k)| (k, i))
                .collect(),
        };
        // Broadphase cleanup destroys entire child algorithms before new
        // pairs are processed. A compound releases children by shape index.
        // In the compact representation all XYZ leaves use the last
        // entry. Family numbers have already been checked against the mask.
        let allowed = |a: usize, b: usize| {
            if filters.is_empty() {
                return true;
            }
            let last = filters.len() - 1;
            let (fa, ma) = filters[a.min(last)];
            let (fb, mb) = filters[b.min(last)];
            ma & (1 << fb) != 0 && mb & (1 << fa) != 0
        };
        let pairs = proxies
            .advance_dispatch(bounds, prefix, &edits, allowed, |(a, b)| {
                // A compound-compound algorithm destroys its child
                // algorithms in pair-cache order, including empty slots.
                if let Some(children) = previous.paired.get(&(a, b)) {
                    for &((i, j), _) in children {
                        dispatch.remove(paired_key(&previous.proxies, a, b, i, j));
                    }
                    return;
                }
                while let Some((&key, _)) = dispatch
                    .positions
                    .range((a, b, 0)..=(a, b, u64::MAX))
                    .next()
                {
                    dispatch.remove(key);
                }
            })?
            .to_vec();
        dispatch.edits = edits;
        dispatch.proxies = proxies;
        Some((dispatch, pairs))
    }

    pub(super) fn paired_key(&self, a: usize, b: usize, i: usize, j: usize) -> Key {
        paired_key(&self.proxies, a, b, i, j)
    }

    pub(super) fn reversed(&self, a: usize, b: usize) -> bool {
        !self.proxies.proxy_precedes(a, b)
    }

    pub(super) fn rebound(&self, a: usize, b: usize) -> bool {
        self.edits.binary_search(&a).is_ok() || self.edits.binary_search(&b).is_ok()
    }

    pub(super) fn insert(&mut self, key: Key) -> Option<()> {
        if let std::collections::btree_map::Entry::Vacant(entry) = self.positions.entry(key) {
            if self.slots.len() >= CollisionMesh::MAX_ELEMENTS {
                return None;
            }
            entry.insert(self.slots.len());
            self.slots.push(key);
        }
        Some(())
    }

    pub(super) fn remove(&mut self, key: Key) {
        if let Some(slot) = self.positions.remove(&key) {
            self.slots.swap_remove(slot);
            if let Some(&moved) = self.slots.get(slot) {
                self.positions.insert(moved, slot);
            }
        }
    }

    pub(super) fn finish_multiple(
        self,
        next: &mut super::RigidTriangleHistory,
        hits: &mut super::BodyHits,
        bodies: &mut super::RigidPairHits,
        split: usize,
    ) {
        hits.sort_by_key(|&([id, i, j], _)| self.positions[&(id, split + j, child_key(i, 0))]);
        bodies.sort_by_key(|&([a, b, i, j], _)| self.positions[&(a, b, child_key(i, j))]);
        next.order = self.slots;
        next.proxies = self.proxies;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{ContactManifold, RigidTriangleHistory};
    use crate::math::Vec3;

    #[test]
    fn compound_teardown_releases_manifolds_in_child_cache_order() {
        let at = |x| Aabb {
            min: Vec3::X * x,
            max: Vec3::X * (x + 1.),
        };
        let mut history = RigidTriangleHistory::default();
        let mut bounds = [at(0.), at(0.), at(5.), at(5.)];
        assert_eq!(history.proxies.advance(&bounds).unwrap(), [(0, 1), (2, 3)]);
        let children = [(1, 1), (0, 1), (1, 0), (0, 0)];
        for pair in [(0, 1), (2, 3)] {
            for (i, j) in children {
                history
                    .paired
                    .entry(pair)
                    .or_default()
                    .push(((i, j), ContactManifold::default()));
                history.order.push((pair.0, pair.1, child_key(i, j)));
            }
        }
        bounds[0] = at(-5.);
        let (dispatch, pairs) = Dispatch::begin(&history, 0, &[], &bounds).unwrap();
        assert_eq!(pairs, [(2, 3)]);
        // Each old slot is filled by the current last manifold. Sorted
        // key teardown would incorrectly preserve the surviving order.
        assert_eq!(
            dispatch.slots,
            [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(i, j)| (2, 3, child_key(i, j)))
        );
    }
}
