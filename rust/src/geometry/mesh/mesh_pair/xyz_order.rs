//! Bullet allocates child manifolds in one dispatcher shared by all proxies.
//! Local child lists alone cannot predict which slot fills a vacancy.
use super::{face_bounds, Aabb, CollisionMesh, Frame, Transform};
use crate::broadphase::TriangleProxies;
use std::collections::BTreeMap;

type Key = (usize, usize, usize);

pub(super) fn append_xyz(
    result: &mut Vec<Aabb>,
    xyz: &CollisionMesh,
    margins: [f32; 2],
) -> Option<()> {
    let identity = Transform::new(Frame::IDENTITY)?;
    for j in 0..xyz.faces().len() {
        result.push(face_bounds(xyz, j, &identity, margins)?);
    }
    Some(())
}

pub(super) struct Dispatch {
    proxies: TriangleProxies,
    slots: Vec<Key>,
    positions: BTreeMap<Key, usize>,
}

impl Dispatch {
    pub(super) fn begin(
        previous: &TriangleProxies,
        order: &[Key],
        prefix: usize,
        bounds: &[Aabb],
    ) -> Option<(Self, Vec<(usize, usize)>)> {
        let mut proxies = previous.clone();
        let mut dispatch = Self {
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
        let pairs = proxies
            .advance_dispatch(bounds, prefix, |(a, b)| {
                while let Some((&key, _)) = dispatch
                    .positions
                    .range((a, b, 0)..=(a, b, usize::MAX))
                    .next()
                {
                    dispatch.remove(key);
                }
            })?
            .to_vec();
        dispatch.proxies = proxies;
        Some((dispatch, pairs))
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
        hits.sort_by_key(|&([id, i, j], _)| self.positions[&(id, split + j, i)]);
        bodies.sort_by_key(|&([a, b, i, j], _)| self.positions[&(a, b, i.max(j))]);
        next.order = self.slots;
        next.proxies = self.proxies;
    }
}
