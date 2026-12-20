//! Bullet allocates child manifolds in one dispatcher shared by all proxies.
//! Local child lists alone cannot predict which slot fills a vacancy.
use super::{face_bounds, Aabb, CollisionMesh, Frame, IndexedHits, RigidXyzHistory, Transform};
use crate::broadphase::TriangleProxies;
use std::collections::BTreeMap;

type Key = (usize, usize, usize);

pub(super) fn bounds(
    mesh: &CollisionMesh,
    xyz: &CollisionMesh,
    frame: Frame,
    [ma, mb]: [[f32; 2]; 2],
) -> Option<Vec<Aabb>> {
    let mut result = Vec::with_capacity(xyz.faces().len() + 1);
    result.push(mesh.scalar_proxy_bounds(frame, ma[0], ma[1])?);
    append_xyz(&mut result, xyz, mb)?;
    Some(result)
}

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
        previous: &RigidXyzHistory,
        bounds: &[Aabb],
    ) -> Option<(Self, Vec<(usize, usize)>)> {
        let mut proxies = previous.proxies.clone();
        let mut dispatch = Self {
            proxies: TriangleProxies::default(),
            slots: previous.order.clone(),
            positions: previous
                .order
                .iter()
                .copied()
                .enumerate()
                .map(|(i, k)| (k, i))
                .collect(),
        };
        // Broadphase cleanup destroys entire child algorithms before new
        // pairs are processed. A compound releases children by shape index.
        let pairs = proxies
            .advance_dispatch(bounds, |(a, b)| {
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

    pub(super) fn finish(self, next: &mut RigidXyzHistory, hits: &mut IndexedHits) {
        hits.sort_by_key(|&([i, j], _)| self.positions[&(0, j + 1, i)]);
        next.order = self.slots;
        next.proxies = self.proxies;
    }
}
