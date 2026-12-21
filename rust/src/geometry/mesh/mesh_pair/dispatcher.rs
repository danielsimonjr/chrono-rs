//! Compound pair lifetime follows cbtCompoundCompoundCollisionAlgorithm.
//! Keep sparse indices so two large, disjoint meshes need no product table.
use super::{
    charge, compound, face_bounds, local, BTreeMap, CollisionMesh, ContactManifold, Frame,
    Transform,
};

type Key = (usize, usize);
// A saved index means the local tree skipped the pair this step, so refresh
// its old witnesses instead of running the triangle algorithm again.
type Slot = (Key, Option<usize>);

fn reconcile(
    previous: &[(Key, ContactManifold)],
    dispatched: Vec<Key>,
    mut overlaps: impl FnMut(Key) -> Option<bool>,
) -> Option<Vec<Slot>> {
    let mut positions = BTreeMap::new();
    let mut slots = Vec::with_capacity(previous.len());
    for (index, &(key, _)) in previous.iter().enumerate() {
        positions.insert(key, index);
        slots.push((key, Some(index)));
    }
    // New child algorithms are allocated before the old ones are released.
    for key in dispatched {
        if let Some(&index) = positions.get(&key) {
            slots[index].1 = None;
        } else {
            positions.insert(key, slots.len());
            slots.push((key, None));
        }
    }
    // Iterate the original cache, not the changing slot array. On release
    // Bullet moves the last manifold into the vacancy.
    for &(key, _) in previous {
        let index = positions[&key];
        if slots[index].1.is_some() && !overlaps(key)? {
            slots.swap_remove(index);
            if let Some(&(moved, _)) = slots.get(index) {
                positions.insert(moved, index);
            }
        }
    }
    Some(slots)
}

pub(super) fn slots(
    mesh: &CollisionMesh,
    other: &CollisionMesh,
    frames: [Frame; 2],
    margins: [[f32; 2]; 2],
    previous: &[(Key, ContactManifold)],
    remaining: &mut usize,
    mut dispatch: Option<(&mut super::xyz_order::Dispatch, Key)>,
) -> Option<Vec<Slot>> {
    charge(remaining, previous.len())?;
    let dispatched = compound::pairs(mesh, other, frames, margins, remaining)?;
    if let Some((d, (a, b))) = &mut dispatch {
        for &(i, j) in &dispatched {
            d.insert((*a, *b, crate::geometry::child_key(i, j)))?;
        }
    }
    let a = Transform::new(frames[0])?;
    let b = Transform::new(frames[1])?;
    let result = reconcile(previous, dispatched, |(i, j)| {
        let valid = i < mesh.faces().len()
            && j < other.faces().len()
            && local::intersects(
                face_bounds(mesh, i, &a, margins[0])?,
                face_bounds(other, j, &b, margins[1])?,
            );
        if !valid {
            if let Some((d, (left, right))) = &mut dispatch {
                d.remove((*left, *right, crate::geometry::child_key(i, j)));
            }
        }
        Some(valid)
    })?;
    if result.len() > CollisionMesh::MAX_ELEMENTS {
        *remaining = 0;
        return None;
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn release_multiple_children_in_previous_order() {
        let old = [
            (3, 1),
            (2, 1),
            (1, 1),
            (0, 1),
            (3, 0),
            (2, 0),
            (1, 0),
            (0, 0),
        ]
        .map(|key| (key, ContactManifold::default()));
        let slots = reconcile(&old, vec![(0, 1), (1, 0)], |(a, _)| Some(a != 3)).unwrap();
        assert_eq!(
            slots,
            [
                ((0, 0), Some(7)),
                ((2, 1), Some(1)),
                ((1, 1), Some(2)),
                ((0, 1), None),
                ((1, 0), None),
                ((2, 0), Some(5))
            ]
        );
    }

    #[test]
    fn new_slots_fill_vacancies_before_retained_slots() {
        let old = [(1, 0), (0, 1), (2, 1)].map(|key| (key, ContactManifold::default()));
        let slots = reconcile(&old, vec![(1, 1)], |key| Some(key == (0, 1))).unwrap();
        assert_eq!(slots, [((1, 1), None), ((0, 1), Some(1))]);
    }
}
