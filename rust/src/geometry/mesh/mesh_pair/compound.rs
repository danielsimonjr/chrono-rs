//! Bullet's incremental local bounding-volume tree for a compound mesh
//! against one triangle. Face ownership stays in original index order.
use super::{charge, face_bounds, local::intersects, Aabb, CollisionMesh, Frame, Transform, V};

#[derive(Clone, Copy)]
enum Kind {
    Face(usize),
    // Children occupy consecutive slots, with the new leaf second.
    Branch(usize),
}

#[derive(Clone, Copy)]
struct Node {
    bounds: Aabb,
    kind: Kind,
}

fn proximity(a: Aabb, b: Aabb) -> f32 {
    let center = |x: Aabb| V::narrow(x.min) + V::narrow(x.max);
    let V(x, y, z) = center(a) - center(b);
    x.abs() + y.abs() + z.abs()
}

fn insert(tree: &mut Vec<Node>, leaf: Node, remaining: &mut usize) -> Option<()> {
    let mut at = 0;
    if tree.is_empty() {
        tree.push(leaf);
        return Some(());
    }
    // Grow ancestors on descent. Their children still hold the original
    // bounds used by cbtDbvt::Select. Equal distances choose child 1.
    while let Kind::Branch(left) = tree[at].kind {
        charge(remaining, 1)?;
        tree[at].bounds = tree[at].bounds.union(leaf.bounds);
        let a = proximity(leaf.bounds, tree[left].bounds);
        let b = proximity(leaf.bounds, tree[left + 1].bounds);
        at = if a < b { left } else { left + 1 };
    }
    let old = tree[at];
    tree[at] = Node {
        bounds: old.bounds.union(leaf.bounds),
        kind: Kind::Branch(tree.len()),
    };
    tree.extend([old, leaf]);
    Some(())
}

pub(super) fn candidates(
    mesh: &CollisionMesh,
    other: &CollisionMesh,
    frames: [Frame; 2],
    [ma, mb]: [[f32; 2]; 2],
    remaining: &mut usize,
) -> Option<Vec<usize>> {
    let a = Transform::new(frames[0])?;
    let b = Transform::new(frames[1])?;
    let local = face_bounds(other, 0, &a.inverse_product(&b), mb)?;
    let world = face_bounds(other, 0, &b, mb)?;
    let identity = Transform::new(Frame::IDENTITY)?;
    let mut tree = Vec::with_capacity(2 * mesh.faces().len());
    for id in 0..mesh.faces().len() {
        let bounds = face_bounds(mesh, id, &identity, ma)?;
        insert(
            &mut tree,
            Node {
                bounds,
                kind: Kind::Face(id),
            },
            remaining,
        )?;
    }
    let mut stack = vec![0];
    let mut ids = Vec::new();
    while let Some(index) = stack.pop() {
        charge(remaining, 1)?;
        let node = tree[index];
        if !intersects(local, node.bounds) {
            continue;
        }
        match node.kind {
            Kind::Branch(left) => stack.extend([left, left + 1]),
            Kind::Face(id) => {
                if intersects(world, face_bounds(mesh, id, &a, ma)?) {
                    ids.push(id);
                }
            }
        }
    }
    Some(ids)
}

// The local tree determines which children run narrow phase. A skipped
// child keeps its slot and refreshes its witnesses while world bounds overlap.
// Each returned face either needs fresh contacts (None) or refers to
// its original slot, even when eviction has moved it in the new array.
pub(super) fn slots(
    mesh: &CollisionMesh,
    other: &CollisionMesh,
    frames: [Frame; 2],
    margins: [[f32; 2]; 2],
    previous: &[(usize, super::ContactManifold)],
    remaining: &mut usize,
) -> Option<Vec<(usize, Option<usize>)>> {
    let ids = candidates(mesh, other, frames, margins, remaining)?;
    let a = Transform::new(frames[0])?;
    let b = Transform::new(frames[1])?;
    let world = face_bounds(other, 0, &b, margins[1])?;
    let count = mesh.faces().len();
    charge(remaining, count)?;
    let mut positions = vec![usize::MAX; count];
    let mut slots = Vec::new();
    for (old, &(id, _)) in previous.iter().enumerate() {
        if id < count {
            positions[id] = slots.len();
            slots.push((id, Some(old)));
        }
    }
    for id in ids {
        if positions[id] == usize::MAX {
            positions[id] = slots.len();
            slots.push((id, None));
        } else {
            slots[positions[id]].1 = None;
        }
    }
    // cbtCompoundCollisionAlgorithm releases in face ID order after all
    // allocations. The dispatcher fills each vacancy with its last slot.
    for id in 0..count {
        let index = positions[id];
        if index == usize::MAX || slots[index].1.is_none() {
            continue;
        }
        if !intersects(world, face_bounds(mesh, id, &a, margins[0])?) {
            slots.swap_remove(index);
            if let Some(&(moved, _)) = slots.get(index) {
                positions[moved] = index;
            }
        }
    }
    Some(slots)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Quat, Vec3},
        surface::TriangleMesh,
    };

    #[test]
    fn insertion_selects_nearest_leaf_and_limits_skewed_trees() {
        let mut tree = Vec::new();
        for (id, x) in [0., 10., 1.].into_iter().enumerate() {
            let p = Vec3::X * x;
            let leaf = Node {
                bounds: Aabb { min: p, max: p },
                kind: Kind::Face(id),
            };
            insert(&mut tree, leaf, &mut 10).unwrap();
        }
        assert!(matches!(tree[1].kind, Kind::Branch(3)));
        assert!(matches!(tree[2].kind, Kind::Face(1)));
        let leaf = tree[4];
        let mut budget = 1;
        assert!(insert(&mut tree, leaf, &mut budget).is_none());
        assert_eq!(budget, 0);
    }

    #[test]
    fn world_overlap_retains_a_skipped_child_after_another_is_released() {
        let mesh = |vertices, faces| {
            CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
        };
        let far = 5. * Vec3::X;
        let floor = mesh(
            vec![
                far,
                far + Vec3::X,
                far + Vec3::Y,
                Vec3::ZERO,
                Vec3::X,
                Vec3::X + Vec3::Y,
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        );
        let probe = mesh(vec![Vec3::ZERO, Vec3::Y, Vec3::X], vec![[0, 1, 2]]);
        let rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_4);
        // The probe starts outside face 1 along local X, but the rotated
        // boxes overlap on both world axes. Face 0 is distant in both frames.
        let frames = [
            Frame::new(Vec3::ZERO, rotation),
            Frame::new(rotation.rotate(1.25 * Vec3::X), rotation),
        ];
        let old = [(0, Default::default()), (1, Default::default())];
        let query =
            |history: &[_]| slots(&floor, &probe, frames, [[0.; 2]; 2], history, &mut 100).unwrap();
        assert!(query(&[]).is_empty());
        assert_eq!(query(&old), [(1, Some(1))]);
    }

    #[test]
    fn offset_fan_visits_spatial_neighbors_in_bullet_order() {
        let (x, y) = (2. * Vec3::X, 2. * Vec3::Y);
        let floor = CollisionMesh::new(
            TriangleMesh::new(
                vec![Vec3::ZERO, x, y, x + y, Vec3::new(1.015625, 1., 0.)],
                vec![[0, 1, 4], [1, 3, 4], [2, 0, 4], [3, 2, 4]],
            )
            .unwrap(),
        )
        .unwrap();
        let moving = CollisionMesh::new(
            TriangleMesh::new(
                vec![
                    Vec3::new(-0.25, -0.125, 0.),
                    0.25 * Vec3::Y,
                    Vec3::new(0.25, -0.125, 0.),
                ],
                vec![[0, 1, 2]],
            )
            .unwrap(),
        )
        .unwrap();
        let pose = Frame::new(Vec3::new(0.9033203125, 1., 0.06), Quat::IDENTITY);
        let order = candidates(
            &floor,
            &moving,
            [Frame::IDENTITY, pose],
            [[0., 1. / 32.]; 2],
            &mut 100,
        )
        .unwrap();
        assert_eq!(order, [1, 3, 2, 0]);
    }
}
