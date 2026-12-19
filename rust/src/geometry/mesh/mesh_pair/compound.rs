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
