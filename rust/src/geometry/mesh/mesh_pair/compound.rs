//! Bullet's incremental local bounding-volume tree for a compound mesh
//! against a triangle or another compound. Face ownership stays in original index order.
use super::{
    charge, face_bounds,
    local::{intersects, transformed},
    Aabb, CollisionMesh, Frame, Transform, V,
};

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

/// The children of a compound with their bounds, which include the margin, for the compound in the pose `object`.
pub(in crate::geometry) trait Leaves {
    fn count(&self) -> usize;
    fn leaf(&self, id: usize, object: &Transform) -> Option<Aabb>;
}

/// The faces of a mesh with the envelope and the sweep radius.
pub(in crate::geometry::mesh) struct Faces<'a>(pub &'a CollisionMesh, pub [f32; 2]);

impl Leaves for Faces<'_> {
    fn count(&self) -> usize {
        self.0.faces().len()
    }
    fn leaf(&self, id: usize, object: &Transform) -> Option<Aabb> {
        face_bounds(self.0, id, object, self.1)
    }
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

fn build(leaves: &impl Leaves, remaining: &mut usize) -> Option<Vec<Node>> {
    let identity = Transform::new(Frame::IDENTITY)?;
    let mut tree = Vec::with_capacity(2 * leaves.count());
    for id in 0..leaves.count() {
        let bounds = leaves.leaf(id, &identity)?;
        insert(
            &mut tree,
            Node {
                bounds,
                kind: Kind::Face(id),
            },
            remaining,
        )?;
    }
    Some(tree)
}

// One local tree per shared surface. Index only on the first ray that
// reaches the proxy. Another body sharing this geometry may have a
// different envelope or sweep, which needs a separate temporary tree.
pub(in crate::geometry::mesh) struct RayIndex {
    margins: [f32; 2],
    nodes: Option<Vec<Node>>,
}

impl std::fmt::Debug for RayIndex {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RayIndex")
            .field("margins", &self.margins)
            .field("nodes", &self.nodes.as_ref().map(Vec::len))
            .finish()
    }
}

impl CollisionMesh {
    pub(super) fn cached_ray_bounds(&self, margins: [f32; 2]) -> Option<Aabb> {
        let cached = self.0.ray_index.get()?;
        if cached.margins != margins {
            return None;
        }
        Some(cached.nodes.as_ref()?.first()?.bounds)
    }

    // cbtDbvt::rayTest visits child 1 first. The first hit at a tied
    // scalar fraction determines the normal at a crease or a vertex.
    pub(in crate::geometry) fn ray_faces(
        &self,
        margins: [f32; 2],
        intersects: impl Fn(Aabb) -> bool,
    ) -> Option<Vec<usize>> {
        if self.faces().len() == 1 {
            return Some(vec![0]);
        }
        let mut remaining = 1 << 24;
        let index = self.0.ray_index.get_or_init(|| RayIndex {
            margins,
            nodes: build(&Faces(self, margins), &mut remaining),
        });
        let temporary;
        let tree = if index.margins == margins {
            index.nodes.as_ref()?
        } else {
            temporary = build(&Faces(self, margins), &mut remaining)?;
            &temporary
        };
        let mut stack = vec![0];
        let mut faces = Vec::new();
        while let Some(i) = stack.pop() {
            if intersects(tree[i].bounds) {
                match tree[i].kind {
                    Kind::Branch(left) => stack.extend([left, left + 1]),
                    Kind::Face(id) => faces.push(id),
                }
            }
        }
        Some(faces)
    }
}

// Each deformable face is a separate Bullet proxy. collideTV visits
// child 1 first. Inserting a leaf splits an existing leaf without changing
// the relative traversal order of any previously inserted faces.
pub(super) fn proxy_ranks(
    mesh: &CollisionMesh,
    margins: [f32; 2],
    remaining: &mut usize,
) -> Option<Vec<usize>> {
    let tree = build(&Faces(mesh, margins), remaining)?;
    let mut ranks = vec![0; mesh.faces().len()];
    let mut stack = vec![0];
    let mut next = 0;
    while let Some(index) = stack.pop() {
        charge(remaining, 1)?;
        match tree[index].kind {
            Kind::Branch(left) => stack.extend([left, left + 1]),
            Kind::Face(id) => {
                ranks[id] = next;
                next += 1;
            }
        }
    }
    Some(ranks)
}

// MycollideTT compares each node pair in A's frame before dispatching
// child pairs in world space. Recompute the tight world bounds from the
// triangle vertices, not the rotated local boxes used for traversal.
pub(super) fn pairs(
    mesh: &impl Leaves,
    other: &impl Leaves,
    frames: [Frame; 2],
    remaining: &mut usize,
) -> Option<Vec<(usize, usize)>> {
    let a = Transform::new(frames[0])?;
    let b = Transform::new(frames[1])?;
    let relative = a.inverse_product(&b);
    charge(remaining, mesh.count() + other.count())?;
    let first = build(mesh, remaining)?;
    let second = build(other, remaining)?;
    let mut stack = vec![(0, 0)];
    let mut ids = Vec::new();
    while let Some((i, j)) = stack.pop() {
        charge(remaining, 1)?;
        let x = first[i];
        let y = second[j];
        if !intersects(x.bounds, transformed(y.bounds, &relative)?) {
            continue;
        }
        match (x.kind, y.kind) {
            // LIFO order is 11, 01, 10, 00 for each pair of branches.
            (Kind::Branch(u), Kind::Branch(v)) => {
                stack.extend([(u, v), (u + 1, v), (u, v + 1), (u + 1, v + 1)]);
            }
            (Kind::Branch(u), Kind::Face(_)) => stack.extend([(u, j), (u + 1, j)]),
            (Kind::Face(_), Kind::Branch(v)) => stack.extend([(i, v), (i, v + 1)]),
            (Kind::Face(u), Kind::Face(v)) => {
                if intersects(mesh.leaf(u, &a)?, other.leaf(v, &b)?) {
                    if ids.len() == CollisionMesh::MAX_ELEMENTS {
                        *remaining = 0;
                        return None;
                    }
                    ids.push((u, v));
                }
            }
        }
    }
    Some(ids)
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
    query_bounds(&Faces(mesh, ma), &a, local, world, remaining)
}

// Both convex primitives and a single triangle query the same local
// child tree, then check the tight world-space bounds of each leaf.
pub(in crate::geometry) fn query_bounds(
    leaves: &impl Leaves,
    a: &Transform,
    local: Aabb,
    world: Aabb,
    remaining: &mut usize,
) -> Option<Vec<usize>> {
    let tree = build(leaves, remaining)?;
    query_tree(&tree, leaves, a, local, world, remaining)
}

// Build each compound's local tree once, then query it for all
// single-triangle proxies in the shared dispatcher's visitation order.
pub(super) struct XyzTree<'a> {
    mesh: &'a CollisionMesh,
    tree: Vec<Node>,
    frame: Transform,
    margins: [f32; 2],
}

impl<'a> XyzTree<'a> {
    pub(super) fn new(
        mesh: &'a CollisionMesh,
        pose: Frame,
        margins: [f32; 2],
        remaining: &mut usize,
    ) -> Option<Self> {
        let frame = Transform::new(pose)?;
        let tree = build(&Faces(mesh, margins), remaining)?;
        Some(Self {
            mesh,
            tree,
            frame,
            margins,
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn children(
        &self,
        other: &CollisionMesh,
        pose: Frame,
        other_margins: [f32; 2],
        j: usize,
        world: Aabb,
        (a, b): (usize, usize),
        swapped: bool,
        previous: &[(usize, super::ContactManifold)],
        mut dispatch: Option<&mut super::xyz_order::Dispatch>,
        remaining: &mut usize,
    ) -> Option<Vec<(usize, Option<usize>)>> {
        let key = |id| {
            if swapped {
                crate::geometry::child_key(0, id)
            } else {
                crate::geometry::child_key(id, 0)
            }
        };
        let ma = self.margins;
        let relative = self.frame.inverse_product(&Transform::new(pose)?);
        let local = face_bounds(other, j, &relative, other_margins)?;
        let ids = query_tree(
            &self.tree,
            &Faces(self.mesh, ma),
            &self.frame,
            local,
            world,
            remaining,
        )?;
        if let Some(d) = &mut dispatch {
            for &id in &ids {
                d.insert((a, b, key(id)))?;
            }
        }
        if previous.is_empty() {
            return Some(ids.into_iter().map(|id| (id, None)).collect());
        }
        slots_for_bounds(
            &Faces(self.mesh, ma),
            &self.frame,
            world,
            ids,
            previous,
            remaining,
            |id| {
                if let Some(d) = &mut dispatch {
                    d.remove((a, b, key(id)));
                }
            },
        )
    }
}

fn query_tree(
    tree: &[Node],
    leaves: &impl Leaves,
    a: &Transform,
    local: Aabb,
    world: Aabb,
    remaining: &mut usize,
) -> Option<Vec<usize>> {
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
                if intersects(world, leaves.leaf(id, a)?) {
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
    slots_for_bounds(
        &Faces(mesh, margins[0]),
        &a,
        world,
        ids,
        previous,
        remaining,
        |_| {},
    )
}

pub(in crate::geometry) fn slots_for_bounds(
    leaves: &impl Leaves,
    frame: &Transform,
    world: Aabb,
    ids: Vec<usize>,
    previous: &[(usize, super::ContactManifold)],
    remaining: &mut usize,
    mut release: impl FnMut(usize),
) -> Option<Vec<(usize, Option<usize>)>> {
    let count = leaves.count();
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
        if !intersects(world, leaves.leaf(id, frame)?) {
            release(id);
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
    fn proxy_order_follows_branch_proximity_and_newer_child_first() {
        // Face 2 splits the branch at face 0. A simple reverse ordering
        // would incorrectly place it before face 1.
        let vertices = [0., 10., 2.]
            .into_iter()
            .flat_map(|x| {
                let p = Vec3::X * x;
                [p, p + Vec3::X, p + Vec3::Y]
            })
            .collect();
        let mesh =
            CollisionMesh::from_nodes(vertices, vec![[0, 1, 2], [3, 4, 5], [6, 7, 8]]).unwrap();
        assert_eq!(proxy_ranks(&mesh, [0., 0.125], &mut 32).unwrap(), [2, 0, 1]);
        assert!(proxy_ranks(&mesh, [0., 0.125], &mut 1).is_none());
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

        // Every child touches the fan center. The two trees branch
        // together at the root and again in the lower subtree.
        assert_eq!(
            pairs(
                &Faces(&floor, [0.; 2]),
                &Faces(&floor, [0.; 2]),
                [Frame::IDENTITY; 2],
                &mut 100
            )
            .unwrap(),
            [
                (1, 1),
                (3, 1),
                (2, 1),
                (0, 1),
                (1, 3),
                (1, 2),
                (1, 0),
                (3, 3),
                (2, 3),
                (3, 2),
                (2, 2),
                (0, 3),
                (0, 2),
                (3, 0),
                (2, 0),
                (0, 0)
            ]
        );
    }

    #[test]
    fn pairs_require_both_local_and_world_overlap() {
        let mesh = CollisionMesh::new(
            TriangleMesh::new(
                vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y],
                vec![[0, 1, 2], [1, 3, 2]],
            )
            .unwrap(),
        )
        .unwrap();
        let rotation = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_4);
        let frame = Frame::new(Vec3::ZERO, rotation);
        let query = |offset| {
            pairs(
                &Faces(&mesh, [0.; 2]),
                &Faces(&mesh, [0.; 2]),
                [frame, Frame::new(rotation.rotate(offset), rotation)],
                &mut 100,
            )
            .unwrap()
        };
        // In the local frame the second square clears both children
        // along X, although the world bounds of the diamonds intersect.
        assert!(query(Vec3::X * 1.25).is_empty());
        // At this diagonal shift all local boxes intersect. Only the
        // upper triangle of A overlaps the lower one of B in world Y.
        assert_eq!(query((Vec3::X + Vec3::Y) * 0.75), [(1, 0)]);
    }

    #[test]
    fn pairs_limit_traversal_and_dense_output() {
        let mesh = CollisionMesh::new(
            TriangleMesh::new(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]; 257]).unwrap(),
        )
        .unwrap();
        for mut budget in [100, 1 << 24] {
            assert!(pairs(
                &Faces(&mesh, [0.; 2]),
                &Faces(&mesh, [0.; 2]),
                [Frame::IDENTITY; 2],
                &mut budget
            )
            .is_none());
            assert_eq!(budget, 0);
        }
    }
}
