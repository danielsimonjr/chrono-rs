//! Sweep world-space collision bounds on the axis with the widest spread of centers.
//! Rebuild from the validated state each step so edits to shapes, poses and masks
//! take effect immediately. The scratch buffers retain their capacity.

mod mesh_tree;
use crate::geometry::Aabb;
use crate::math::Vec3;
use crate::physics::Body;
pub(crate) use mesh_tree::{MeshTree, TriangleProxies};

#[derive(Clone, Debug)]
struct Interval {
    id: usize,
    family_bit: u16,
    bounds: Aabb,
    scalar_pad: f64,
    breaking: f64,
    min: f64,
    max: f64,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Sweep {
    intervals: Vec<Interval>,
    pub(crate) pairs: Vec<(usize, usize)>,
    pub(crate) mesh_order: Vec<(usize, usize)>,
    pub(crate) dispatch_order: Vec<(usize, usize)>,
    pub(crate) manifold_order: Vec<((usize, usize), u64)>,
    pub(crate) callbacks: Option<Vec<crate::physics::ContactManifold>>,
    /// Dispatcher child keys aligned with detected contacts when a pair has per-shape materials.
    pub(crate) material_children: Vec<u64>,
    trial_manifolds: Vec<((usize, usize), u64)>,
    trial_dispatch: Vec<(usize, usize)>,
    trial_order: Vec<(usize, usize)>,
    trial_removed: Vec<(usize, usize)>,
    pub(crate) mesh_tree: Option<MeshTree>,
    trial_tree: Option<MeshTree>,
}

impl Sweep {
    pub(crate) fn uses_mesh_tree(&self) -> bool {
        self.trial_tree.is_some()
    }

    pub(crate) fn proxy_precedes(&self, a: usize, b: usize) -> bool {
        self.trial_tree
            .as_ref()
            .map_or(a < b, |tree| tree.binding_rank(a) < tree.binding_rank(b))
    }

    /// Collect pairs as (higher ID, lower ID) independently of the chosen sweep axis.
    /// Single-triangle scalar mesh contacts retain broadphase pair order.
    pub(crate) fn try_candidates(
        &mut self,
        bodies: &[Body],
        nsc: bool,
        bullet: bool,
        per_triangle: bool,
        scalar: bool,
    ) -> Option<&Self> {
        self.intervals.clear();
        self.pairs.clear();
        self.trial_order.clear();
        self.trial_removed.clear();
        self.trial_dispatch.clear();
        self.trial_manifolds.clear();
        self.trial_tree = None;
        let use_tree = scalar && bullet && MeshTree::supports(bodies);
        // The breaking distance can retain a rounded contact, but it
        // cannot create a proxy across separated axis-aligned bounds.
        let tree_pair = |a: &Body, b: &Body| {
            MeshTree::direct_pair(a, b)
                || MeshTree::rounded(a)
                || MeshTree::rounded(b)
                || MeshTree::face_pair(a, b)
                || MeshTree::listed(a)
                || MeshTree::listed(b)
        };
        let mut bounds = Aabb::default();
        let mut vertices_left = 1usize << 24;
        for (id, body) in bodies.iter().enumerate() {
            let Some(family_bit) = 1u16.checked_shl(u32::from(body.family)) else {
                continue;
            };
            if body.partners() == 0 && !use_tree {
                continue;
            }
            let envelope = body.active_envelope(nsc);
            let (aabb, center) = if let Some(shapes) = &body.shapes {
                vertices_left = vertices_left.checked_sub(shapes.len())?;
                (
                    MeshTree::bounds(body, nsc)?,
                    body.collision_frame().position,
                )
            } else if let Some(mesh) = &body.mesh {
                vertices_left = vertices_left.checked_sub(mesh.vertices().len())?;
                // The tree still computes this proxy's bounds. Charge it
                // without adding an interval that cannot produce hits.
                if body.partners() == 0 {
                    continue;
                }
                let frame = body.collision_frame();
                let mut bounds = mesh.bounds(frame)?;
                // Keep a conservative world-space envelope for rotated
                // geometry. The narrow phase checks the physical sweep.
                let r = body.mesh_sweep_radius + 3_f64.sqrt() * envelope;
                let margin = Vec3::new(r, r, r);
                bounds.min -= margin;
                bounds.max += margin;
                if !bounds.min.is_finite() || !bounds.max.is_finite() {
                    return None;
                }
                (bounds, frame.position)
            } else if let Some((shape, frame)) = body.primitive() {
                // Bullet tests a cylinder's rotated enclosing box. A tighter
                // analytic bound can discard empty child slots too early.
                let bounds = if use_tree {
                    MeshTree::bounds(body, nsc)?
                } else {
                    shape.expanded(envelope)?.bounds(frame)
                };
                if !bounds.min.is_finite() || !bounds.max.is_finite() {
                    return None;
                }
                (bounds, frame.position)
            } else {
                continue;
            };
            bounds.include(center);
            // A rotated f64 support can fall just outside the mesh even
            // when the f32 transforms and margin arithmetic yield overlap.
            // Widen the sweep only for candidates of the scalar query.
            let (scalar_pad, breaking) = if scalar {
                let scale = aabb.min.norm().max(aabb.max.norm()).max(center.norm());
                // The scalar detector accepts contacts beyond the outer
                // envelope, up to the smaller of the two breaking distances.
                let breaking = if MeshTree::rounded(body) {
                    // Rounded pairs use retained tree proxies when available.
                    // In the fallback sweep only allow for scalar roundoff.
                    0.
                } else {
                    0.3 * (body.scalar_margin() as f32 + envelope as f32)
                };
                (16. * f64::from(f32::EPSILON) * scale, f64::from(breaking))
            } else {
                (0., 0.)
            };
            self.intervals.push(Interval {
                breaking,
                scalar_pad,
                id,
                family_bit,
                bounds: aabb,
                min: 0.0,
                max: 0.0,
            });
        }
        if self.intervals.len() < 2 && !use_tree {
            return Some(self);
        }
        let triangle = |id: usize| {
            bodies[id]
                .mesh
                .as_ref()
                .is_some_and(|m| m.faces().len() == 1)
        };
        let track = scalar
            && bullet
            && self
                .intervals
                .iter()
                .filter(|i| bodies[i.id].fixed && triangle(i.id))
                .nth(1)
                .is_some();
        // Bullet's default contact threshold plus the dynamic tree proxy
        // margin. This expands the order cache only, never the physical hits.
        const PROXY_PAD: f64 = 0.004 + 0.05;
        let mut proxies = Vec::new();
        let span = bounds.size();
        let project: fn(Vec3) -> f64 = if span.x >= span.y && span.x >= span.z {
            |p| p.x
        } else if span.y >= span.z {
            |p| p.y
        } else {
            |p| p.z
        };
        for interval in &mut self.intervals {
            // Half the sum bounds the minimum used by the pair test.
            let mut pad = interval.scalar_pad + 0.5 * interval.breaking;
            if track && !use_tree && triangle(interval.id) {
                pad = pad.max(PROXY_PAD);
            }
            interval.min = project(interval.bounds.min) - pad;
            interval.max = project(interval.bounds.max) + pad;
        }
        self.intervals
            .sort_unstable_by(|a, b| a.min.total_cmp(&b.min));

        for (i, first) in self.intervals.iter().enumerate() {
            let a = &bodies[first.id];
            for second in &self.intervals[i + 1..] {
                if second.min > first.max {
                    break;
                }
                let b = &bodies[second.id];
                // ChCollisionModel requires each mask to admit the other family.
                if a.partners() & second.family_bit == 0 || b.partners() & first.family_bit == 0 {
                    continue;
                }
                // Direct convex manifolds follow the tree's persistent
                // proxies, including empty and fixed slots.
                if use_tree && tree_pair(a, b) {
                    continue;
                }
                // Compound algorithms own child manifolds before either
                // body becomes active. Single faces need only a proxy slot.
                if a.fixed
                    && b.fixed
                    && (!use_tree
                        || (MeshTree::order_faces(a) == 1 && MeshTree::order_faces(b) == 1))
                {
                    continue;
                }
                // Bullet sphere contacts can include the outer boundary.
                // Leave the public asymmetric overlap convention unchanged.
                let x = first.bounds;
                let y = second.bounds;
                let scalar_pair = scalar && (a.mesh.is_some() || b.mesh.is_some());
                let overlaps = if scalar_pair && MeshTree::face_pair(a, b)
                    || MeshTree::listed(a)
                    || MeshTree::listed(b)
                {
                    // Without the tree, a one-face mesh pair is created as on
                    // Bullet's first pass, from the exact proxy bounds.
                    mesh_tree::intersects(MeshTree::bounds(a, nsc)?, MeshTree::bounds(b, nsc)?)
                } else if scalar_pair
                    || bullet
                    || nsc && per_triangle && a.mesh.is_some() != b.mesh.is_some()
                    || nsc && (a.collision_envelope > 0.0 || b.collision_envelope > 0.0)
                {
                    let pad = if scalar_pair {
                        first.scalar_pad + second.scalar_pad + first.breaking.min(second.breaking)
                    } else {
                        0.
                    };
                    x.min.x <= y.max.x + pad
                        && y.min.x <= x.max.x + pad
                        && x.min.y <= y.max.y + pad
                        && y.min.y <= x.max.y + pad
                        && x.min.z <= y.max.z + pad
                        && y.min.z <= x.max.z + pad
                } else {
                    x.overlaps(y)
                };
                if track
                    && !use_tree
                    && a.fixed != b.fixed
                    && triangle(first.id)
                    && triangle(second.id)
                {
                    let pad = Vec3::new(PROXY_PAD, PROXY_PAD, PROXY_PAD);
                    if overlaps || x.inflate(pad).overlaps(y.inflate(pad)) {
                        let (moving, fixed) = if a.fixed {
                            (second.id, first.id)
                        } else {
                            (first.id, second.id)
                        };
                        // cbtDbvt::Proximity compares the L1 distances of box centers.
                        let delta = x.center() - y.center();
                        let distance = delta.x.abs() + delta.y.abs() + delta.z.abs();
                        proxies.push((moving, fixed, distance, overlaps));
                    }
                }
                if overlaps {
                    self.pairs
                        .push((first.id.max(second.id), first.id.min(second.id)));
                }
            }
        }
        self.pairs.sort_unstable();
        if use_tree {
            let tree = MeshTree::advance(
                self.mesh_tree.as_ref(),
                bodies,
                &self.mesh_order,
                &mut self.trial_order,
                &mut self.trial_removed,
                nsc,
                None,
            )?;
            self.pairs.extend(
                tree.retained_pairs(bodies, &self.trial_order)
                    .filter(|&(a, b)| tree_pair(&bodies[a], &bodies[b]))
                    .map(|(a, b)| (a.max(b), a.min(b))),
            );
            self.trial_tree = Some(tree);
            let ranks: std::collections::BTreeMap<_, _> = self
                .trial_order
                .iter()
                .copied()
                .enumerate()
                .map(|(slot, pair)| (pair, slot))
                .collect();
            self.pairs.sort_by_key(|&(a, b)| {
                let key = if bodies[a].fixed { (b, a) } else { (a, b) };
                ranks.get(&key).copied().unwrap_or(usize::MAX)
            });
        } else if !proxies.is_empty() {
            self.order_mesh_pairs(&mut proxies)?;
        }
        Some(self)
    }

    // Keep surviving proxies ahead of new ones, including those that
    // temporarily report no hits. Only exchange slots of the same moving
    // body, so unrelated candidates keep their original sweep order.
    fn order_mesh_pairs(&mut self, proxies: &mut [(usize, usize, f64, bool)]) -> Option<()> {
        let ranks: std::collections::BTreeMap<_, _> = self
            .mesh_order
            .iter()
            .copied()
            .enumerate()
            .map(|(rank, pair)| (pair, rank))
            .collect();
        let key = |&(moving, fixed, distance, _): &(usize, usize, f64, bool)| {
            // Equal proximity selects the newer leaf if the moving
            // triangle was inserted last, otherwise use insertion order.
            let tie = if fixed < moving {
                moving - 1 - fixed
            } else {
                fixed
            };
            (
                *ranks.get(&(moving, fixed)).unwrap_or(&usize::MAX),
                distance.to_bits(),
                tie,
            )
        };
        proxies.sort_by_cached_key(|p| (p.0, key(p)));
        // Resolve every slot before mutating the sorted candidate list.
        let mut slots = Vec::new();
        let mut ordered = Vec::new();
        for group in proxies.chunk_by(|a, b| a.0 == b.0) {
            let start = slots.len();
            for &(moving, fixed, _, active) in group {
                self.trial_order.push((moving, fixed));
                if active && group.len() > 1 {
                    let pair = (moving.max(fixed), moving.min(fixed));
                    slots.push(self.pairs.binary_search(&pair).ok()?);
                    ordered.push(pair);
                }
            }
            slots[start..].sort_unstable();
        }
        for (slot, pair) in slots.into_iter().zip(ordered) {
            self.pairs[slot] = pair;
        }
        Some(())
    }

    // The global dispatcher can interleave faces of a compound with
    // another body pair. A slot exists even if it reports no witnesses.
    pub(crate) fn order_manifolds(
        &mut self,
        bodies: &[Body],
        hits: &mut [crate::physics::Hit],
        children: &mut [u64],
        previous: &std::collections::BTreeMap<(usize, usize), crate::geometry::ChildHistory>,
        active: &std::collections::BTreeMap<(usize, usize), crate::geometry::ChildHistory>,
    ) {
        use std::collections::{BTreeMap, BTreeSet};
        let compound = |id: usize| bodies[id].has_child_slots();
        let Some(tree) = &self.trial_tree else {
            return;
        };
        if !(0..bodies.len()).any(compound) {
            return;
        }
        let slots = &mut self.trial_manifolds;
        let key = |&(a, b): &(usize, usize)| MeshTree::pair_key(bodies, a, b);
        slots.extend(
            self.manifold_order
                .iter()
                .map(|(pair, id)| (key(pair), *id)),
        );
        let mut indices: BTreeMap<_, _> = slots
            .iter()
            .copied()
            .enumerate()
            .map(|(i, slot)| (slot, i))
            .collect();
        let mut stale: BTreeSet<_> = indices.keys().copied().collect();
        // Older MD01 checkpoints store only body-pair order. Expand
        // surviving pairs in that order before adding newly active pairs.
        // Fixed pairs occupy dispatcher slots even though the contact
        // container suppresses their hits. Merge them in proxy order.
        let order = || tree.retained_pairs(bodies, &self.trial_order);
        let proxies: BTreeSet<_> = order().collect();
        let removed: BTreeSet<_> = self.trial_removed.iter().copied().collect();
        let dispatch = self
            .dispatch_order
            .iter()
            .map(key)
            .filter(|p| !removed.contains(p));
        let legacy = dispatch
            .clone()
            .filter(|p| self.manifold_order.is_empty() && proxies.contains(p));
        let retired = dispatch.filter(|p| !proxies.contains(p));
        // Finish releasing each pair before dispatching the next one.
        // A rebound pair may be rediscovered immediately. Release its
        // previous children before allocating any replacement slots.
        let releases = self
            .trial_removed
            .iter()
            .copied()
            .chain(retired)
            .map(|p| (p, false));
        let allocations = legacy.chain(order()).map(|p| (p, true));
        for (pair @ (a, b), allocate_pair) in releases.chain(allocations) {
            if allocate_pair {
                let mut allocate = |id| {
                    let slot = (pair, id);
                    stale.remove(&slot);
                    indices.entry(slot).or_insert_with(|| {
                        slots.push(slot);
                        slots.len() - 1
                    });
                };
                if !(compound(a) || compound(b)) {
                    allocate(0);
                } else if let Some(history) = active.get(&(a.min(b), a.max(b))) {
                    history.child_ids().for_each(allocate);
                }
            }
            // Compound pairs release stale slots in prior child-cache
            // order. Against a single triangle, release in face ID order.
            // Bullet fills each vacancy with the last global manifold.
            let mut release = |slot| {
                if let Some(i) = indices.remove(&slot) {
                    slots.swap_remove(i);
                    if let Some(&moved) = slots.get(i) {
                        indices.insert(moved, i);
                    }
                }
            };
            if let Some(history) = previous.get(&(a.min(b), a.max(b))) {
                if history.single.is_empty() {
                    for id in history.child_ids() {
                        if stale.remove(&(pair, id)) {
                            release((pair, id));
                        }
                    }
                }
            }
            while let Some(&slot) = stale.range((pair, 0)..=(pair, u64::MAX)).next() {
                stale.remove(&slot);
                release(slot);
            }
        }
        let mut seen = BTreeSet::new();
        self.trial_dispatch.extend(
            slots
                .iter()
                .map(|&(pair, _)| pair)
                .filter(|&p| seen.insert(p)),
        );
        // A single pair already emits its children in local cache order.
        // Keep its slots for later insertions without globally sorting.
        if tree.leaf_count() >= 3 && hits.len() > 1 {
            let mut ranked: Vec<_> = hits
                .iter()
                .copied()
                .enumerate()
                .map(|(i, h)| {
                    // Primitive contacts always expose the mesh first,
                    // even when the moving primitive has the higher ID.
                    let pair = MeshTree::pair_key(bodies, h.a, h.b);
                    let id = children.get(i).copied().unwrap_or(0);
                    (
                        indices.get(&(pair, id)).copied().unwrap_or(usize::MAX),
                        h,
                        id,
                    )
                })
                .collect();
            ranked.sort_by_key(|&(rank, _, _)| rank);
            for (i, (hit, (_, ordered, id))) in hits.iter_mut().zip(ranked).enumerate() {
                if let Some(entry) = children.get_mut(i) {
                    *entry = id;
                }
                *hit = ordered;
            }
        }
    }

    pub(crate) fn visit_slots(&self, bodies: &[Body], mut visit: impl FnMut(usize, usize, u64)) {
        if let Some(tree) = &self.trial_tree {
            if bodies
                .iter()
                .any(|b| b.mesh.as_ref().is_some_and(|m| m.faces().len() > 1))
            {
                for &((a, b), child) in &self.trial_manifolds {
                    visit(a, b, child);
                }
            } else {
                for (a, b) in tree.retained_pairs(bodies, &self.trial_order) {
                    visit(a, b, 0);
                }
            }
        }
    }

    pub(crate) fn commit_order(&mut self) {
        std::mem::swap(&mut self.manifold_order, &mut self.trial_manifolds);
        std::mem::swap(&mut self.dispatch_order, &mut self.trial_dispatch);
        std::mem::swap(&mut self.mesh_tree, &mut self.trial_tree);
        std::mem::swap(&mut self.mesh_order, &mut self.trial_order);
    }

    #[cfg(test)]
    fn candidates(&mut self, bodies: &[Body]) -> &[(usize, usize)] {
        &self
            .try_candidates(bodies, false, false, false, false)
            .unwrap()
            .pairs
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::sphere_sphere;

    fn brute_force(bodies: &[Body]) -> Vec<(usize, usize)> {
        let mut pairs = Vec::new();
        for (i, a) in bodies.iter().enumerate() {
            for (j, b) in bodies[..i].iter().enumerate() {
                if !(a.fixed && b.fixed)
                    && a.mask.checked_shr(b.family.into()).unwrap_or(0) & 1 != 0
                    && b.mask.checked_shr(a.family.into()).unwrap_or(0) & 1 != 0
                    && sphere_sphere(a.position, a.radius, b.position, b.radius, 0.0).is_some()
                {
                    pairs.push((i, j));
                }
            }
        }
        pairs
    }

    #[test]
    fn matches_brute_force_across_axes_and_edits() {
        let mut sweep = Sweep::default();
        let mut bodies = Vec::new();
        for i in 0..128 {
            let mut b = Body::new(1.0, Vec3::ZERO).unwrap();
            b.radius = (i % 7) as f64 / 2.0;
            b.fixed = i % 3 == 0;
            bodies.push(b);
        }
        for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
            for (i, body) in bodies.iter_mut().enumerate() {
                body.position = Vec3::new((i % 5) as f64, (i % 7) as f64, (i % 11) as f64)
                    - axis * ((i * 43) % 19) as f64;
                body.fixed = !body.fixed;
                body.family = ((i + 1) % 16) as u8;
                body.mask = 0xb79fu16.rotate_left(i as u32);
            }
            let pairs = sweep.candidates(&bodies);
            let actual: Vec<_> = pairs
                .iter()
                .copied()
                .filter(|&(i, j)| {
                    let (a, b) = (&bodies[i], &bodies[j]);
                    assert!(a.radius > 0.0 && b.radius > 0.0 && !(a.fixed && b.fixed));
                    sphere_sphere(a.position, a.radius, b.position, b.radius, 0.0).is_some()
                })
                .collect();
            let expected = brute_force(&bodies);
            assert!(!expected.is_empty());
            assert_eq!(actual, expected);
        }
        for body in &mut bodies {
            body.radius = 0.0;
        }
        assert!(sweep.candidates(&bodies).is_empty());
    }

    #[test]
    fn sparse_column_with_a_large_fixed_sphere() {
        let mut bodies: Vec<_> = (0..4096)
            .map(|i| {
                let mut b = Body::new(1.0, Vec3::Z * (i as f64 * 3.0)).unwrap();
                b.radius = 1.0;
                b
            })
            .collect();
        let mut sweep = Sweep::default();
        assert!(sweep.candidates(&bodies).is_empty());
        bodies[0].fixed = true;
        bodies[0].radius = 10.0;
        bodies[1].radius = 0.0;
        bodies[2].fixed = true;
        assert_eq!(sweep.candidates(&bodies), &[(3, 0)]);
    }

    #[test]
    fn rebuilds_bounds_after_box_rotation_and_includes_box_pairs() {
        let mut box_body = Body::cuboid(1., Vec3::ZERO, Vec3::new(8., 0.2, 0.2)).unwrap();
        let mut ball = Body::new(1., Vec3::Y * 3.).unwrap();
        ball.radius = 0.5;
        let mut sweep = Sweep::default();
        assert_eq!(
            sweep.candidates(&[box_body.clone(), box_body.clone(), ball.clone()]),
            &[(1, 0)]
        );
        box_body.orientation =
            crate::math::Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        assert_eq!(
            sweep.candidates(&[box_body.clone(), box_body, ball]),
            &[(1, 0), (2, 0), (2, 1)]
        );
    }

    #[test]
    fn short_disk_rotates_its_wide_dimension_into_the_sweep() {
        let disk = Body::cylinder(1., Vec3::ZERO, 0.12, 0.123).unwrap();
        let mut ball = Body::new(1., Vec3::Z * 0.13).unwrap();
        ball.radius = 0.02;
        let mut bodies = [disk, ball];
        let mut sweep = Sweep::default();
        assert!(sweep.candidates(&bodies).is_empty());
        bodies[0].orientation =
            crate::math::Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
        assert_eq!(sweep.candidates(&bodies), &[(1, 0)]);
        bodies[0].family = 4;
        bodies[1].mask = !(1 << 4);
        assert!(sweep.candidates(&bodies).is_empty());
    }

    #[test]
    fn mixed_shapes_require_mutual_masks_and_follow_family_edits() {
        let mut ball = Body::new(1., Vec3::ZERO).unwrap();
        ball.radius = 1.;
        let block = Body::cuboid(1., Vec3::X * 0.5, Vec3::new(2., 2., 2.)).unwrap();
        let cap = Body::capsule(1., -Vec3::X * 0.5, 1., 1.).unwrap();
        let mut bodies = [ball, block, cap];
        let mut sweep = Sweep::default();
        assert_eq!(sweep.candidates(&bodies), &[(1, 0), (2, 0), (2, 1)]);

        bodies[1].family = 15;
        bodies[2].family = 3;
        bodies[0].mask = 1 << 15;
        // Sphere admits the box but not the capsule. Both still admit it.
        assert_eq!(sweep.candidates(&bodies), &[(1, 0), (2, 1)]);
        bodies[1].mask = 1 << 3;
        assert_eq!(sweep.candidates(&bodies), &[(2, 1)]);
        bodies[2].mask = 1 << 15;
        bodies[2].family = 0;
        assert!(sweep.candidates(&bodies).is_empty());
        bodies[1].mask = 1;
        assert_eq!(sweep.candidates(&bodies), &[(1, 0), (2, 1)]);
        bodies[1].mask = 0;
        assert!(sweep.candidates(&bodies).is_empty());
    }

    #[test]
    fn family_fifteen_can_collide_with_itself_and_invalid_ids_are_skipped() {
        let mut ball = Body::new(1., Vec3::ZERO).unwrap();
        ball.radius = 1.;
        ball.family = 15;
        ball.mask = 0x8000;
        let mut bodies = [ball.clone(), ball];
        let mut sweep = Sweep::default();
        assert_eq!(sweep.candidates(&bodies), &[(1, 0)]);
        bodies[0].mask = u16::MAX;
        for family in [16, 31, u8::MAX] {
            bodies[1].family = family;
            assert!(sweep.candidates(&bodies).is_empty());
        }
    }
}
