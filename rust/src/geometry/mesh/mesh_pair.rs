//! Connected triangle pair tests from ChCollisionAlgorithmsBullet.cpp.
//! Each vertex and undirected edge belongs to its first triangle, with
//! the neighboring triangle's opposite vertex defining the edge's wing.
use super::{checked_frame, patch, Aabb, CollisionMesh, Contact, Frame, Vec3};
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, TAU};

const EDGE_TOL: f64 = 1e-3;

fn edge(a: usize, b: usize) -> [usize; 2] {
    [a.min(b), a.max(b)]
}

struct Wing {
    tangent: Vec3,
    limit: f64,
}

struct Face {
    points: [Vec3; 3],
    normal: Vec3,
    area2: f64,
    owns: [bool; 3],
    wings: [Option<Wing>; 3],
    bounds: Aabb,
}

fn prepare(mesh: &CollisionMesh, vertices: &[Vec3]) -> Option<Vec<Face>> {
    let mut owners = BTreeMap::new();
    for (index, ids) in mesh.faces().iter().enumerate() {
        for i in 0..3 {
            let key = edge(ids[i], ids[(i + 1) % 3]);
            let (first, opposite) = owners.entry(key).or_insert((index, None));
            if *first != index && opposite.is_none() {
                *opposite = Some(ids[(i + 2) % 3]);
            }
        }
    }
    let mut faces = Vec::with_capacity(mesh.faces().len());
    for (index, &ids) in mesh.faces().iter().enumerate() {
        let points = ids.map(|i| vertices[i]);
        let mut bounds = Aabb::default();
        for p in points {
            bounds.include(p);
        }
        let n = (points[1] - points[0]).cross(points[2] - points[0]);
        let area2 = n.norm();
        if !area2.is_normal() {
            return None;
        }
        let normal = n / area2;
        let mut wings = [None, None, None];
        for i in 0..3 {
            let j = (i + 1) % 3;
            let (first, opposite) = owners[&edge(ids[i], ids[j])];
            if first != index {
                continue;
            }
            let tangent = (points[j] - points[i]).cross(normal).normalized();
            let wing = opposite.map_or(-tangent, |id| vertices[id] - points[i]);
            let beta = wing.dot(tangent).atan2(wing.dot(normal)).rem_euclid(TAU);
            if !beta.is_finite() {
                return None;
            }
            let limit = beta - (FRAC_PI_2 + EDGE_TOL);
            if limit > 0. {
                wings[i] = Some(Wing { tangent, limit });
            }
        }
        faces.push(Face {
            points,
            normal,
            area2,
            owns: ids.map(|id| mesh.vertex_faces(id)[0] == index),
            wings,
            bounds,
        });
    }
    Some(faces)
}

impl Face {
    fn contains(&self, p: Vec3) -> bool {
        (0..3).all(|i| {
            let a = self.points[i];
            let b = self.points[(i + 1) % 3];
            let side = (b - a).cross(p - a).dot(self.normal);
            side.is_finite() && side >= -16. * f64::EPSILON * self.area2
        })
    }
}

// cbtPersistentManifold::sortCachedPoints. Favor the widest spread
// of the retained contacts while protecting a strictly deeper point.
// Strict comparisons retain Bullet's first-slot tie break.
fn replacement(cache: &[Contact], new: &Contact) -> usize {
    let mut deepest = None;
    let mut depth = new.depth;
    for (i, old) in cache.iter().enumerate() {
        if old.depth < depth {
            deepest = Some(i);
            depth = old.depth;
        }
    }
    let mut slot = 0;
    let mut score = 0.;
    for (i, [j, k, l]) in [[1, 2, 3], [0, 2, 3], [0, 1, 3], [0, 1, 2]]
        .into_iter()
        .enumerate()
    {
        if Some(i) == deepest {
            continue;
        }
        let area = (new.point_a - cache[j].point_a).cross(cache[l].point_a - cache[k].point_a);
        let squared = area.dot(area);
        if squared > score {
            score = squared;
            slot = i;
        }
    }
    slot
}

struct Contacts {
    radius: f64,
    other_radius: f64,
    cache: Vec<Contact>,
}

impl Contacts {
    fn new(radius: f64, other_radius: f64) -> Self {
        Self {
            radius,
            other_radius,
            cache: Vec::with_capacity(4),
        }
    }

    fn push(&mut self, a: Vec3, b: Vec3, normal: Vec3, distance: f64) -> Option<()> {
        let new = Contact {
            normal,
            point_a: a + normal * self.radius,
            point_b: b - normal * self.other_radius,
            depth: distance - (self.radius + self.other_radius),
            // Default radius of ChCollisionInfo in the Bullet backend.
            effective_radius: 0.1,
        };
        if !new.point_a.is_finite() || !new.point_b.is_finite() || !new.depth.is_finite() {
            return None;
        }

        // cbtPersistentManifold::getCacheEntry compares swept witnesses
        // in local coordinates of A. No merging at a zero threshold.
        let threshold = 0.3 * self.radius.min(self.other_radius);
        let mut nearest = threshold * threshold;
        let mut slot = None;
        for (i, old) in self.cache.iter().enumerate() {
            let delta = old.point_a - new.point_a;
            let squared = delta.dot(delta);
            if squared < nearest {
                nearest = squared;
                slot = Some(i);
            }
        }
        if let Some(i) = slot {
            self.cache[i] = new;
        } else if self.cache.len() == 4 {
            let i = replacement(&self.cache, &new);
            self.cache[i] = new;
        } else {
            self.cache.push(new);
        }
        Some(())
    }

    fn vertex_face(&mut self, source: &Face, target: &Face, flip: bool) -> Option<()> {
        if target.area2 < 1e-10 {
            return Some(());
        }
        for i in 0..3 {
            if !source.owns[i] {
                continue;
            }
            let p = source.points[i];
            let n = target.normal;
            let distance = (p - target.points[0]).dot(n);
            if distance > 0. && distance < self.radius + self.other_radius {
                let plane = p - n * distance;
                if target.contains(plane) {
                    if flip {
                        self.push(plane, p, n, distance)?;
                    } else {
                        self.push(p, plane, -n, distance)?;
                    }
                }
            }
        }
        Some(())
    }

    fn edge_edge(&mut self, a: &Face, b: &Face) -> Option<()> {
        for (i, wa) in a.wings.iter().enumerate() {
            let Some(wa) = wa else { continue };
            let x = a.points[(i + 1) % 3] - a.points[i];
            for (j, wb) in b.wings.iter().enumerate() {
                let Some(wb) = wb else { continue };
                let y = b.points[(j + 1) % 3] - b.points[j];
                let delta = b.points[j] - a.points[i];
                // ClosestLinesPoints with cross products to avoid subtraction
                // of nearly equal squared lengths for near-parallel edges.
                let cross = x.cross(y);
                let denom = cross.dot(cross);
                if denom < 1e-20 {
                    continue;
                }
                if !denom.is_finite() {
                    return None;
                }
                let u = delta.cross(y).dot(cross) / denom;
                let v = delta.cross(x).dot(cross) / denom;
                if !(0. ..=1.).contains(&u) || !(0. ..=1.).contains(&v) {
                    continue;
                }
                let axis = cross / denom.sqrt();
                let signed = delta.dot(axis);
                let distance = signed.abs();
                if distance == 0. || distance >= self.radius + self.other_radius {
                    continue;
                }
                let normal = axis * signed.signum();
                if wa.accepts(normal, a.normal) && wb.accepts(-normal, b.normal) {
                    self.push(a.points[i] + x * u, b.points[j] + y * v, normal, distance)?;
                }
            }
        }
        Some(())
    }
}

impl Wing {
    fn accepts(&self, direction: Vec3, normal: Vec3) -> bool {
        let mut alpha = direction.dot(self.tangent).atan2(direction.dot(normal));
        if alpha < -EDGE_TOL {
            alpha += TAU;
        }
        alpha < self.limit
    }
}

impl CollisionMesh {
    /// Chrono connected triangle contacts with nonnegative sphere sweeps.
    /// Face winding is outward. Only positive gaps strictly below the sum
    /// of sweeps qualify. Two unswept meshes therefore return no contacts.
    /// Returns None on invalid input, over 2^24 face pairs or over 65536 hits.
    pub fn mesh_contacts(
        &self,
        frame: Frame,
        other: &CollisionMesh,
        other_frame: Frame,
        radius: f64,
        other_radius: f64,
    ) -> Option<Vec<Contact>> {
        let frame = checked_frame(frame)?;
        let other_frame = checked_frame(other_frame)?;
        let reach = radius + other_radius;
        if radius < 0. || other_radius < 0. || !reach.is_finite() {
            return None;
        }
        if reach == 0. {
            return Some(Vec::new());
        }
        if self.faces().len().checked_mul(other.faces().len())? > 1 << 24 {
            return None;
        }
        let vertices = patch::local_vertices(other, other_frame, frame)?;
        let first = prepare(self, self.vertices())?;
        let second = prepare(other, &vertices)?;
        let mut pair = Contacts::new(radius, other_radius);
        let mut hits = Vec::new();
        for a in &first {
            let expanded = a.bounds.inflate(Vec3::new(reach, reach, reach));
            for b in &second {
                if expanded.overlaps(b.bounds) {
                    pair.vertex_face(a, b, false)?;
                    pair.vertex_face(b, a, true)?;
                    pair.edge_edge(a, b)?;
                    // Bullet clears the manifold for each triangle pair.
                    // Separate pairs may contribute identical seam contacts.
                    if hits.len() + pair.cache.len() > Self::MAX_ELEMENTS {
                        return None;
                    }
                    for hit in pair.cache.drain(..) {
                        hits.push(patch::to_world(hit, frame)?);
                    }
                }
            }
        }
        Some(hits)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, surface::TriangleMesh};

    const I: Frame = Frame::IDENTITY;
    const D: f64 = 1. / 32.;

    fn triangle(p: [Vec3; 3]) -> CollisionMesh {
        CollisionMesh::new(TriangleMesh::new(p.to_vec(), vec![[0, 1, 2]]).unwrap()).unwrap()
    }

    fn point() -> CollisionMesh {
        triangle([
            Vec3::ZERO,
            (Vec3::X + Vec3::Z) * 0.5,
            (Vec3::Y + Vec3::Z) * 0.5,
        ])
    }

    fn check_pair(a: &CollisionMesh, b: &CollisionMesh) {
        for fa in [
            I,
            Frame::new(
                Vec3::new(3., -4., 7.),
                Quat::from_axis_angle(Vec3::X + Vec3::Y, 1.15),
            ),
        ] {
            let fb = Frame::new(fa.transform_point(Vec3::Z * D), fa.rotation);
            for (flip, hits) in [
                (false, a.mesh_contacts(fa, b, fb, D, D / 2.).unwrap()),
                (true, b.mesh_contacts(fb, a, fa, D / 2., D).unwrap()),
            ] {
                assert_eq!(hits.len(), 1, "{hits:?}");
                let hit = hits[0];
                let normal = fa.rotation.rotate(if flip { -Vec3::Z } else { Vec3::Z });
                assert!((hit.normal - normal).norm() < 1e-12);
                assert!((hit.depth + D / 2.).abs() < 1e-12);
                let (p, q) = if flip {
                    (hit.point_b, hit.point_a)
                } else {
                    (hit.point_a, hit.point_b)
                };
                assert!((p - fa.transform_point(Vec3::Z * D)).norm() < 1e-12);
                assert!((q - fa.transform_point(Vec3::Z * (D / 2.))).norm() < 1e-12);
                assert_eq!(hit.effective_radius, 0.1);
            }
        }
    }

    #[test]
    fn vertex_face_uses_positive_signed_gap() {
        let a = Vec3::new(-2., -2., 0.);
        let b = Vec3::new(2., -2., 0.);
        let c = Vec3::Y * 2.;
        let floor = triangle([a, b, c]);
        check_pair(&floor, &point());
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        assert!(triangle([a, c, b])
            .mesh_contacts(I, &point(), raised, D, D)
            .unwrap()
            .is_empty());
        for (frame, r) in [(I, D), (raised, D / 2.), (raised, 0.)] {
            assert!(floor
                .mesh_contacts(I, &point(), frame, r, r)
                .unwrap()
                .is_empty());
        }
    }

    #[test]
    fn skew_edges_use_convex_wings() {
        let a = triangle([-Vec3::X, Vec3::X, Vec3::Y - Vec3::Z]);
        let b = triangle([-Vec3::Y, Vec3::Y, Vec3::X + Vec3::Z]);
        check_pair(&a, &b);
        // Completing the plane removes the convexity of the candidate edge.
        let flat = CollisionMesh::new(
            TriangleMesh::new(
                vec![-Vec3::X, Vec3::X, Vec3::Y - Vec3::Z, Vec3::Z - Vec3::Y],
                vec![[0, 1, 2], [1, 0, 3]],
            )
            .unwrap(),
        )
        .unwrap();
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        assert!(flat.mesh_contacts(I, &b, raised, D, D).unwrap().is_empty());
        assert!(a.mesh_contacts(I, &b, I, D, D).unwrap().is_empty());
    }

    #[test]
    fn shared_diagonal_has_separate_manifolds() {
        let floor = CollisionMesh::new(
            TriangleMesh::new(
                vec![-Vec3::X, Vec3::X, Vec3::Y, -Vec3::Y],
                vec![[0, 1, 2], [1, 0, 3]],
            )
            .unwrap(),
        )
        .unwrap();
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let hits = floor.mesh_contacts(I, &point(), raised, D, D).unwrap();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].point_a, hits[1].point_a);
        assert_eq!(hits[0].point_b, hits[1].point_b);
    }

    #[test]
    fn cache_merges_nearby_local_a_points_only() {
        let floor = triangle([-Vec3::X, Vec3::X, Vec3::Y]);
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let probe = triangle([
            Vec3::Y * 0.25,
            Vec3::Y * 0.5,
            Vec3::Y * 0.25 + Vec3::X * (D / 4.),
        ]);
        let hits = floor.mesh_contacts(I, &probe, raised, D, D).unwrap();
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].point_a.x, D / 4.);
        assert_eq!(hits[1].point_a.y, 0.5);
        let hits = floor.mesh_contacts(I, &probe, raised, 0., 2. * D).unwrap();
        assert_eq!(hits.len(), 3);
    }

    #[test]
    fn four_slots_protect_deepest_witness_and_spread_points() {
        // Six distinct edge crossings reduce to one four-slot manifold.
        let a = triangle([
            Vec3::new(-2., -1., 0.),
            Vec3::new(2., -1., 0.),
            Vec3::Y * 2.,
        ]);
        let b = triangle([
            Vec3::new(-1.625, 1., 0.),
            Vec3::new(2.125, 1., 0.),
            Vec3::new(0.25, -2., 0.),
        ]);
        let raised = Frame::new(Vec3::Z * D, Quat::IDENTITY);
        let hits = a.mesh_contacts(I, &b, raised, D, D / 2.).unwrap();
        assert_eq!(hits.len(), 4);
        // Reference points in cbtPersistentManifold slot order.
        let expected = [
            (0.875, -1.),
            (-0.375, -1.),
            (2. / 3., 1.),
            (-36. / 31., 8. / 31.),
        ];
        for (hit, (x, y)) in hits.iter().zip(expected) {
            assert!(
                (hit.point_a - Vec3::new(x, y, D)).norm() < 1e-12,
                "{hits:?}"
            );
        }

        // Candidate replacement scores in order are 1, 1, 9, 16.
        // Keeping the last witness when strictly deeper zeros its score.
        for (distance, slot) in [(1., 3), (0.5, 2)] {
            let mut contacts = Contacts::new(1., 1.);
            for p in [Vec3::ZERO, Vec3::X, Vec3::Y] {
                contacts.push(p, p + Vec3::Z, Vec3::Z, 1.).unwrap();
            }
            let corner = Vec3::X + Vec3::Y;
            contacts
                .push(corner, corner + Vec3::Z * distance, Vec3::Z, distance)
                .unwrap();
            let new = Vec3::X * 3. + Vec3::Y;
            contacts.push(new, new + Vec3::Z, Vec3::Z, 1.).unwrap();
            assert_eq!(contacts.cache.len(), 4);
            assert_eq!(contacts.cache[slot].point_a, new + Vec3::Z);
        }
    }

    #[test]
    fn rejects_bad_inputs_and_excess_work() {
        let a = point();
        for r in [-1., f64::NAN, f64::INFINITY, f64::MAX] {
            assert!(a.mesh_contacts(I, &a, I, r, f64::MAX).is_none());
        }
        let invalid = Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..I
        };
        assert!(a.mesh_contacts(I, &a, invalid, 0., 0.).is_none());
        let dense = CollisionMesh::new(
            TriangleMesh::new(a.vertices().to_vec(), vec![[0, 1, 2]; 4097]).unwrap(),
        )
        .unwrap();
        assert!(dense.mesh_contacts(I, &dense, I, D, D).is_none());
        assert!(dense
            .mesh_contacts(I, &dense, I, 0., 0.)
            .unwrap()
            .is_empty());
    }
}
