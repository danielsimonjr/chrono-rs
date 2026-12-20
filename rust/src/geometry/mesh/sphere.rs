//! Two-sided projection as in Bullet's SphereTriangleDetector.cpp, with
//! shared feature ownership for connected meshes (ChCollisionModelBullet.cpp).
use super::{checked_frame, CollisionMesh, Contact, Frame, Vec3};
use std::collections::{BTreeMap, BTreeSet};

// Classify a projection on a feature boundary consistently when terms of
// opposite signs nearly cancel. This tolerance does not expand the sphere.
fn positive(a: Vec3, b: Vec3) -> bool {
    let error = 8.
        * f64::EPSILON
        * (a.x * b.x)
            .abs()
            .max((a.y * b.y).abs())
            .max((a.z * b.z).abs());
    a.dot(b) > error
}

fn edges([a, b, c]: [usize; 3]) -> [[usize; 2]; 3] {
    [[a, b], [b, c], [c, a]]
}

// An interior face has no key. An edge is keyed by its endpoints in
// ascending order, a vertex by its index twice.
pub(super) fn projection(
    vertices: &[Vec3],
    face: [usize; 3],
    p: Vec3,
    n: Vec3,
) -> Option<(Option<[usize; 2]>, Vec3)> {
    let mut inside = true;
    for [i, j] in edges(face) {
        let a = vertices[i];
        let b = vertices[j];
        let u = (b - a).normalized();
        // Use the same endpoint on both sides of a shared edge and avoid
        // subtracting a large along-edge component close to a corner.
        let da = (p - a).dot(u);
        let db = (b - p).dot(u);
        let v = if da < db || (da == db && i < j) {
            p - a
        } else {
            p - b
        };
        if positive(v, n.cross(u)) {
            continue;
        }
        inside = false;
        if positive(p - a, u) && positive(p - b, -u) {
            // The double cross avoids losing a small perpendicular offset
            // to rounding when the center is nearly on a long diagonal.
            let delta = u.cross(v.cross(u)) / u.dot(u);
            return Some((Some([i.min(j), i.max(j)]), delta));
        }
    }
    if inside {
        return Some((None, n * (p - vertices[face[0]]).dot(n)));
    }
    for k in 0..3 {
        let i = face[k];
        let a = vertices[i];
        let v = p - a;
        if !positive(v, (vertices[face[(k + 1) % 3]] - a).normalized())
            && !positive(v, (vertices[face[(k + 2) % 3]] - a).normalized())
        {
            return Some((Some([i, i]), v));
        }
    }
    None
}

enum SphereQuery<'a> {
    Connected,
    Bullet(f64),
    Indexed(&'a mut Vec<(usize, Contact)>),
}

impl CollisionMesh {
    /// Strict sphere penetrations in face order. Each witness is locally
    /// closest on the connected surface. If the center lies exactly on the
    /// surface, use the winding of the first incident triangle.
    pub fn sphere_contacts(&self, frame: Frame, center: Vec3, radius: f64) -> Option<Vec<Contact>> {
        self.sphere_query(frame, center, radius, 0., 0., None)
    }

    /// Connected triangles in Bullet are individual convex children. Its
    /// manifold can contain multiple witnesses at the same shared feature.
    pub(crate) fn sphere_query(
        &self,
        frame: Frame,
        center: Vec3,
        radius: f64,
        sweep: f64,
        margin: f64,
        breaking_threshold: Option<f64>,
    ) -> Option<Vec<Contact>> {
        let query = breaking_threshold.map_or(SphereQuery::Connected, SphereQuery::Bullet);
        self.sphere_hits(frame, center, radius, sweep, margin, query)
    }

    /// World-space shell contacts retain one witness per penetrating face,
    /// even if neighboring faces project to the same edge or vertex.
    pub(crate) fn indexed_sphere_contacts(
        &self,
        center: Vec3,
        radius: f64,
        sweep: f64,
    ) -> Option<Vec<(usize, Contact)>> {
        if sweep < 0. {
            return None;
        }
        let mut hits = Vec::new();
        self.sphere_hits(
            Frame::IDENTITY,
            center,
            radius,
            sweep,
            0.,
            SphereQuery::Indexed(&mut hits),
        )?;
        Some(hits)
    }

    fn sphere_hits(
        &self,
        frame: Frame,
        center: Vec3,
        radius: f64,
        sweep: f64,
        margin: f64,
        mut query: SphereQuery<'_>,
    ) -> Option<Vec<Contact>> {
        let limit = radius + sweep + margin;
        let breaking_threshold = match query {
            SphereQuery::Bullet(extra) => Some(extra),
            _ => None,
        };
        let bullet = breaking_threshold.is_some();
        // Only the narrow phase gets the extra breaking distance. Axial
        // separation beyond the child bounds must still reject the pair.
        let outside_bounds = |d: f64| if bullet { d > limit } else { d >= limit };
        let outside_band = |d: f64| match breaking_threshold {
            Some(extra) => d > limit + extra,
            None => d >= limit,
        };
        if !center.is_finite() || !limit.is_finite() || radius <= 0. {
            return None;
        }
        let frame = checked_frame(frame)?;
        let p = frame.inverse_transform_point(center);
        if !p.is_finite() {
            return None;
        }
        let vertices = self.vertices();
        let mut contacts = Vec::new();
        let mut shared = BTreeMap::new();
        let mut interiors = BTreeSet::new();
        for (id, &face) in self.faces().iter().enumerate() {
            let [a, b, c] = face.map(|i| vertices[i]);
            let outside = |x: f64, y: f64, z: f64, t: f64| {
                outside_bounds(x.min(y).min(z) - t) || outside_bounds(t - x.max(y).max(z))
            };
            if outside(a.x, b.x, c.x, p.x)
                || outside(a.y, b.y, c.y, p.y)
                || outside(a.z, b.z, c.z, p.z)
            {
                continue;
            }
            let n = (b - a).cross(c - a).normalized();
            let height = (p - a).dot(n);
            if !height.is_finite() {
                return None;
            }
            if outside_band(height.abs()) {
                continue;
            }
            let (key, delta) = projection(vertices, face, p, n)?;
            let distance = if key.is_none() {
                height.abs()
            } else {
                delta.norm()
            };
            if !distance.is_finite() {
                return None;
            }
            if outside_band(distance) {
                continue;
            }
            if matches!(query, SphereQuery::Connected) {
                if let Some(feature) = key {
                    let (_, votes, _) =
                        shared
                            .entry(feature)
                            .or_insert((contacts.len(), 0usize, 0usize));
                    *votes += 1;
                    if *votes > 1 {
                        continue;
                    }
                } else {
                    let mut ids = face;
                    ids.sort_unstable();
                    if !interiors.insert(ids) {
                        continue;
                    }
                }
            }
            let local = if key.is_none() {
                if height < 0. {
                    -n
                } else {
                    n
                }
            } else if distance == 0. {
                n
            } else {
                delta / distance
            };
            let normal = frame.rotation.rotate(local).normalized();
            let point_a = center - normal * (distance - sweep);
            let point_b = center - normal * radius;
            if !normal.is_finite() || !point_a.is_finite() || !point_b.is_finite() {
                return None;
            }
            let contact = Contact {
                normal,
                point_a,
                point_b,
                depth: distance - radius - sweep,
                effective_radius: if matches!(query, SphereQuery::Connected) {
                    radius
                } else {
                    0.1
                },
            };
            if let SphereQuery::Indexed(hits) = &mut query {
                if contact.depth < 0. {
                    hits.push((id, contact));
                }
            } else {
                contacts.push(contact);
            }
        }
        if shared.is_empty() {
            return Some(contacts);
        }
        // Keep a shared feature once only if every incident triangle chose
        // it. Otherwise an adjacent triangle offers a closer projection.
        // Count edge incidences in one pass to avoid quadratic fan searches.
        if shared.keys().any(|[i, j]| i != j) {
            for &face in self.faces() {
                for [i, j] in edges(face) {
                    if let Some((_, _, count)) = shared.get_mut(&[i.min(j), i.max(j)]) {
                        *count += 1;
                    }
                }
            }
        }
        for ([i, j], (index, votes, count)) in shared {
            let needed = if i == j {
                self.vertex_faces(i).len()
            } else {
                count
            };
            if votes != needed {
                contacts[index].depth = 0.;
            }
        }
        contacts.retain(|c| c.depth < 0.);
        Some(contacts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, surface::TriangleMesh};

    fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
        CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
    }

    fn triangle() -> CollisionMesh {
        mesh(vec![Vec3::ZERO, Vec3::X, Vec3::Y], vec![[0, 1, 2]])
    }

    fn check(c: &Contact, center: Vec3, radius: f64, point: Vec3, normal: Vec3) {
        assert!((c.point_a - point).norm() < 1e-12, "{c:?}");
        assert!((c.normal - normal).norm() < 1e-12);
        assert!((c.normal.norm() - 1.).abs() < 1e-12);
        assert!((c.point_b - center + normal * radius).norm() < 1e-12);
        assert!(c.depth < 0. && (c.depth + radius - (center - point).norm()).abs() < 1e-12);
        assert!((c.point_b - c.point_a - c.normal * c.depth).norm() < 1e-12);
    }

    #[test]
    fn indexed_swept_sphere_preserves_each_seam_face() {
        let m = mesh(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y, Vec3::Z],
            vec![[0, 1, 4], [0, 1, 2], [2, 1, 3]],
        );
        let center = Vec3::new(0.5, 0.5, 0.1875);
        let hits = m.indexed_sphere_contacts(center, 0.125, 0.125).unwrap();
        assert_eq!(hits.len(), 2);
        for (i, (id, hit)) in hits.iter().enumerate() {
            assert_eq!(*id, i + 1);
            check(hit, center, 0.125, Vec3::new(0.5, 0.5, 0.125), Vec3::Z);
            assert_eq!(hit.effective_radius, 0.1);
        }
        for sweep in [0., 0.0625] {
            assert!(m
                .indexed_sphere_contacts(center, 0.125, sweep)
                .unwrap()
                .is_empty());
        }
        for sweep in [-0.1, f64::NAN, f64::INFINITY] {
            assert!(m.indexed_sphere_contacts(center, 0.125, sweep).is_none());
        }
    }

    #[test]
    fn transformed_face_both_sides_open_edge_and_corner() {
        let m = triangle();
        let f = Frame::new(
            Vec3::new(-5., 1., 2.),
            Quat::from_axis_angle(Vec3::new(3., 4., 1.), 0.72),
        );
        for (a, arm) in [
            (Vec3::new(0.25, 0.25, 0.), Vec3::Z * 0.4),
            (Vec3::new(0.25, 0.25, 0.), Vec3::Z * (-0.4)),
            (Vec3::X * 0.5, Vec3::new(0., -0.3, 0.4)),
            (Vec3::ZERO, Vec3::new(-0.3, -0.4, 0.)),
            (Vec3::new(0.5, 0.5, 0.), Vec3::new(0.25, 0.25, -0.25)),
        ] {
            let center = f.transform_point(a + arm);
            let hits = m.sphere_contacts(f, center, 0.6).unwrap();
            assert_eq!(hits.len(), 1);
            check(
                &hits[0],
                center,
                0.6,
                f.transform_point(a),
                f.rotation.rotate(arm.normalized()),
            );
        }
    }

    #[test]
    fn coplanar_seams_and_fan_only_return_the_surface_projection() {
        let x = Vec3::X;
        let y = Vec3::Y;
        let m = mesh(
            vec![Vec3::ZERO, x + y, y - x, -x - y, x - y],
            vec![[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 1]],
        );
        for a in [Vec3::ZERO, (x + y) * 0.5, x * 0.1, Vec3::new(0.5, 0.49, 0.)] {
            for h in [0., 0.125] {
                let center = a + Vec3::Z * h;
                let hits = m.sphere_contacts(Frame::IDENTITY, center, 0.75).unwrap();
                assert_eq!(hits.len(), 1, "{a:?} {h}");
                check(&hits[0], center, 0.75, a, Vec3::Z);
            }
        }
    }

    #[test]
    fn coincident_faces_and_tiny_diagonal_separation() {
        let m = mesh(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y],
            vec![[0, 1, 2], [2, 1, 0], [2, 1, 3]],
        );
        let p = Vec3::new(0.25, 0.25, -0.1);
        assert_eq!(m.sphere_contacts(Frame::IDENTITY, p, 0.2).unwrap().len(), 1);
        let q = Vec3::new(0.5, 0.5, 1e-20);
        let hits = m.sphere_contacts(Frame::IDENTITY, q, 0.2).unwrap();
        assert_eq!(hits.len(), 1);
        check(&hits[0], q, 0.2, Vec3::new(0.5, 0.5, 0.), Vec3::Z);
    }

    #[test]
    fn crease_has_one_radial_edge_or_two_distinct_face_witnesses() {
        let m = mesh(
            vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
            vec![[0, 1, 2], [1, 0, 3]],
        );
        let a = Vec3::X * 0.25;
        let v = Vec3::new(0., 0.2, 0.25);
        let hits = m.sphere_contacts(Frame::IDENTITY, a - v, 0.4).unwrap();
        assert_eq!(hits.len(), 1);
        check(&hits[0], a - v, 0.4, a, -v.normalized());
        let hits = m.sphere_contacts(Frame::IDENTITY, a + v, 0.4).unwrap();
        assert_eq!(hits.len(), 2);
        check(&hits[0], a + v, 0.4, a + Vec3::Y * v.y, Vec3::Z);
        check(&hits[1], a + v, 0.4, a + Vec3::Z * v.z, Vec3::Y);
        let center = a + Vec3::Y * v.y - Vec3::Z * v.z;
        let hits = m.sphere_contacts(Frame::IDENTITY, center, 0.4).unwrap();
        assert_eq!(hits.len(), 1);
        check(&hits[0], center, 0.4, a + Vec3::Y * v.y, -Vec3::Z);
    }

    #[test]
    fn strict_tangency_empty_and_invalid_queries() {
        let m = triangle();
        for p in [
            Vec3::new(0.2, 0.3, 0.5),
            Vec3::new(0.5, -0.5, 0.),
            Vec3::new(-0.3, -0.4, 0.),
            Vec3::Z,
        ] {
            assert!(m
                .sphere_contacts(Frame::IDENTITY, p, 0.5)
                .unwrap()
                .is_empty());
        }
        for r in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(m.sphere_contacts(Frame::IDENTITY, Vec3::ZERO, r).is_none());
        }
        let bad = Vec3::new(f64::INFINITY, 0., 0.);
        assert!(m.sphere_contacts(Frame::IDENTITY, bad, 1.).is_none());
        assert!(m
            .sphere_contacts(Frame::new(bad, Quat::IDENTITY), Vec3::ZERO, 1.)
            .is_none());
        let zero = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(0., 0., 0., 0.),
        };
        assert!(m.sphere_contacts(zero, Vec3::ZERO, 1.).is_none());
    }
}
