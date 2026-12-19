//! Two-sided triangle sheets against an oriented box. All clipping is in
//! box space. Only triangles actually crossing the box can supply witnesses.
use super::{checked_frame, CollisionMesh, Contact, Cuboid, Frame, Vec3};
use crate::geometry::EDGE_RADIUS;

const AXES: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

fn clip(points: &[Vec3], distance: impl Fn(Vec3) -> f64) -> Option<Vec<Vec3>> {
    let mut out = Vec::with_capacity(points.len() + 1);
    let Some(&last) = points.last() else {
        return Some(out);
    };
    let mut prev = last;
    let mut a = distance(prev);
    for &point in points {
        let b = distance(point);
        if !b.is_finite() {
            return None;
        }
        if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
            let cut = prev + (point - prev) * (a / (a - b));
            if !cut.is_finite() || !(a - b).is_finite() {
                return None;
            }
            out.push(cut);
        }
        if b <= 0. {
            out.push(point);
        }
        prev = point;
        a = b;
    }
    Some(out)
}

struct Hit {
    plane: Vec3,
    triangle: [Vec3; 3],
}

fn intersect(triangle: [Vec3; 3], h: Vec3, tol: f64) -> Option<Option<Hit>> {
    // The clipped polygon must have a point strictly inside every half-space.
    // Convexity then places its centroid in the open box.
    for axis in AXES {
        for side in [axis, -axis] {
            if triangle.iter().all(|p| side.dot(*p) >= axis.dot(h) - tol) {
                return Some(None);
            }
        }
    }
    let mut polygon = triangle.to_vec();
    for axis in AXES {
        for side in [axis, -axis] {
            polygon = clip(&polygon, |p| side.dot(p) - axis.dot(h))?;
            if polygon.len() < 3 {
                return Some(None);
            }
        }
    }
    for axis in AXES {
        for side in [axis, -axis] {
            if polygon.iter().all(|p| side.dot(*p) >= axis.dot(h) - tol) {
                return Some(None);
            }
        }
    }
    let [a, b, c] = triangle;
    let cross = (b - a).cross(c - a);
    if !cross.is_finite() || !cross.norm().is_normal() {
        return None;
    }
    Some(Some(Hit {
        plane: cross.normalized(),
        triangle,
    }))
}

// Order the outer edges of a patch in its own plane. These edges define
// candidate separating axes only. We never fill gaps with the convex hull.
fn hull(mut points: Vec<Vec3>, plane: Vec3, budget: &mut usize) -> Option<Vec<Vec3>> {
    let seed = if plane.x.abs() < 0.8 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let u = plane.cross(seed).normalized();
    let v = plane.cross(u);
    let mut comparisons = 0;
    points.sort_unstable_by(|a, b| {
        comparisons += 1;
        a.dot(u)
            .total_cmp(&b.dot(u))
            .then_with(|| a.dot(v).total_cmp(&b.dot(v)))
    });
    *budget = budget.checked_sub(comparisons)?;
    let mut chain: Vec<Vec3> = Vec::new();
    for _ in 0..2 {
        let start = chain.len();
        for &p in &points {
            while chain.len() >= start + 2 {
                let b = chain[chain.len() - 1];
                let a = chain[chain.len() - 2];
                let turn = (b - a).cross(p - a).dot(plane);
                if !turn.is_finite() {
                    return None;
                }
                if turn > 0. {
                    break;
                }
                chain.pop();
            }
            chain.push(p);
        }
        chain.pop();
        points.reverse();
    }
    (chain.len() >= 3).then_some(chain)
}

// Minimum translation of the box away from this sheet. For a single
// triangle these are the usual 13 SAT axes. For a planar patch dropping
// internal edges prevents spurious lateral normals at triangulation seams.
fn separating_normal(points: &[Vec3], plane: Vec3, h: Vec3, tol: f64) -> Option<Vec3> {
    let mut best = f64::INFINITY;
    let mut normal = plane;
    let mut consider = |n: Vec3, projection: f64| -> Option<()> {
        let radius = h.x * n.x.abs() + h.y * n.y.abs() + h.z * n.z.abs();
        let depth = projection + radius;
        if !depth.is_finite() {
            return None;
        }
        if depth + tol < best {
            best = depth;
            normal = n;
        }
        Some(())
    };
    let distance = plane.dot(points[0]);
    consider(if distance > 0. { -plane } else { plane }, -distance.abs())?;
    for axis in AXES {
        for side in [axis, -axis] {
            consider(
                side,
                points
                    .iter()
                    .map(|p| side.dot(*p))
                    .fold(f64::NEG_INFINITY, f64::max),
            )?;
        }
    }
    for (i, &p) in points.iter().enumerate() {
        let edge = (points[(i + 1) % points.len()] - p).normalized();
        let inward = plane.cross(edge);
        for axis in AXES {
            let cross = edge.cross(axis);
            if cross.norm() <= 1e-12 {
                continue;
            }
            let mut n = cross.normalized();
            if n.dot(inward) > 0. {
                n = -n;
            }
            consider(n, n.dot(p))?;
        }
    }
    Some(normal)
}

// Project the original triangle along -normal onto each incident box
// face and clip against that face's four sides. In a deep overlap the SAT
// witness can lie beyond the opposite side of a thin box. Clipping only
// the initial intersection polygon would underestimate this penetration.
fn witnesses(
    triangle: &[Vec3; 3],
    normal: Vec3,
    h: Vec3,
    tol: f64,
    out: &mut Vec<Contact>,
) -> Option<()> {
    for axis in AXES {
        let rate = axis.dot(normal).abs();
        if rate < 1e-12 {
            continue;
        }
        let offset = |p: Vec3| axis.dot(h) + axis.dot(p) * axis.dot(normal).signum();
        let mut region = clip(triangle, |p| -offset(p))?;
        for other in AXES {
            if other != axis {
                for side in [other, -other] {
                    region = clip(&region, |p| {
                        (side.dot(p) - other.dot(h)) * rate - side.dot(normal) * offset(p)
                    })?;
                }
            }
        }
        for point_a in region {
            let depth = -offset(point_a) / rate;
            if !depth.is_finite() {
                return None;
            }
            if depth < -tol {
                let point_b = point_a + normal * depth;
                // At nearly parallel faces the intersection can be poorly
                // conditioned. Keep only witnesses on the finite box.
                if point_b.is_finite()
                    && AXES.iter().all(|a| a.dot(point_b).abs() <= a.dot(h) + tol)
                {
                    out.push(Contact {
                        normal,
                        point_a,
                        point_b,
                        depth,
                        effective_radius: EDGE_RADIUS,
                    });
                }
            }
        }
    }
    Some(())
}

// Keep a deepest contact, then maximize span, triangle area, and additional
// area. This also removes duplicate witnesses from shared edges and corners.
fn reduce(points: &[Contact], tol: f64) -> Vec<Contact> {
    let mut chosen: Vec<Contact> = Vec::with_capacity(4);
    let deepest = points.iter().map(|c| c.depth).fold(f64::INFINITY, f64::min);
    while chosen.len() < 4 {
        let mut best = None;
        let mut score = match chosen.as_slice() {
            [a, b, ..] => tol * (a.point_a - b.point_a).norm(),
            _ => 0.,
        };
        for &c in points {
            let p = c.point_a;
            if chosen.iter().any(|a| (p - a.point_a).norm() <= tol) {
                continue;
            }
            let area = |a: &Contact, b: &Contact| (p - a.point_a).cross(p - b.point_a).norm();
            let value = match chosen.as_slice() {
                [] if c.depth > deepest + tol => continue,
                [] => p.norm() + tol,
                [a] => (p - a.point_a).norm(),
                [a, b] => area(a, b),
                [a, b, d] => {
                    area(a, b) + area(a, d) + area(d, b)
                        - (b.point_a - a.point_a).cross(d.point_a - a.point_a).norm()
                }
                _ => unreachable!(),
            };
            if value > score {
                best = Some(c);
                score = value;
            }
        }
        let Some(next) = best else { break };
        chosen.push(next);
    }
    chosen
}

impl CollisionMesh {
    /// Contacts with a solid box from either side of the triangle surface.
    /// Adjacent coplanar hits share a translation axis and up to four
    /// witnesses. Nonconvex patches use their hull only to select the axis.
    /// Invalid transforms or excessive adjacency/sorting work return None.
    pub fn box_contacts(
        &self,
        frame: Frame,
        box_frame: Frame,
        cuboid: Cuboid,
    ) -> Option<Vec<Contact>> {
        let frame = checked_frame(frame)?;
        let box_frame = checked_frame(box_frame)?;
        let h = cuboid.lengths() * 0.5;
        let tol = h.norm() * 128. * f64::EPSILON;
        if !tol.is_normal() {
            return None;
        }
        let rotation = box_frame.rotation.conjugate();
        let center = frame.position - box_frame.position;
        let vertices: Vec<_> = self
            .vertices()
            .iter()
            .map(|&v| rotation.rotate(center + frame.rotation.rotate(v)))
            .collect();
        if !vertices.iter().all(|v| v.is_finite()) {
            return None;
        }
        let mut hits: Vec<_> = self
            .faces()
            .iter()
            .map(|face| intersect(face.map(|i| vertices[i]), h, tol))
            .collect::<Option<_>>()?;
        let mut out = Vec::new();
        let mut visited = vec![usize::MAX; vertices.len()];
        let mut budget: usize = 1 << 22;
        for start in 0..hits.len() {
            let Some(first) = hits[start].take() else {
                continue;
            };
            let plane = first.plane;
            let mut patch = vec![(start, first)];
            let mut points = Vec::new();
            let mut cursor = 0;
            while cursor < patch.len() {
                for i in self.faces()[patch[cursor].0] {
                    if visited[i] == start {
                        continue;
                    }
                    visited[i] = start;
                    points.push(vertices[i]);
                    let neighbors = self.vertex_faces(i);
                    budget = budget.checked_sub(neighbors.len())?;
                    for &j in neighbors {
                        if hits[j]
                            .as_ref()
                            .is_some_and(|hit| plane.cross(hit.plane).norm() < 1e-10)
                        {
                            patch.push((j, hits[j].take()?));
                        }
                    }
                }
                cursor += 1;
            }
            let boundary = hull(points, plane, &mut budget)?;
            let normal = separating_normal(&boundary, plane, h, tol)?;
            let mut candidates = Vec::new();
            for (_, hit) in patch {
                witnesses(&hit.triangle, normal, h, tol, &mut candidates)?;
            }
            for c in reduce(&candidates, tol) {
                let contact = Contact {
                    point_a: box_frame.transform_point(c.point_a),
                    point_b: box_frame.transform_point(c.point_b),
                    normal: box_frame.rotation.rotate(c.normal),
                    ..c
                };
                if !contact.point_a.is_finite() || !contact.point_b.is_finite() {
                    return None;
                }
                out.push(contact);
            }
        }
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Quat, surface::TriangleMesh};

    fn mesh(vertices: Vec<Vec3>, faces: Vec<[usize; 3]>) -> CollisionMesh {
        CollisionMesh::new(TriangleMesh::new(vertices, faces).unwrap()).unwrap()
    }

    fn floor() -> CollisionMesh {
        // Deliberately opposite winding on either side of the diagonal.
        mesh(
            vec![
                Vec3::new(-8., -8., 0.),
                Vec3::new(8., -8., 0.),
                Vec3::new(8., 8., 0.),
                Vec3::new(-8., 8., 0.),
            ],
            vec![[0, 1, 2], [0, 3, 2]],
        )
    }

    fn cube() -> Cuboid {
        Cuboid::new(Vec3::new(2., 2., 2.)).unwrap()
    }

    fn check(contact: Contact, n: Vec3, d: f64) {
        assert!((contact.normal - n).norm() < 1e-10, "{contact:?}");
        assert!(
            contact.depth < 0. && (contact.depth + d).abs() < 1e-10,
            "{contact:?}"
        );
        assert!((contact.point_b - contact.point_a + d * n).norm() < 1e-10);
    }

    #[test]
    fn oblique_floor_has_four_unique_corners_across_the_diagonal() {
        let mesh = floor();
        let f = Frame::new(
            Vec3::new(3., 2., 1.),
            Quat::from_axis_angle(Vec3::new(1., 3., -1.), 0.43),
        );
        for sign in [1., -1.] {
            for shift in [0., 1.95, 4.] {
                let b = f * Frame::new(Vec3::new(shift, 0., 0.75 * sign), Quat::IDENTITY);
                let contacts = mesh.box_contacts(f, b, cube()).unwrap();
                assert_eq!(contacts.len(), 4);
                let mut seen = [false; 4];
                for c in contacts {
                    check(c, f.rotation.rotate(sign * Vec3::Z), 0.25);
                    let p = b.inverse_transform_point(c.point_b);
                    assert!((p.x.abs() - 1.).abs() < 1e-10 && (p.y.abs() - 1.).abs() < 1e-10);
                    assert!((p.z + sign).abs() < 1e-10);
                    seen[usize::from(p.x > 0.) + 2 * usize::from(p.y > 0.)] = true;
                }
                assert_eq!(seen, [true; 4]);
            }
        }
    }

    #[test]
    fn tilted_box_lands_on_its_lowest_edge() {
        let angle = std::f64::consts::FRAC_PI_6;
        let b = Frame::new(1.2 * Vec3::Z, Quat::from_axis_angle(Vec3::Y, angle));
        let contacts = floor().box_contacts(Frame::IDENTITY, b, cube()).unwrap();
        assert_eq!(contacts.len(), 2, "{contacts:?}");
        for c in contacts {
            check(c, Vec3::Z, angle.cos() + angle.sin() - 1.2);
            assert!((c.point_b.y.abs() - 1.).abs() < 1e-10);
        }
    }

    #[test]
    fn endpoint_on_box_face_and_edge_crossing_box_edge() {
        let i = Frame::IDENTITY;
        let vertex = mesh(
            vec![
                0.9 * Vec3::X,
                Vec3::new(2., 0.3, 0.),
                Vec3::new(2., -0.3, 0.),
            ],
            vec![[0, 1, 2]],
        );
        let contacts = vertex.box_contacts(i, i, cube()).unwrap();
        let tip = contacts
            .iter()
            .find(|c| (c.point_a - 0.9 * Vec3::X).norm() < 1e-12)
            .unwrap();
        check(*tip, -Vec3::X, 0.1);

        let edge = mesh(
            vec![1.8 * Vec3::X, 1.8 * Vec3::Y, Vec3::new(2., 2., 0.)],
            vec![[0, 1, 2]],
        );
        let contacts = edge.box_contacts(i, i, cube()).unwrap();
        let corner = Vec3::X + Vec3::Y;
        assert_eq!(contacts.len(), 1);
        check(contacts[0], -corner.normalized(), 0.1 * corner.norm());
        assert!((contacts[0].point_b - corner).norm() < 1e-12);
    }

    #[test]
    fn deep_oblique_overlap_preserves_the_sat_depth_of_a_thin_box() {
        // x+y = -0.05 intersects the box, but the nearest point on this
        // plane to the supporting edge (-0.05, -0.4, z) lies outside it.
        let sheet = mesh(
            vec![
                Vec3::new(-3., 2.95, -4.),
                Vec3::new(3., -3.05, -4.),
                Vec3::new(0., -0.05, 4.),
            ],
            vec![[0, 1, 2]],
        );
        let thin = Cuboid::new(Vec3::new(0.1, 0.8, 3.)).unwrap();
        let contacts = sheet
            .box_contacts(Frame::IDENTITY, Frame::IDENTITY, thin)
            .unwrap();
        let deepest = contacts[0];
        check(
            deepest,
            (Vec3::X + Vec3::Y).normalized(),
            0.4 / 2_f64.sqrt(),
        );
        assert!((deepest.point_a.x - 0.15).abs() < 1e-12);
        assert!((deepest.point_a.y + 0.2).abs() < 1e-12);
    }

    #[test]
    fn touching_separation_gaps_and_invalid_frames() {
        let i = Frame::IDENTITY;
        for height in [1., 2., -1., -2.] {
            let b = Frame::new(height * Vec3::Z, Quat::IDENTITY);
            assert!(floor().box_contacts(i, b, cube()).unwrap().is_empty());
        }
        // Both triangle bounds overlap the box, but the diagonal slot is open.
        let gap = mesh(
            vec![
                2.1 * Vec3::X,
                2.1 * Vec3::Y,
                Vec3::new(2., 2., 0.),
                -2.1 * Vec3::X,
                -2.1 * Vec3::Y,
                Vec3::new(-2., -2., 0.),
            ],
            vec![[0, 1, 2], [3, 4, 5]],
        );
        assert!(gap.box_contacts(i, i, cube()).unwrap().is_empty());
        let invalid = Frame {
            rotation: Quat::new(0., 0., 0., 0.),
            ..i
        };
        assert!(gap.box_contacts(i, invalid, cube()).is_none());
        assert!(gap
            .box_contacts(Frame::new(f64::NAN * Vec3::X, Quat::IDENTITY), i, cube())
            .is_none());
    }
}
