//! Triangle sheets versus a circular cylinder in cylinder coordinates.
//! Clip to the axial slab before testing radial overlap. A patch hull
//! supplies axes only, never new contact geometry.
use super::{
    checked_frame,
    patch::{clip, group, local_vertices, reduce, to_world},
    CollisionMesh, Contact, Frame, Vec3,
};
use super::{epa, gjk, patch};
use crate::geometry::{Cylinder, MeshContactOptions, EDGE_RADIUS};

mod axes;
mod distance;
#[cfg(test)]
mod tests;

const CARDINAL: [Vec3; 4] = [
    Vec3::X,
    Vec3::new(-1., 0., 0.),
    Vec3::Y,
    Vec3::new(0., -1., 0.),
];
const EPS: f64 = 128. * f64::EPSILON;

fn xy(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.y, 0.)
}

fn edges(points: &[Vec3]) -> impl Iterator<Item = (Vec3, Vec3)> + '_ {
    points
        .iter()
        .copied()
        .zip(points.iter().copied().cycle().skip(1))
}

struct Solid {
    r: f64,
    h: f64,
    tol: f64,
}

#[derive(Clone, Copy)]
struct Axis {
    normal: Vec3,
    distance: f64,
    // Preserve the solved edge point. Reconstructing from a near-axial
    // normal amplifies roundoff by the reciprocal radial component.
    rim: Option<Vec3>,
}

impl Solid {
    // Return a point in the open overlap. The XY minimizer is either
    // on a projected polygon edge or on the axis through its interior.
    fn overlap(&self, triangle: [Vec3; 3]) -> Option<Option<(Vec3, Vec3)>> {
        if triangle.iter().all(|v| v.z >= self.h - self.tol)
            || triangle.iter().all(|v| v.z <= -self.h + self.tol)
        {
            return Some(None);
        }
        let slab = clip(&triangle, |p| p.z - self.h)?;
        let slab = clip(&slab, |p| -p.z - self.h)?;
        if slab.len() < 3 {
            return Some(None);
        }
        let [a, b, c] = triangle;
        let cross = (b - a).cross(c - a);
        if !cross.is_finite() || !cross.norm().is_normal() {
            return None;
        }
        let plane = cross.normalized();
        let mut closest = slab[0];
        let mut interior = plane.z != 0.;
        for (start, end) in edges(&slab) {
            let v = xy(end - start);
            let den = v.norm_squared();
            if !den.is_finite() {
                return None;
            }
            if den > 0. {
                let t = (-v.dot(start) / den).clamp(0., 1.);
                let p = start + (end - start) * t;
                if xy(p).norm() < xy(closest).norm() {
                    closest = p;
                }
            }
            interior &= start.cross(end).z * plane.z.signum() >= 0.;
        }
        if interior {
            let z = plane.dot(a) / plane.z;
            if z.abs() <= self.h + self.tol {
                closest = z * Vec3::Z;
            }
        }
        let gap = self.r - xy(closest).norm();
        if gap <= self.tol {
            return Some(None);
        }
        // If the radial minimizer is on a cap, take a short step toward
        // the centroid to obtain an interior point for the fallback.
        if closest.z.abs() >= self.h - self.tol {
            let center = slab.iter().fold(Vec3::ZERO, |s, &p| s + p) / (slab.len() as f64);
            let step = center - closest;
            closest += step * (0.5 * gap / xy(step).norm()).min(1.);
        }
        Some(Some((plane, closest)))
    }

    fn contact(&self, a: Vec3, axis: Axis) -> Contact {
        Contact {
            point_a: a,
            point_b: a - axis.normal * axis.distance,
            normal: axis.normal,
            depth: -axis.distance,
            effective_radius: if axis.normal.z.abs() <= EPS {
                self.r
            } else {
                EDGE_RADIUS
            },
        }
    }

    fn witnesses(&self, tri: [Vec3; 3], plane: Vec3, axis: Axis, points: &mut Vec<Contact>) {
        // A support plane evaluated at the end of a long edge accumulates
        // error at the triangle scale, even for a very small wheel.
        let tol = tri.iter().fold(self.tol, |t, p| t.max(EPS * p.norm()));
        let n = axis.normal;
        let shift = n * axis.distance;
        let on_face = |p: Vec3| {
            edges(&tri).all(|(a, b)| plane.cross((b - a).normalized()).dot(p - a) >= -tol)
        };
        let radial = xy(n);
        if radial.norm() <= EPS {
            // Cap versus a support vertex, edge or face. Use the exact
            // line-circle intersections as well as the four disk extrema.
            let z = shift.z - self.h * n.z.signum();
            for (a, b) in edges(&tri) {
                if (a.z - z).abs() > tol {
                    continue;
                }
                if xy(a).norm() <= self.r + tol {
                    points.push(self.contact(a, axis));
                }
                if (b.z - z).abs() > tol {
                    continue;
                }
                let delta = xy(b - a);
                let length = delta.norm();
                if length <= tol {
                    continue;
                }
                let u = delta / length;
                let center = -u.dot(a);
                let d = xy(a + u * center).norm();
                if d <= self.r {
                    let chord = ((self.r - d) * (self.r + d)).sqrt();
                    for t in [center - chord, center + chord] {
                        if t > 0. && t < length {
                            points.push(self.contact(a + u * t, axis));
                        }
                    }
                }
            }
            if tri.iter().all(|p| (p.z - z).abs() <= tol) {
                for dir in CARDINAL {
                    let p = dir * self.r + z * Vec3::Z;
                    if on_face(p) {
                        points.push(self.contact(p, axis));
                    }
                }
            }
            return;
        }
        let base = shift - radial.normalized() * self.r;
        if n.z.abs() > EPS {
            // A tilted support direction selects a unique rim point.
            let p = axis.rim.unwrap_or(base - self.h * n.z.signum() * Vec3::Z);
            if plane.dot(p - tri[0]).abs() <= tol && on_face(p) {
                points.push(self.contact(p, axis));
            }
        } else if plane.z.abs() > EPS {
            let z = plane.dot(tri[0] - base) / plane.z;
            let p = base + z * Vec3::Z;
            if z.abs() <= self.h + tol && on_face(p) {
                points.push(self.contact(p, axis));
            }
        } else if plane.dot(base - tri[0]).abs() <= tol {
            // Clip the supporting generator against the three edge planes.
            let (mut lo, mut hi) = (-self.h, self.h);
            for (a, b) in edges(&tri) {
                let inward = plane.cross((b - a).normalized());
                let offset = inward.dot(a - base);
                if inward.z > EPS {
                    lo = lo.max(offset / inward.z);
                } else if inward.z < -EPS {
                    hi = hi.min(offset / inward.z);
                } else if offset > tol {
                    return;
                }
            }
            if lo <= hi + tol {
                for z in [lo, hi] {
                    points.push(self.contact(base + z * Vec3::Z, axis));
                }
            }
        }
    }

    // A concave patch can have a hull witness in a hole. In that case
    // intersect a ray from an actual overlap point with the finite solid.
    fn fallback(&self, p: Vec3, n: Vec3) -> Option<Contact> {
        let mut d = f64::INFINITY;
        if n.z != 0. {
            d = (self.h + n.z.signum() * p.z) / n.z.abs();
        }
        let u = xy(n);
        if u.norm() > 0. {
            let along = xy(p).dot(u.normalized());
            let rho = xy(p).norm();
            let delta = ((self.r - rho) * (self.r + rho)).max(0.);
            let root = (along * along + delta).sqrt();
            let exit = if along < 0. {
                delta / (root - along)
            } else {
                root + along
            };
            d = d.min(exit / u.norm());
        }
        (d.is_finite() && d > self.tol).then(|| {
            self.contact(
                p,
                Axis {
                    normal: n,
                    distance: d,
                    rim: None,
                },
            )
        })
    }
}

impl CollisionMesh {
    /// Two-sided, strict contacts against a finite, flat-ended cylinder.
    /// Each connected coplanar overlap contributes up to four witnesses.
    /// Nonconvex patches share a hull-based normal, with witnesses confined
    /// to actual faces. Invalid transforms or excessive patch work return None.
    pub fn cylinder_contacts(
        &self,
        frame: Frame,
        cylinder_frame: Frame,
        cylinder: Cylinder,
    ) -> Option<Vec<Contact>> {
        self.cylinder_query(
            frame,
            cylinder_frame,
            cylinder,
            MeshContactOptions::default(),
        )
    }

    pub(crate) fn cylinder_query(
        &self,
        frame: Frame,
        cylinder_frame: Frame,
        cylinder: Cylinder,
        options: MeshContactOptions,
    ) -> Option<Vec<Contact>> {
        self.cylinder_hits(frame, cylinder_frame, cylinder, options, None)
    }

    /// Sharp cylinder against a world-space shell. Keep one penetrating
    /// witness per triangle, indexed by the shell's original face number.
    pub(crate) fn indexed_cylinder_contacts(
        &self,
        cylinder_frame: Frame,
        cylinder: Cylinder,
        sweep: f64,
    ) -> Option<Vec<(usize, Contact)>> {
        if !sweep.is_finite() || sweep < 0. {
            return None;
        }
        let mut indexed = Vec::new();
        self.cylinder_hits(
            Frame::IDENTITY,
            cylinder_frame,
            cylinder,
            MeshContactOptions {
                sweep,
                mesh_first: Some(true),
                ..MeshContactOptions::default()
            },
            Some(&mut indexed),
        )?;
        Some(indexed)
    }

    fn cylinder_hits(
        &self,
        frame: Frame,
        cylinder_frame: Frame,
        cylinder: Cylinder,
        options: MeshContactOptions,
        mut indexed: Option<&mut Vec<(usize, Contact)>>,
    ) -> Option<Vec<Contact>> {
        let MeshContactOptions {
            sweep,
            rounding,
            mesh_envelope,
            primitive_envelope,
            mesh_first,
            ..
        } = options;
        let mesh_radius = sweep + mesh_envelope;
        let cylinder_radius = rounding + primitive_envelope;
        let limit = mesh_radius + cylinder_radius;
        let threshold = 0.3 * mesh_radius.min(cylinder_radius);
        let frame = checked_frame(frame)?;
        let other = checked_frame(cylinder_frame)?;
        let vertices = local_vertices(self, frame, other)?;
        let tri = |i: usize| self.faces()[i].map(|j| vertices[j]);
        let r = cylinder.radius() - rounding;
        let h = 0.5 * cylinder.height() - rounding;
        let tol = EPS * r.max(h);
        if !limit.is_finite() || !tol.is_normal() || !(r * r + h * h).is_normal() {
            return None;
        }
        let solid = Solid { r, h, tol };
        let emit = |mut c: Contact| {
            c.depth -= sweep + rounding;
            c.point_a += c.normal * sweep;
            c.point_b -= c.normal * rounding;
            if mesh_first.is_some() {
                c.effective_radius = EDGE_RADIUS;
            } else if c.normal.z.abs() <= EPS {
                c.effective_radius = cylinder.radius();
            }
            to_world(c, other)
        };

        let mut out = Vec::new();
        let mut interior = vec![None; self.faces().len()];
        let mut hits = vec![None; self.faces().len()];
        let mut separated = std::collections::BTreeMap::new();
        for (i, hit) in hits.iter_mut().enumerate() {
            let triangle = tri(i);
            let (plane, nearest) = if let Some((plane, p)) = solid.overlap(triangle)? {
                interior[i] = Some(p);
                (plane, None)
            } else {
                let [a, b, c] = triangle;
                // Child bounds use the physical sweep and envelopes only.
                // Bullet's breaking threshold applies after this cull.
                if limit == 0.
                    || [(Vec3::X, r), (Vec3::Y, r), (Vec3::Z, h)]
                        .iter()
                        .any(|&(axis, half)| {
                            let extent = half + limit + tol;
                            triangle.iter().all(|p| axis.dot(*p) > extent)
                                || triangle.iter().all(|p| axis.dot(*p) < -extent)
                        })
                {
                    continue;
                }
                let Some((p, q, face)) = distance::closest(triangle, r, h, tol) else {
                    continue;
                };
                let gap = (q - p).norm();
                if !gap.is_finite() {
                    return None;
                }
                if mesh_first.is_some() {
                    if gap > limit + threshold + tol {
                        continue;
                    }
                } else if gap >= limit - tol {
                    continue;
                }
                let plane = (b - a).cross(c - a).normalized();
                let normal = if gap > tol {
                    // Subtracting nearby witnesses loses the face direction at tiny gaps.
                    face.unwrap_or_else(|| (q - p) / gap)
                } else {
                    solid.axis(&triangle, plane)?.normal
                };
                (
                    plane,
                    Some(Contact {
                        point_a: p,
                        point_b: q,
                        normal,
                        depth: gap,
                        effective_radius: EDGE_RADIUS,
                    }),
                )
            };
            let Some(first) = mesh_first else {
                *hit = Some(plane);
                if let Some(c) = nearest {
                    separated.insert(i, c);
                }
                continue;
            };
            let axis = if let Some(c) = nearest {
                Axis {
                    normal: c.normal,
                    distance: -c.depth,
                    rim: Some(c.point_a),
                }
            } else {
                solid.axis(&triangle, plane)?
            };
            let mut points = Vec::new();
            solid.witnesses(triangle, plane, axis, &mut points);
            if points.is_empty() {
                points.extend(nearest.or_else(|| solid.fallback(interior[i]?, axis.normal)));
            }
            let first = first || self.faces().len() > 1;
            let chosen = patch::deepest(
                &points,
                &triangle,
                |q| xy(q).norm() <= r + tol && q.z.abs() <= h + tol,
                tol,
                || {
                    let face = self.faces()[i];
                    if nearest.is_some() {
                        let delta = frame.position - other.position;
                        let world = face.map(|j| frame.rotation.rotate(self.vertices()[j]) + delta);
                        let centered = Frame {
                            position: Vec3::ZERO,
                            ..other
                        };
                        let (a, _) = gjk::cylinder_closest(world, centered, r, h, first)?;
                        Some(centered.inverse_transform_point(a))
                    } else {
                        let relative = Frame::new(
                            frame.inverse_transform_point(other.position),
                            frame.rotation.conjugate() * other.rotation,
                        );
                        let (a, _) = epa::cylinder_witness(
                            face.map(|j| self.vertices()[j]),
                            relative,
                            r,
                            h,
                            first,
                            mesh_radius,
                            cylinder_radius,
                        )?;
                        Some(relative.inverse_transform_point(a))
                    }
                },
            );
            if let Some(c) = chosen {
                let contact = emit(c)?;
                if let Some(indexed) = &mut indexed {
                    if contact.depth < 0. {
                        indexed.push((i, contact));
                    }
                } else {
                    out.push(contact);
                }
            }
        }
        if mesh_first.is_some() {
            return Some(out);
        }
        group(self, &vertices, hits, |faces, hull, plane| {
            // A supporting rim may project onto only one of several
            // coplanar triangles. Its neighbors' internal edges cannot
            // supply independent, shallower contacts on the same patch.
            let nearest = if faces.iter().all(|&i| interior[i].is_none()) {
                faces
                    .iter()
                    .filter_map(|i| separated.get(i))
                    .min_by(|a, b| a.depth.total_cmp(&b.depth))
            } else {
                None
            };
            let axis = match nearest {
                Some(c) => Axis {
                    normal: c.normal,
                    distance: -c.depth,
                    rim: Some(c.point_a),
                },
                None => solid.axis(hull, plane)?,
            };
            if axis.distance + limit <= tol {
                return Some(());
            }
            let mut points = Vec::new();
            for &i in faces {
                let t = tri(i);
                let normal = (t[1] - t[0]).cross(t[2] - t[0]).normalized();
                solid.witnesses(t, normal, axis, &mut points);
            }
            if points.is_empty() {
                points.extend(nearest.copied());
                points.extend(
                    faces
                        .iter()
                        .filter_map(|&i| solid.fallback(interior[i]?, axis.normal)),
                );
            }
            // If all four disk extrema lie on the sheet, preserve their
            // symmetry even when an internal edge also crosses the rim.
            if xy(axis.normal).norm() <= EPS {
                let disk: Option<Vec<_>> = CARDINAL
                    .iter()
                    .map(|&dir| {
                        points
                            .iter()
                            .copied()
                            .find(|c| (xy(c.point_a) - dir * r).norm() <= tol)
                    })
                    .collect();
                if let Some(disk) = disk {
                    points = disk;
                }
            }
            for c in reduce(&points, tol) {
                out.push(emit(c)?);
            }
            Some(())
        })?;
        Some(out)
    }
}

#[cfg(test)]
mod indexed_tests {
    use super::*;
    use crate::{math::Quat, surface::TriangleMesh};

    fn shell() -> CollisionMesh {
        CollisionMesh::new(
            TriangleMesh::new(
                vec![
                    Vec3::ZERO,
                    8. * Vec3::X,
                    8. * Vec3::Y,
                    Vec3::new(8., 8., 0.),
                ],
                vec![[0, 1, 2], [1, 3, 2]],
            )
            .unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn swept_cap_retains_each_penetrating_triangle_once() {
        let mesh = shell();
        let cylinder = Cylinder::new(1., 1.).unwrap();
        let pose = Frame::new(Vec3::new(4., 4., 0.625), Quat::IDENTITY);
        let hits = mesh
            .indexed_cylinder_contacts(pose, cylinder, 0.25)
            .unwrap();
        assert_eq!(hits.len(), 2);
        for (expected, (id, c)) in hits.into_iter().enumerate() {
            assert_eq!(id, expected);
            assert_eq!(c.effective_radius, 0.1);
            assert!((c.depth + 0.125).abs() < 1e-10);
            assert!((c.point_a.z - 0.25).abs() < 1e-10);
            assert!((c.point_b.z - 0.125).abs() < 1e-10);
        }
        for sweep in [0., 0.125] {
            assert!(mesh
                .indexed_cylinder_contacts(pose, cylinder, sweep)
                .unwrap()
                .is_empty());
        }
        for sweep in [-1., f64::NAN, f64::INFINITY] {
            assert!(mesh
                .indexed_cylinder_contacts(pose, cylinder, sweep)
                .is_none());
        }
    }

    #[test]
    fn sharp_support_tracks_cap_rim_and_side_across_a_quarter_turn() {
        let mesh = shell();
        let cylinder = Cylinder::new(1., 1.).unwrap();
        for step in 0..=32 {
            let angle = std::f64::consts::FRAC_PI_2 * f64::from(step) / 32.;
            let height = angle.sin() + 0.5 * angle.cos();
            let pose = Frame::new(
                Vec3::new(2., 2., height + 0.125),
                Quat::from_axis_angle(Vec3::Y, angle),
            );
            let hits = mesh
                .indexed_cylinder_contacts(pose, cylinder, 0.25)
                .unwrap();
            assert_eq!(hits.len(), 1, "step {step}");
            let (id, c) = hits[0];
            assert_eq!(id, 0);
            assert!((c.normal - Vec3::Z).norm() < 1e-10);
            assert!((c.depth + 0.125).abs() < 1e-10);
            assert!((c.point_b.z - 0.125).abs() < 1e-10);
            // The support is unique only between the two flat orientations.
            let local = pose.inverse_transform_point(c.point_b);
            let radial = crate::math::hypot(local.x, local.y);
            assert!(radial <= 1. + 1e-10 && local.z.abs() <= 0.5 + 1e-10);
            if step > 0 {
                assert!((local.x - 1.).abs() < 1e-10);
            }
            if step < 32 {
                assert!((local.z + 0.5).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn tilted_rim_on_second_face_keeps_original_id() {
        let angle = 0.46_f64;
        let height = angle.sin() + 0.5 * angle.cos();
        let pose = Frame::new(
            Vec3::new(6., 6., height - 0.07),
            Quat::from_axis_angle(Vec3::Y, angle),
        );
        let hits = shell()
            .indexed_cylinder_contacts(pose, Cylinder::new(1., 1.).unwrap(), 0.)
            .unwrap();
        assert_eq!(hits.len(), 1);
        let (id, c) = hits[0];
        assert_eq!(id, 1);
        assert_eq!(c.effective_radius, 0.1);
        let rim = Vec3::new(6. + angle.cos() - 0.5 * angle.sin(), 6., 0.);
        assert!((c.point_a - rim).norm() < 1e-10);
        assert!((c.point_b - (rim - 0.07 * Vec3::Z)).norm() < 1e-10);
        assert!((c.normal - Vec3::Z).norm() < 1e-10);
        assert!((c.depth + 0.07).abs() < 1e-10);
    }
}
