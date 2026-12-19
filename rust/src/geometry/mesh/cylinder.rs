//! Triangle sheets versus a circular cylinder in cylinder coordinates.
//! Clip to the axial slab before testing radial overlap. A patch hull
//! supplies axes only, never new contact geometry.
use super::{
    checked_frame,
    patch::{clip, group, local_vertices, reduce, to_world},
    CollisionMesh, Contact, Frame, Vec3,
};
use crate::geometry::{Cylinder, EDGE_RADIUS};

mod axes;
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
        let frame = checked_frame(frame)?;
        let other = checked_frame(cylinder_frame)?;
        let vertices = local_vertices(self, frame, other)?;
        let tri = |i: usize| self.faces()[i].map(|j| vertices[j]);
        let r = cylinder.radius();
        let h = 0.5 * cylinder.height();
        let tol = EPS * r.max(h);
        if !tol.is_normal() || !(r * r + h * h).is_normal() {
            return None;
        }
        let solid = Solid { r, h, tol };
        let mut interior = vec![Vec3::ZERO; self.faces().len()];
        let mut hits = vec![None; self.faces().len()];
        for (i, hit) in hits.iter_mut().enumerate() {
            if let Some((plane, p)) = solid.overlap(tri(i))? {
                *hit = Some(plane);
                interior[i] = p;
            }
        }
        let mut out = Vec::new();
        group(self, &vertices, hits, |faces, hull, plane| {
            let axis = solid.axis(hull, plane)?;
            if axis.distance <= tol {
                return Some(());
            }
            let mut points = Vec::new();
            for &i in faces {
                let t = tri(i);
                let normal = (t[1] - t[0]).cross(t[2] - t[0]).normalized();
                solid.witnesses(t, normal, axis, &mut points);
            }
            if points.is_empty() {
                points.extend(
                    faces
                        .iter()
                        .filter_map(|&i| solid.fallback(interior[i], axis.normal)),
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
                out.push(to_world(c, other)?);
            }
            Some(())
        })?;
        Some(out)
    }
}
