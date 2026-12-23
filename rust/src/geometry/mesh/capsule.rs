//! Closest segment–triangle features, in the capsule's axial frame.
//! Like ChNarrowphasePRIMS::box_capsule, separate a penetrating centerline
//! before adding the capsule radius. A triangle is a two-sided sheet.
use super::{checked_frame, patch, sphere, CollisionMesh, Contact, Frame, Vec3};
use crate::geometry::Capsule;
use std::collections::BTreeMap;

mod axial;

type Feature = [usize; 2];

fn edges([a, b, c]: [usize; 3]) -> [Feature; 3] {
    [[a, b], [b, c], [c, a]]
}

#[derive(Clone, Copy)]
struct Witness {
    z: f64,
    // From the triangle to the axis.
    delta: Vec3,
    feature: Option<Feature>,
    // The boundary swept by an edge along the axis. Ignore internal
    // diagonals of connected coplanar triangles when separating the axis.
    side: Option<Feature>,
}

impl Witness {
    fn distance(self) -> f64 {
        self.delta.norm()
    }
}

// A closest pair using the interior of the segment must be at equal Z.
// Clip the edge to the axial slab, then minimize horizontal distance.
// A vertical edge can give a whole interval; retain both extremes.
fn edge_points(vertices: &[Vec3], [i, j]: Feature, h: f64, tol: f64, out: &mut Vec<Witness>) {
    let (a, b) = (vertices[i], vertices[j]);
    if a.z.min(b.z) > h || a.z.max(b.z) < -h {
        return;
    }
    let d = b - a;
    let start = if a.z.abs() <= h {
        0.
    } else {
        (a.z.clamp(-h, h) - a.z) / d.z
    };
    let end = if b.z.abs() <= h {
        1.
    } else {
        (b.z.clamp(-h, h) - a.z) / d.z
    };
    let key = [i.min(j), i.max(j)];
    let add = |t: f64, out: &mut Vec<Witness>| {
        let p = if t <= 0.5 {
            a + d * t
        } else {
            b - d * (1. - t)
        };
        let feature = if t == 0. {
            [i, i]
        } else if t == 1. {
            [j, j]
        } else {
            key
        };
        out.push(Witness {
            z: p.z.clamp(-h, h),
            delta: Vec3::new(-p.x, -p.y, 0.),
            feature: Some(feature),
            side: Some(key),
        });
    };
    let len = crate::math::hypot(d.x, d.y);
    if len <= tol {
        add(start, out);
        add(end, out);
    } else {
        let t = -(a.x * (d.x / len) + a.y * (d.y / len)) / len;
        add(t.clamp(start.min(end), start.max(end)), out);
    }
}

// Away from an axis piercing, every minimum is witnessed by an endpoint
// or a triangle edge. A parallel, interior face projection reaches one of
// these features at each end of its interval.
fn samples(
    vertices: &[Vec3],
    face: [usize; 3],
    plane: Vec3,
    h: f64,
    tol: f64,
    out: &mut Vec<Witness>,
) -> Option<()> {
    out.clear();
    for z in [-h, h] {
        let (feature, delta) = sphere::projection(vertices, face, Vec3::Z * z, plane)?;
        out.push(Witness {
            z,
            delta,
            feature,
            side: None,
        });
    }
    for edge in edges(face) {
        edge_points(vertices, edge, h, tol, out);
    }
    out.iter()
        .all(|p| p.z.is_finite() && p.distance().is_finite())
        .then_some(())
}

fn pierces(vertices: &[Vec3], face: [usize; 3], normal: Vec3, h: f64, tol: f64) -> bool {
    let offset = normal.dot(vertices[face[0]]);
    if offset.abs() >= h * normal.z.abs() - tol {
        return false;
    }
    let p = Vec3::Z * (offset / normal.z);
    edges(face).iter().all(|&[i, j]| {
        let inward = normal.cross((vertices[j] - vertices[i]).normalized());
        inward.dot(p - vertices[i]) >= -tol
    })
}

struct TriangleMode {
    mesh_frame: Frame,
    capsule_frame: Frame,
    mesh_first: bool,
    threshold: f64,
}

struct Query<'a> {
    mesh: &'a CollisionMesh,
    vertices: &'a [Vec3],
    h: f64,
    r: f64,
    sweep: f64,
    limit: f64,
    triangle: Option<TriangleMode>,
    tol: f64,
}

// Minimum distance to all triangles incident on a shared feature, plus
// the first face attaining it, to avoid duplicate witnesses at creases.
type Owners = BTreeMap<Feature, (f64, usize)>;

impl<'a> Query<'a> {
    fn new(
        mesh: &'a CollisionMesh,
        vertices: &'a [Vec3],
        capsule: Capsule,
        sweep: f64,
        margin: f64,
        triangle: Option<TriangleMode>,
    ) -> Option<Self> {
        let h = capsule.height() * 0.5;
        let r = capsule.radius();
        let limit = r + sweep + margin;
        let tol = h.max(r) * 128. * f64::EPSILON;
        if !tol.is_normal() || tol >= r || !(h + limit).is_finite() {
            return None;
        }
        Some(Self {
            mesh,
            vertices,
            h,
            r,
            sweep,
            limit,
            triangle,
            tol,
        })
    }

    fn outside(&self, distance: f64) -> bool {
        match &self.triangle {
            Some(mode) => distance > self.limit + mode.threshold,
            None => distance >= self.limit - self.tol,
        }
    }

    fn plane(&self, face: [usize; 3]) -> Option<Vec3> {
        let [a, b, c] = face.map(|id| self.vertices[id]);
        let n = (b - a).cross(c - a);
        n.norm().is_normal().then(|| n.normalized())
    }

    // A piercing puts the origin inside the triangular sheet swept along
    // [-h,h]. Its boundary consists of two translated faces and the
    // exposed edges swept along Z. Pick the nearest exit, with the normal
    // reversed relative to an exterior closest pair.
    fn manifold(
        &self,
        ids: &[usize],
        plane: Vec3,
        inside: bool,
        owners: &Owners,
        out: &mut Vec<Contact>,
    ) -> Option<()> {
        let mut sides = BTreeMap::new();
        if inside {
            for &id in ids {
                let face = self.mesh.faces()[id];
                let reversed = self.plane(face)?.dot(plane) < 0.;
                for [i, j] in edges(face) {
                    let bit = if (i < j) ^ reversed { 1u8 } else { 2 };
                    *sides.entry([i.min(j), i.max(j)]).or_insert(0u8) |= bit;
                }
            }
        }
        let mut candidates = Vec::new();
        let mut points = Vec::new();
        let mut closest = f64::INFINITY;
        let mut tie_tol = self.tol;
        for &id in ids {
            let face = self.mesh.faces()[id];
            // Endpoint and edge projections on a large triangle subtract
            // coordinates on the scale of its vertices. Allow that roundoff
            // when comparing supports, without expanding the capsule or
            // changing the strict penetration test.
            for i in face {
                let v = self.vertices[i];
                let scale = v.x.abs().max(v.y.abs()).max(v.z.abs());
                tie_tol = tie_tol.max(16. * f64::EPSILON * scale);
            }
            samples(
                self.vertices,
                face,
                self.plane(face)?,
                self.h,
                self.tol,
                &mut points,
            )?;
            for &p in &points {
                let d = p.distance();
                if inside {
                    if p.side.is_some_and(|e| sides[&e] == 3) {
                        continue;
                    }
                } else if self.outside(d) {
                    continue;
                }
                closest = closest.min(d);
                // An axis crossing right on a shared crease is a single
                // touching feature too. A deeper exit can be on an edge
                // that was outside the original capsule altogether.
                if (!inside || d <= self.tol)
                    && p.feature
                        .is_some_and(|key| owners.get(&key).is_some_and(|&(_, owner)| owner != id))
                {
                    continue;
                }
                candidates.push(p);
            }
        }
        let mut first: Option<Witness> = None;
        let mut last: Option<Witness> = None;
        let mut fallback = plane;
        if plane.dot(self.vertices[self.mesh.faces()[ids[0]][0]]) > self.tol {
            fallback = -plane;
        }
        for p in candidates {
            if p.distance() > closest + tie_tol {
                continue;
            }
            // At a piercing, equivalent exits on opposite sides are
            // alternatives, not simultaneous opposing loads.
            if inside && first.is_some() {
                break;
            }
            if first.is_none_or(|q| p.z < q.z) {
                first = Some(p);
            }
            if last.is_none_or(|q| p.z > q.z) {
                last = Some(p);
            }
        }
        let Some(first) = first else { return Some(()) };
        for p in [Some(first), last.filter(|p| p.z - first.z > self.tol)]
            .into_iter()
            .flatten()
        {
            let d = p.distance();
            let normal = if d <= self.tol {
                if let Some([i, j]) = p.side.filter(|_| inside) {
                    // On an exposed edge of the swept patch, the exit
                    // normal must be perpendicular to the capsule axis.
                    let e = self.vertices[j] - self.vertices[i];
                    let n = e.cross(Vec3::Z).normalized();
                    if (sides[&[i, j]] == 1) == (plane.z > 0.) {
                        n
                    } else {
                        -n
                    }
                } else {
                    fallback
                }
            } else if inside {
                -p.delta / d
            } else {
                p.delta / d
            };
            let depth = (if inside { -d } else { d }) - self.r - self.sweep;
            let point_a = Vec3::Z * p.z - p.delta + normal * self.sweep;
            let point_b = Vec3::Z * p.z - normal * self.r;
            out.push(Contact {
                normal,
                point_a,
                point_b,
                depth,
                effective_radius: if self.triangle.is_some() { 0.1 } else { self.r },
            });
        }
        Some(())
    }

    fn run(&self, mut indexed: Option<&mut Vec<(usize, Contact)>>) -> Option<Vec<Contact>> {
        let mut out = Vec::new();
        let mut owners = Owners::new();
        let mut points = Vec::new();
        let mut hits = vec![None; self.mesh.faces().len()];
        let mut crossing = vec![false; hits.len()];
        let mut nearby = vec![None; hits.len()];
        for (id, &face) in self.mesh.faces().iter().enumerate() {
            // The nearest end of a crossing axis is at most h away.
            // Include neighbors within that distance for exit selection,
            // even when they do not initially intersect the capsule.
            let reach = self.h.max(self.limit);
            let [a, b, c] = face.map(|i| self.vertices[i]);
            let far = |x: f64, y: f64, z: f64, bound: f64| {
                x.min(y).min(z) > bound || x.max(y).max(z) < -bound
            };
            if far(a.x, b.x, c.x, reach)
                || far(a.y, b.y, c.y, reach)
                || far(a.z, b.z, c.z, self.h + reach)
            {
                continue;
            }
            let plane = self.plane(face)?;
            nearby[id] = Some(plane);
            if far(a.x, b.x, c.x, self.limit)
                || far(a.y, b.y, c.y, self.limit)
                || far(a.z, b.z, c.z, self.h + self.limit)
            {
                continue;
            }
            crossing[id] = pierces(self.vertices, face, plane, self.h, self.tol);
            samples(self.vertices, face, plane, self.h, self.tol, &mut points)?;
            let d = if crossing[id] {
                0.
            } else {
                points
                    .iter()
                    .map(|p| p.distance())
                    .fold(f64::INFINITY, f64::min)
            };
            if self.outside(d) {
                continue;
            }
            // Bullet treats connected triangles as individual convex
            // children. A shared feature can contribute to both children.
            if let Some(mode) = &self.triangle {
                let start = out.len();
                self.manifold(&[id], plane, crossing[id], &owners, &mut out)?;
                // Only the nonunique parallel case needs Bullet's support
                // search. Use the analytic endpoints to bound its result.
                if let [first, last] = out[start..] {
                    let axis = mode.capsule_frame.rotation.rotate(Vec3::Z);
                    let vertices =
                        face.map(|i| mode.mesh_frame.transform_point(self.mesh.vertices()[i]));
                    if let Some(z) = axial::axial_witness(
                        vertices,
                        mode.capsule_frame.position,
                        axis,
                        self.h,
                        mode.mesh_first,
                    ) {
                        let lo = first.point_b.z + self.r * first.normal.z;
                        let hi = last.point_b.z + self.r * last.normal.z;
                        if hi > lo && (first.normal - last.normal).norm() < 1e-9 {
                            let shift = Vec3::Z * (z.clamp(lo, hi) - lo);
                            out[start].point_a += shift;
                            out[start].point_b += shift;
                            out.pop();
                        }
                    }
                }
                if let Some(hits) = &mut indexed {
                    for contact in out.drain(start..) {
                        if contact.depth < 0. {
                            hits.push((id, patch::to_world(contact, mode.capsule_frame)?));
                        }
                    }
                }
                continue;
            }
            hits[id] = Some(plane);
            for [i, j] in edges(face) {
                for key in [[i, i], [i.min(j), i.max(j)]] {
                    let best = owners.entry(key).or_insert((d, id));
                    if d + self.tol < best.0 {
                        *best = (d, id);
                    }
                }
            }
        }
        if self.triangle.is_some() {
            return Some(out);
        }
        let mut budget = patch::MAX_WORK;
        if crossing.contains(&true) {
            patch::components(self.mesh, nearby, &mut budget, |ids, _, plane, _| {
                if ids.iter().any(|&i| crossing[i]) {
                    self.manifold(ids, plane, true, &owners, &mut out)?;
                    for &i in ids {
                        hits[i] = None;
                    }
                }
                Some(())
            })?;
        }
        patch::components(self.mesh, hits, &mut budget, |ids, _, plane, _| {
            self.manifold(ids, plane, false, &owners, &mut out)
        })?;
        Some(out)
    }
}

impl CollisionMesh {
    /// Contacts with a two-sided triangle mesh, from the mesh toward the
    /// capsule. Parallel support intervals yield their two extreme points.
    /// A centerline passing through the sheet uses the nearest escape.
    /// Invalid transforms or excessive patch work return None.
    pub fn capsule_contacts(
        &self,
        frame: Frame,
        capsule_frame: Frame,
        capsule: Capsule,
    ) -> Option<Vec<Contact>> {
        self.capsule_query(frame, capsule_frame, capsule, 0., 0., None)
    }

    /// Penetrating shell witnesses in world coordinates, with the original
    /// triangle IDs. Shared edges can contribute to both adjacent faces.
    pub(crate) fn indexed_capsule_contacts(
        &self,
        capsule_frame: Frame,
        capsule: Capsule,
        sweep: f64,
    ) -> Option<Vec<(usize, Contact)>> {
        if !sweep.is_finite() || sweep < 0. {
            return None;
        }
        let capsule_frame = checked_frame(capsule_frame)?;
        if capsule.height() == 0. {
            return self.indexed_sphere_contacts(capsule_frame.position, capsule.radius(), sweep);
        }
        let vertices = patch::local_vertices(self, Frame::IDENTITY, capsule_frame)?;
        let triangle = TriangleMode {
            mesh_frame: Frame::IDENTITY,
            capsule_frame,
            mesh_first: true,
            threshold: 0.,
        };
        let mut hits = Vec::new();
        Query::new(self, &vertices, capsule, sweep, 0., Some(triangle))?.run(Some(&mut hits))?;
        Some(hits)
    }

    pub(crate) fn capsule_query(
        &self,
        frame: Frame,
        capsule_frame: Frame,
        capsule: Capsule,
        sweep: f64,
        margin: f64,
        bullet: Option<(f64, bool)>,
    ) -> Option<Vec<Contact>> {
        let capsule_frame = checked_frame(capsule_frame)?;
        if capsule.height() == 0. {
            return self.sphere_query(
                frame,
                capsule_frame.position,
                capsule.radius(),
                sweep,
                margin,
                bullet.map(|(threshold, _)| threshold),
            );
        }
        let frame = checked_frame(frame)?;
        let vertices = patch::local_vertices(self, frame, capsule_frame)?;
        let triangle = bullet.map(|(threshold, mesh_first)| TriangleMode {
            mesh_frame: frame,
            capsule_frame,
            mesh_first: mesh_first || self.faces().len() > 1,
            threshold,
        });
        let mut hits = Query::new(self, &vertices, capsule, sweep, margin, triangle)?.run(None)?;
        for c in &mut hits {
            *c = patch::to_world(*c, capsule_frame)?;
        }
        Some(hits)
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod indexed_tests {
    use super::*;
    use crate::{math::Quat, surface::TriangleMesh};

    fn shell() -> CollisionMesh {
        CollisionMesh::new(
            TriangleMesh::new(
                vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y, Vec3::Z],
                vec![[0, 1, 4], [0, 1, 2], [2, 1, 3]],
            )
            .unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn scalar_shell_capsule_keeps_independent_faces_and_rejects_separation() {
        let mesh = shell();
        let pose = Frame::new(Vec3::new(0.5, 0.5, 0.4375), Quat::IDENTITY);
        let capsule = Capsule::new(0.125, 0.5).unwrap();
        let mut remaining = 1 << 24;
        let hits = mesh
            .scalar_shell_primitive(
                pose,
                crate::geometry::Primitive::Capsule(capsule),
                0.125,
                0.,
                &mut remaining,
            )
            .unwrap();
        assert_eq!(hits.iter().map(|h| h.0).collect::<Vec<_>>(), [1, 2]);
        for (_, hit) in hits {
            assert!((hit.depth + 0.0625).abs() < 1e-6);
            assert!((hit.normal - Vec3::Z).norm() < 1e-6);
        }
        assert!(mesh
            .scalar_shell_primitive(
                pose,
                crate::geometry::Primitive::Capsule(capsule),
                0.05,
                0.,
                &mut remaining
            )
            .unwrap()
            .is_empty());
    }

    #[test]
    fn swept_end_on_shared_edge_preserves_both_face_ids() {
        let mesh = shell();
        let pose = Frame::new(Vec3::new(0.5, 0.5, 0.4375), Quat::IDENTITY);
        let capsule = Capsule::new(0.125, 0.5).unwrap();
        let hits = mesh.indexed_capsule_contacts(pose, capsule, 0.125).unwrap();
        assert_eq!(hits.len(), 2);
        for (i, (id, c)) in hits.iter().enumerate() {
            assert_eq!(*id, i + 1);
            assert_eq!(c.point_a, Vec3::new(0.5, 0.5, 0.125));
            assert_eq!(c.point_b, Vec3::new(0.5, 0.5, 0.0625));
            assert!((c.depth + 0.0625).abs() < 1e-12);
            assert!((c.normal - Vec3::Z).norm() < 1e-12);
            assert_eq!(c.effective_radius, 0.1);
        }
        assert!(mesh
            .indexed_capsule_contacts(pose, capsule, 0.0625)
            .unwrap()
            .is_empty());
        for sweep in [-1., f64::NAN, f64::INFINITY] {
            assert!(mesh
                .indexed_capsule_contacts(pose, capsule, sweep)
                .is_none());
        }
    }

    #[test]
    fn horizontal_capsule_uses_each_triangles_axial_support() {
        let mesh = shell();
        let pose = Frame::new(
            Vec3::new(0.5, 0.5, 0.0625),
            Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2),
        );
        let capsule = Capsule::new(0.125, 0.5).unwrap();
        let hits = mesh.indexed_capsule_contacts(pose, capsule, 0.).unwrap();
        assert_eq!(hits.len(), 2);
        for (i, (id, c)) in hits.iter().enumerate() {
            assert_eq!(*id, i + 1);
            let lo = 0.25 + 0.25 * i as f64;
            assert!((lo - 1e-12..=lo + 0.25 + 1e-12).contains(&c.point_a.x));
            assert!((c.point_a.y - 0.5).abs() < 1e-12 && c.point_a.z.abs() < 1e-12);
            assert!((c.normal - Vec3::Z).norm() < 1e-12);
            assert!((c.depth + 0.0625).abs() < 1e-12);
            assert!((c.point_b - c.point_a - c.normal * c.depth).norm() < 1e-12);
            assert_eq!(c.effective_radius, 0.1);
        }
    }
}
