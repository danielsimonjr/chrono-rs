// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChTriangle geometry and closest witnesses on an indexed, deformable mesh.

use super::{Error, TriangleMesh, Vec3};
use crate::geometry::Aabb;

const EPS: f64 = 1e-10;

/// Ordered vertices. Degenerate input is allowed for inspection and repair.
#[derive(Default, Debug, Clone, Copy, PartialEq)]
pub struct Triangle(pub [Vec3; 3]);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlaneProjection {
    pub point: Vec3,
    /// Signed height along the winding normal.
    pub height: f64,
    /// Unclamped weights of vertices 1 and 2.
    pub uv: [f64; 2],
    pub inside: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClosestPoint {
    pub point: Vec3,
    pub distance: f64,
    /// Weights in the original triangle vertex order.
    pub weights: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriangleQuery {
    pub bounds: Aabb,
    pub barycenter: Vec3,
    pub area: f64,
    /// Chrono checks each component of the cross product separately here.
    pub degenerate: bool,
    /// The normal and projection instead require a cross product of length
    /// at least 1e-10. They can exist even if `degenerate` is true.
    pub normal: Option<Vec3>,
    pub plane: Option<PlaneProjection>,
    pub closest: ClosestPoint,
}

impl Triangle {
    fn bounds(self) -> Aabb {
        let mut b = Aabb::default();
        for p in self.0 {
            b.include(p);
        }
        b
    }

    /// Query the plane and the finite triangle separately. An outside
    /// projection need not coincide with the closest point on the triangle.
    pub fn query(self, point: Vec3) -> Option<TriangleQuery> {
        let [a, b, c] = self.0;
        if !point.is_finite() || self.0.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let n = (b - a).cross(c - a);
        let length = n.norm();
        let barycenter = (a + b + c) * (1. / 3.);
        if !length.is_finite() || !barycenter.is_finite() {
            return None;
        }
        let normal = (length >= EPS).then(|| n / length);
        let plane = if let Some(unit) = normal {
            Some(self.project(point, unit, length)?)
        } else {
            None
        };
        Some(TriangleQuery {
            bounds: self.bounds(),
            barycenter,
            area: 0.5 * length,
            degenerate: n.x.abs() < EPS && n.y.abs() < EPS && n.z.abs() < EPS,
            normal,
            plane,
            closest: self.closest(point)?,
        })
    }

    fn project(self, p: Vec3, n: Vec3, length: f64) -> Option<PlaneProjection> {
        let [a, b, c] = self.0;
        let height = (p - a).dot(n);
        let point = p - n * height;
        let (x, y, w) = (b - a, c - a, point - a);
        // Use Chrono's dot products for the plane report, except when
        // cancellation destroys the Gram determinant. Oriented areas
        // also avoid subtracting two large squares for a thin triangle.
        let xx = x.dot(x);
        let yy = y.dot(y);
        let xy = x.dot(y);
        let d = xx * yy - xy * xy;
        let (u, v) = if d > 64. * f64::EPSILON * xx * yy && d.is_finite() {
            let wx = w.dot(x);
            let wy = w.dot(y);
            ((yy * wx - xy * wy) / d, (xx * wy - xy * wx) / d)
        } else {
            (
                (c - point).cross(a - point).dot(n) / length,
                (a - point).cross(b - point).dot(n) / length,
            )
        };
        if !point.is_finite() || !u.is_finite() || !v.is_finite() {
            return None;
        }
        Some(PlaneProjection {
            point,
            height,
            uv: [u, v],
            inside: u >= 0. && v >= 0. && u + v <= 1.,
        })
    }

    /// Unsigned distance and barycentric interpolation weights on the
    /// closed triangle. Collinear input reduces to segment queries.
    pub fn closest(self, p: Vec3) -> Option<ClosestPoint> {
        let [a, b, c] = self.0;
        let n = (b - a).cross(c - a);
        let length = n.norm();
        if !p.is_finite() || !length.is_finite() {
            return None;
        }
        let witness = |point: Vec3, weights| {
            let distance = (p - point).norm();
            distance.is_finite().then_some(ClosestPoint {
                point,
                distance,
                weights,
            })
        };
        if length >= f64::MIN_POSITIVE {
            // Independent signed subareas retain a small weight near an
            // edge where subtracting the other two from one loses it.
            let normal = n / length;
            let q = p - normal * (p - a).dot(normal);
            let parts = [
                (b - q).cross(c - q),
                (c - q).cross(a - q),
                (a - q).cross(b - q),
            ]
            .map(|area| area.dot(normal));
            if parts.iter().any(|x| !x.is_finite()) {
                return None;
            }
            if parts.iter().all(|x| *x > 0.) {
                let sum = parts.iter().sum::<f64>();
                if !sum.is_finite() {
                    return None;
                }
                let weights = parts.map(|x| x / sum);
                let [u, v, w] = weights;
                return witness(a * u + b * v + c * w, weights);
            }
        }
        let mut best = None;
        for (mut i, mut j) in [(0, 1), (1, 2), (2, 0)] {
            // Work from the closer endpoint to preserve small offsets
            // along long edges. Resolve ties independently of winding.
            let key = |q: Vec3| [(q - p).norm(), q.x, q.y, q.z];
            if key(self.0[i]) > key(self.0[j]) {
                std::mem::swap(&mut i, &mut j);
            }
            let (start, end) = (self.0[i], self.0[j]);
            let edge = end - start;
            let len = edge.norm();
            if !len.is_finite() {
                return None;
            }
            let square = edge.norm_squared();
            let dot = (p - start).dot(edge);
            let t = if square.is_normal() && dot.is_finite() {
                (dot / square).clamp(0., 1.)
            } else if len == 0. {
                0.
            } else {
                ((p - start).dot(edge / len) / len).clamp(0., 1.)
            };
            let q = if t == 1. { end } else { start + edge * t };
            let mut weights = [0.; 3];
            weights[i] = 1. - t;
            weights[j] = t;
            let hit = witness(q, weights)?;
            if best.is_none_or(|b: ClosestPoint| hit.distance < b.distance) {
                best = Some(hit);
            }
        }
        best
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FacePoint {
    pub face: usize,
    pub closest: ClosestPoint,
}

#[derive(Debug, Clone)]
struct Node {
    bounds: Aabb,
    children: Children,
}

#[derive(Debug, Clone, Copy)]
enum Children {
    Leaf(usize),
    Branch(usize, usize),
}

/// Balanced tree for independent point queries. Face IDs match the input
/// even after a refit. Rebuild after topology changes.
#[derive(Debug, Clone)]
pub struct SurfaceIndex {
    mesh: TriangleMesh,
    nodes: Vec<Node>,
}

impl SurfaceIndex {
    pub fn new(mesh: TriangleMesh) -> Self {
        let mut tree = Self {
            nodes: Vec::with_capacity(2 * mesh.faces.len() - 1),
            mesh,
        };
        let mut ids: Vec<_> = (0..tree.mesh.faces.len()).collect();
        tree.build(&mut ids);
        tree
    }

    pub fn mesh(&self) -> &TriangleMesh {
        &self.mesh
    }

    fn triangle(&self, id: usize) -> Triangle {
        Triangle(self.mesh.faces[id].map(|v| self.mesh.vertices[v]))
    }

    fn build(&mut self, ids: &mut [usize]) -> usize {
        let mut bounds = Aabb::default();
        for &id in ids.iter() {
            bounds = bounds.union(self.triangle(id).bounds());
        }
        let children = if ids.len() == 1 {
            Children::Leaf(ids[0])
        } else {
            let span = bounds.size();
            let axis = |v: Vec3| {
                if span.x >= span.y && span.x >= span.z {
                    v.x
                } else if span.y >= span.z {
                    v.y
                } else {
                    v.z
                }
            };
            let key = |id| axis(self.triangle(id).bounds().center());
            let mid = ids.len() / 2;
            ids.select_nth_unstable_by(mid, |&a, &b| key(a).total_cmp(&key(b)).then(a.cmp(&b)));
            let (a, b) = ids.split_at_mut(mid);
            Children::Branch(self.build(a), self.build(b))
        };
        self.nodes.push(Node { bounds, children });
        self.nodes.len() - 1
    }

    /// Validate new positions before updating any bounds. On rejection
    /// both the mesh and every query result remain unchanged.
    pub fn refit(&mut self, vertices: Vec<Vec3>) -> Result<Vec<Vec3>, Error> {
        let previous = self.mesh.replace_vertices(vertices)?;
        // Children are recorded before their parents.
        for i in 0..self.nodes.len() {
            self.nodes[i].bounds = match self.nodes[i].children {
                Children::Leaf(face) => self.triangle(face).bounds(),
                Children::Branch(a, b) => self.nodes[a].bounds.union(self.nodes[b].bounds),
            };
        }
        Ok(previous)
    }

    /// Nearest point on the surface in mesh space. Exact ties use the
    /// lowest original face ID. A distance is unsigned for open meshes.
    pub fn closest(&self, p: Vec3) -> Option<FacePoint> {
        if !p.is_finite() {
            return None;
        }
        let mut best = None;
        self.search(self.nodes.len() - 1, p, &mut best)?;
        best
    }

    fn search(&self, id: usize, p: Vec3, best: &mut Option<FacePoint>) -> Option<()> {
        // A componentwise bound avoids squaring large displacements.
        let bound = |id: usize| {
            let b = self.nodes[id].bounds;
            let lo = b.min - p;
            let hi = p - b.max;
            lo.x.max(lo.y)
                .max(lo.z)
                .max(hi.x)
                .max(hi.y)
                .max(hi.z)
                .max(0.)
        };
        match self.nodes[id].children {
            Children::Leaf(face) => {
                let closest = self.triangle(face).closest(p)?;
                if best
                    .is_none_or(|hit| (closest.distance, face) < (hit.closest.distance, hit.face))
                {
                    *best = Some(FacePoint { face, closest });
                }
            }
            Children::Branch(a, b) => {
                let (mut near, mut far) = ((bound(a), a), (bound(b), b));
                if far < near {
                    std::mem::swap(&mut near, &mut far);
                }
                for (lower, child) in [near, far] {
                    if best.is_none_or(|hit| lower <= hit.closest.distance) {
                        self.search(child, p, best)?;
                    }
                }
            }
        }
        Some(())
    }
}
