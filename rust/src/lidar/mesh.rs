//! Two-sided indexed triangle hits. The hierarchy is built once per distinct
//! collision mesh in a sensor snapshot and stays in the body's local frame.
use crate::{
    geometry::{Aabb, CollisionMesh},
    math::Vec3,
};

const LEAF: usize = 4;

struct Node {
    bounds: Aabb,
    kind: Kind,
}

enum Kind {
    Faces(std::ops::Range<usize>),
    Children(usize, usize),
}

pub(super) struct Tree {
    mesh: CollisionMesh,
    nodes: Vec<Node>,
    order: Vec<usize>,
}

fn longest(v: Vec3) -> usize {
    if v.x >= v.y && v.x >= v.z {
        0
    } else if v.y >= v.z {
        1
    } else {
        2
    }
}

fn coord(v: Vec3, axis: usize) -> f64 {
    [v.x, v.y, v.z][axis]
}

struct Hit {
    range: f64,
    face: usize,
    normal: Vec3,
}

impl Tree {
    pub(super) fn new(mesh: &CollisionMesh) -> Option<Self> {
        let count = mesh.faces().len();
        let mut boxes = Vec::new();
        boxes.try_reserve_exact(count).ok()?;
        for &face in mesh.faces() {
            let mut bounds = Aabb::default();
            for i in face {
                bounds.include(mesh.vertices()[i]);
            }
            boxes.push(bounds);
        }
        let mut tree = Self {
            mesh: mesh.clone(),
            nodes: Vec::new(),
            order: Vec::new(),
        };
        tree.order.try_reserve_exact(count).ok()?;
        tree.order.extend(0..count);
        // Median splits need at most ceil(log2(count/LEAF)) levels.
        let leaves = count.div_ceil(LEAF).next_power_of_two();
        tree.nodes.try_reserve_exact(2 * leaves - 1).ok()?;
        tree.build(&boxes, 0, count);
        Some(tree)
    }

    fn build(&mut self, boxes: &[Aabb], begin: usize, end: usize) -> usize {
        let mut bounds = Aabb::default();
        let mut centers = Aabb::default();
        for &id in &self.order[begin..end] {
            bounds = bounds.union(boxes[id]);
            centers.include(boxes[id].center());
        }
        let index = self.nodes.len();
        self.nodes.push(Node {
            bounds,
            kind: Kind::Faces(begin..end),
        });
        if end - begin > LEAF {
            let axis = longest(centers.size());
            let key = |i: usize| coord(boxes[i].center(), axis);
            let half = (end - begin) / 2;
            self.order[begin..end]
                .select_nth_unstable_by(half, |&i, &j| key(i).total_cmp(&key(j)).then(i.cmp(&j)));
            let a = self.build(boxes, begin, begin + half);
            let b = self.build(boxes, begin + half, end);
            self.nodes[index].kind = Kind::Children(a, b);
        }
        index
    }

    pub(super) fn trace(
        &self,
        origin: Vec3,
        direction: Vec3,
        near: f64,
        far: f64,
    ) -> Option<(f64, Vec3)> {
        let ray = Ray::new(origin, direction, near);
        ray.entry(self.nodes[0].bounds, far)?;
        let mut best = Hit {
            range: far,
            face: usize::MAX,
            normal: Vec3::ZERO,
        };
        self.visit(0, &ray, &mut best);
        (best.face != usize::MAX).then(|| (best.range, best.normal.normalized()))
    }

    // Visit the nearer box first. Even the largest supported mesh needs only
    // fourteen recursive splits, with no heap allocations while tracing.
    fn visit(&self, index: usize, ray: &Ray, best: &mut Hit) {
        match &self.nodes[index].kind {
            Kind::Faces(range) => {
                for &id in &self.order[range.clone()] {
                    let [a, b, c] = self.mesh.faces()[id].map(|i| self.mesh.vertices()[i]);
                    let Some((t, normal)) = ray.triangle(a, b, c) else {
                        continue;
                    };
                    if t > ray.near
                        && (t < best.range
                            || (t == best.range && best.face != usize::MAX && id < best.face))
                    {
                        *best = Hit {
                            range: t,
                            face: id,
                            normal,
                        };
                    }
                }
            }
            Kind::Children(a, b) => {
                let a = *a;
                let b = *b;
                match (
                    ray.entry(self.nodes[a].bounds, best.range),
                    ray.entry(self.nodes[b].bounds, best.range),
                ) {
                    (None, None) => {}
                    (Some(_), None) => self.visit(a, ray, best),
                    (None, Some(_)) => self.visit(b, ray, best),
                    (Some(x), Some(y)) => {
                        let (first, second, next) = if x <= y { (a, b, y) } else { (b, a, x) };
                        self.visit(first, ray, best);
                        if next <= best.range {
                            self.visit(second, ray, best);
                        }
                    }
                }
            }
        }
    }
}

struct Ray {
    origin: Vec3,
    direction: Vec3,
    reciprocal: Vec3,
    near: f64,
    axis: usize,
    shear: [f64; 2],
}

impl Ray {
    fn new(origin: Vec3, direction: Vec3, near: f64) -> Self {
        let d = direction;
        let axis = longest(Vec3::new(d.x.abs(), d.y.abs(), d.z.abs()));
        let z = coord(d, axis);
        let shear = [coord(d, (axis + 1) % 3) / z, coord(d, (axis + 2) % 3) / z];
        Self {
            origin,
            direction,
            reciprocal: Vec3::new(d.x.recip(), d.y.recip(), d.z.recip()),
            near,
            axis,
            shear,
        }
    }

    // Closed slabs preserve zero-thickness triangles. Pad only the broad
    // phase to retain edge intersections after rounding the slab endpoints.
    #[inline]
    fn entry(&self, bounds: Aabb, far: f64) -> Option<f64> {
        let mut first = self.near;
        let mut last = far;
        let (a, b, o, d, r) = (
            bounds.min,
            bounds.max,
            self.origin,
            self.direction,
            self.reciprocal,
        );
        for (lo, hi, start, v, inv) in [
            (a.x, b.x, o.x, d.x, r.x),
            (a.y, b.y, o.y, d.y, r.y),
            (a.z, b.z, o.z, d.z, r.z),
        ] {
            if v == 0. {
                if start < lo || start > hi {
                    return None;
                }
                continue;
            }
            let (t0, t1) = if inv.is_finite() {
                ((lo - start) * inv, (hi - start) * inv)
            } else {
                ((lo - start) / v, (hi - start) / v)
            };
            first = first.max(t0.min(t1));
            last = last.min(t0.max(t1));
        }
        let entry = first * (1. - 8. * f64::EPSILON);
        (entry <= last).then_some(entry)
    }

    // Shear into ray space and project along the dominant axis. Both faces
    // sharing an edge evaluate exactly the same products in opposite order.
    // Accept either winding, including points on an edge or vertex.
    #[inline]
    fn triangle(&self, a: Vec3, b: Vec3, c: Vec3) -> Option<(f64, Vec3)> {
        let project = |vertex: Vec3| {
            let p = vertex - self.origin;
            let (x, y, z) = match self.axis {
                0 => (p.y, p.z, p.x),
                1 => (p.z, p.x, p.y),
                _ => (p.x, p.y, p.z),
            };
            [x - self.shear[0] * z, y - self.shear[1] * z]
        };
        let edge = |u: [f64; 2], v: [f64; 2]| u[0] * v[1] - u[1] * v[0];
        let (p, q, r) = (project(a), project(b), project(c));
        let (u, v, w) = (edge(p, q), edge(q, r), edge(r, p));
        if (u < 0. || v < 0. || w < 0.) && (u > 0. || v > 0. || w > 0.) {
            return None;
        }
        if !u.is_finite() || !v.is_finite() || !w.is_finite() || (u == 0. && v == 0. && w == 0.) {
            return None;
        }
        // Preserve the face winding for camera normals, like GetTriangleData
        // in Chrono's shader_utils.cuh. Incidence is absolute for both sides.
        let normal = (b - a).cross(c - a);
        let denom = normal.dot(self.direction);
        if denom == 0. {
            return None;
        }
        Some((normal.dot(a - self.origin) / denom, normal))
    }
}

#[cfg(test)]
mod tests;
