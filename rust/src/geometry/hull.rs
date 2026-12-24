/*
Stan Melax Convex Hull Computation
Copyright (c) 2003-2006 Stan Melax http://www.melax.com/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

//! Altered Rust adaptation of cbtConvexHull.cpp for Chrono's
//! ChConvexHullLibraryWrapper. Uses deterministic horizon cancellation
//! instead of mutable triangle pointers. Scalar operations stay in f32.
use super::scalar::V;
use crate::{
    math::Vec3,
    surface::{HullPoints, MeshMassProperties, TriangleMesh},
};
use std::collections::BTreeMap;

impl HullPoints {
    /// Mesh in original coordinates and mass properties about its centroid
    /// in the original axes, as in ChBodyEasyConvexHull before recentering.
    pub fn bullet_solid(&self, density: f64) -> Option<(TriangleMesh, MeshMassProperties)> {
        let mesh = self.bullet_mesh()?;
        let props = mesh.solid_properties(density)?;
        Some((mesh, props))
    }

    /// Build a Bullet-style approximation in source coordinates.
    /// In particular a point, segment or axis-aligned flat cloud becomes
    /// a finite box. Some near-extreme points can lie outside the result.
    /// Use [Self::triangulate] for the full precision containment query.
    pub fn bullet_mesh(&self) -> Option<TriangleMesh> {
        let points = cleanup(self.points())?;
        let mut faces = hull(&points)?;
        let mut remap = vec![usize::MAX; points.len()];
        let mut vertices = Vec::new();
        for i in faces.iter_mut().flatten() {
            if remap[*i] == usize::MAX {
                remap[*i] = vertices.len();
                let V(x, y, z) = points[*i];
                vertices.push(Vec3::new(x.into(), y.into(), z.into()));
            }
            *i = remap[*i];
        }
        let mesh = TriangleMesh::new(vertices, faces).ok()?;
        (mesh.is_closed() && mesh.signed_volume() > 0.).then_some(mesh)
    }
}

fn bounds(points: &[V]) -> Option<(V, V)> {
    let mut lo = *points.first()?;
    let mut hi = lo;
    for &V(x, y, z) in points {
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return None;
        }
        lo = V(lo.0.min(x), lo.1.min(y), lo.2.min(z));
        hi = V(hi.0.max(x), hi.1.max(y), hi.2.max(z));
    }
    let d = hi - lo;
    d.len().is_finite().then_some((d, lo + d * 0.5))
}

const FLAT: f32 = 1e-6;

fn thin(V(x, y, z): V, n: usize) -> bool {
    n < 3 || x < FLAT || y < FLAT || z < FLAT
}

fn replacement(V(x, y, z): V, c: V, second: bool) -> Vec<V> {
    // Bullet deliberately uses full spans as half-extents. On its second
    // pass an extent equal to FLAT is eligible for the shortest edge.
    let mut size = [x, y, z];
    let min = size
        .iter()
        .copied()
        .filter(|&v| v > FLAT || (second && v == FLAT))
        .reduce(f32::min);
    if let Some(min) = min {
        for v in &mut size {
            if *v < FLAT {
                *v = min * 0.05;
            }
        }
    } else {
        size = [0.01; 3];
    }
    let [a, b, d] = size;
    let mut result = Vec::new();
    for dz in [-d, d] {
        for (dx, dy) in [(-a, -b), (a, -b), (a, b), (-a, b)] {
            result.push(c + V(dx, dy, dz));
        }
    }
    result
}

fn mul(a: V, b: V) -> V {
    V(a.0 * b.0, a.1 * b.1, a.2 * b.2)
}

fn cleanup(input: &[Vec3]) -> Option<Vec<V>> {
    let points: Vec<_> = input.iter().copied().map(V::narrow).collect();
    let (size, center) = bounds(&points)?;
    if thin(size, points.len()) {
        return Some(replacement(size, center, false));
    }
    let inv = V(size.0.recip(), size.1.recip(), size.2.recip());
    let center = mul(center, inv);
    let mut out: Vec<V> = Vec::new();
    for v in points {
        let p = mul(v, inv);
        if let Some(old) = out.iter_mut().find(|&&mut q| {
            let V(x, y, z) = q - p;
            x.abs() < 0.001 && y.abs() < 0.001 && z.abs() < 0.001
        }) {
            if (p - center).sq() > (*old - center).sq() {
                *old = p;
            }
        } else {
            out.push(p);
        }
    }
    let (d, c) = bounds(&out)?;
    if thin(d, out.len()) {
        out = replacement(d, c, true);
    }
    for v in &mut out {
        *v = mul(*v, size);
    }
    Some(out)
}

struct Search<'a> {
    points: &'a [V],
    allowed: Vec<u8>,
    remaining: usize,
}

fn longer(a: V, b: V) -> V {
    if a.len() > b.len() {
        a.unit()
    } else {
        b.unit()
    }
}

impl Search<'_> {
    fn best(&mut self, d: V) -> Option<usize> {
        self.remaining = self.remaining.checked_sub(self.points.len())?;
        let mut best = None;
        let mut max = f32::NEG_INFINITY;
        for (i, &v) in self.points.iter().enumerate() {
            if self.allowed[i] != 0 {
                let dot = v.dot(d);
                if !dot.is_finite() {
                    return None;
                }
                if dot > max {
                    max = dot;
                    best = Some(i);
                }
            }
        }
        best
    }

    // maxdirsterid accepts a vertex only when it remains extreme in
    // two neighboring directions. Cache the decision across facets.
    fn stable(&mut self, d: V) -> Option<usize> {
        loop {
            let i = self.best(d)?;
            if self.allowed[i] == 3 {
                return Some(i);
            }
            let u = longer(d.cross(V(0., 0., 1.)), d.cross(V(0., 1., 0.)));
            let v = u.cross(d);
            let probe = |angle: i32| {
                let (s, c) = (angle as f32 * (std::f32::consts::TAU / 360.)).sin_cos();
                d + (u * s + v * c) * 0.025
            };
            let mut prev = None;
            for x in (0..=360).step_by(45) {
                let next = self.best(probe(x))?;
                if prev == Some(i) && next == i {
                    self.allowed[i] = 3;
                    return Some(i);
                }
                if let Some(mut m) = prev {
                    if m != next {
                        for xx in (x - 40..=x).step_by(5) {
                            let refined = self.best(probe(xx))?;
                            if m == i && refined == i {
                                self.allowed[i] = 3;
                                return Some(i);
                            }
                            m = refined;
                        }
                    }
                }
                prev = Some(next);
            }
            self.allowed[i] = 0;
        }
    }

    fn new_point(&mut self, d: V, used: &[usize]) -> Option<usize> {
        let v = self.stable(d)?;
        if !used.contains(&v) {
            return Some(v);
        }
        let v = self.stable(-d)?;
        (!used.contains(&v)).then_some(v)
    }

    fn simplex(&mut self) -> Option<[usize; 4]> {
        let dir = V(0.01, 0.02, 1.);
        let a = self.stable(dir)?;
        let b = self.stable(-dir)?;
        let p = self.points;
        let axis = p[a] - p[b];
        let dir = longer(V(1., 0.02, 0.).cross(axis), V(-0.02, 1., 0.).cross(axis));
        let c = self.new_point(dir, &[a, b])?;
        let d = self.new_point((p[c] - p[a]).cross(axis).unit(), &[a, b, c])?;
        let sign = (p[d] - p[a]).dot((p[b] - p[a]).cross(p[c] - p[a]));
        if sign == 0. {
            return None;
        }
        Some(if sign < 0. {
            [a, b, d, c]
        } else {
            [a, b, c, d]
        })
    }
}

struct Face {
    ids: [usize; 3],
    normal: V,
    rise: f32,
    vertex: Option<usize>,
}
impl Face {
    fn new(ids: [usize; 3], p: &[V]) -> Self {
        let [a, b, c] = ids.map(|i| p[i]);
        let cross = (b - a).cross(c - b);
        let normal = if cross.len() == 0. {
            V(1., 0., 0.)
        } else {
            cross.unit()
        };
        Self {
            ids,
            normal,
            rise: 0.,
            vertex: None,
        }
    }
    fn refresh(&mut self, s: &mut Search, used: &[bool]) -> Option<()> {
        let i = s.stable(self.normal)?;
        if !used[i] {
            self.vertex = Some(i);
            self.rise = self.normal.dot(s.points[i] - s.points[self.ids[0]]);
        }
        Some(())
    }
}

// Allocate new triangles in Bullet order. The three new faces for each
// removed triangle share the peak. Oppositely oriented pairs cancel.
fn extrude(
    faces: &mut Vec<Face>,
    p: &[V],
    k: usize,
    center: V,
    eps: f32,
    remaining: &mut usize,
) -> Option<()> {
    *remaining = remaining.checked_sub(faces.len())?;
    let mut rim = Vec::new();
    let mut edges = BTreeMap::new();
    let mut removed = vec![false; faces.len()];
    let mut remove = |i: usize, rim: &mut Vec<Option<[usize; 3]>>| -> Option<()> {
        let [a, b, c] = faces[i].ids;
        if removed[i] {
            return None;
        }
        removed[i] = true;
        for (u, v) in [(b, c), (c, a), (a, b)] {
            if let Some(j) = edges.remove(&(v, u)) {
                rim[j] = None;
            } else {
                if edges.insert((u, v), rim.len()).is_some() {
                    return None;
                }
                rim.push(Some([k, u, v]));
            }
        }
        Some(())
    };
    for (i, f) in faces.iter().enumerate().rev() {
        if f.normal.dot(p[k] - p[f.ids[0]]) > 0.01 * eps {
            remove(i, &mut rim)?;
        }
    }
    // Expand the rim across a flipped or very thin new face.
    let mut neighbors = None;
    loop {
        *remaining = remaining.checked_sub(rim.len())?;
        let bad = rim.iter().rev().flatten().find(|&&ids| {
            let [a, b, c] = ids.map(|i| p[i]);
            let cross = (b - a).cross(c - b);
            cross.len() < eps * eps * 0.1 || cross.unit().dot(center - a) > 0.01 * eps
        });
        let Some(&[_, a, b]) = bad else {
            break;
        };
        let map = neighbors.get_or_insert_with(|| {
            let mut m = BTreeMap::new();
            for (i, face) in faces.iter().enumerate() {
                let [x, y, z] = face.ids;
                for edge in [(x, y), (y, z), (z, x)] {
                    m.insert(edge, i);
                }
            }
            m
        });
        let id = *map.get(&(b, a))?;
        remove(id, &mut rim)?;
    }
    let mut i = 0;
    faces.retain(|_| {
        i += 1;
        !removed[i - 1]
    });
    let first = faces.len();
    faces.extend(rim.into_iter().flatten().map(|ids| Face::new(ids, p)));
    (faces.len() >= first + 3 && faces.len() <= 2 * p.len()).then_some(())
}

fn hull(p: &[V]) -> Option<Vec<[usize; 3]>> {
    let eps = bounds(p)?.0.len() * 0.001;
    let mut s = Search {
        points: p,
        allowed: vec![1; p.len()],
        remaining: 1 << 26,
    };
    let [a, b, c, d] = s.simplex()?;
    let center = (p[a] + p[b] + p[c] + p[d]) * 0.25;
    let mut used = vec![false; p.len()];
    let mut faces = Vec::new();
    for ids in [[c, d, b], [d, c, a], [a, b, d], [b, a, c]] {
        let mut f = Face::new(ids, p);
        f.refresh(&mut s, &used)?;
        faces.push(f);
    }
    for i in [a, b, c, d] {
        used[i] = true;
    }
    loop {
        let mut peak = None;
        let mut rise = eps;
        for f in &faces {
            if f.rise > rise {
                rise = f.rise;
                peak = f.vertex;
            }
        }
        let Some(k) = peak else {
            break;
        };
        if used[k] {
            return None;
        }
        used[k] = true;
        extrude(&mut faces, p, k, center, eps, &mut s.remaining)?;
        for f in faces.iter_mut().rev() {
            if f.vertex.is_some() {
                break;
            }
            f.refresh(&mut s, &used)?;
        }
    }
    Some(faces.into_iter().map(|f| f.ids).collect())
}
