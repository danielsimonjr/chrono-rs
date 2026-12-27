/*
***CHRONO***
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If
you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not
required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original
software.
3. This notice may not be removed or altered from any source distribution.
*/
//! Rust adaptation of Chrono's cbtChTriangleShape::rayTest.
//! Endpoints, poses and returned fractions have Bullet scalar precision.
//! Triangle coordinates and intersection arithmetic use double precision.

use super::{
    scalar::{Transform, V},
    Aabb, CollisionMesh, PrimitiveHit,
};
use crate::math::{Frame, Vec3};

pub(crate) struct Segment {
    from: V,
    to: V,
}

// cbtRayAabb2 in the local frame of a compound shape. Bullet uses
// a large positive inverse for parallel axes, including rays that
// lie exactly on an upper bound of two neighboring leaves.
pub(super) fn slab_test(a: V, delta: V) -> Result<impl Fn(Aabb) -> bool, ()> {
    let dir = delta.unit();
    let length = dir.dot(delta);
    if !length.is_finite() || length <= 0. {
        return Err(());
    }
    let inv = [dir.0, dir.1, dir.2].map(|v| if v == 0. { 1e18 } else { v.recip() });
    Ok(move |bounds: Aabb| {
        let lo = V::narrow(bounds.min) - a;
        let hi = V::narrow(bounds.max) - a;
        let mut enter = f32::NEG_INFINITY;
        let mut exit = f32::INFINITY;
        for ((l, h), r) in [(lo.0, hi.0), (lo.1, hi.1), (lo.2, hi.2)]
            .into_iter()
            .zip(inv)
        {
            let (near, far) = if r < 0. { (h, l) } else { (l, h) };
            enter = enter.max(near * r);
            exit = exit.min(far * r);
        }
        enter <= exit && enter < length && exit > 0.
    })
}

impl Segment {
    pub(super) fn ends(&self) -> [V; 2] {
        [self.from, self.to]
    }

    pub(crate) fn new(from: Vec3, to: Vec3) -> Option<Self> {
        let (from, to) = (V::narrow(from), V::narrow(to));
        ((to - from).sq().is_normal()).then_some(Self { from, to })
    }

    pub(crate) fn cast(
        &self,
        mesh: &CollisionMesh,
        frame: Frame,
        sweep: f64,
        envelope: f64,
    ) -> Result<Option<PrimitiveHit>, ()> {
        let hit = self.cast_face(mesh, frame, sweep, envelope)?;
        Ok(hit.map(|(_, hit)| hit))
    }

    /// The closest hit with the index of its face.
    pub(crate) fn cast_face(
        &self,
        mesh: &CollisionMesh,
        frame: Frame,
        sweep: f64,
        envelope: f64,
    ) -> Result<Option<(usize, PrimitiveHit)>, ()> {
        let transform = Transform::new(frame).ok_or(())?;
        let origin = transform.origin.widened();
        let [x, y, z] = transform.rows.map(V::widened);
        let margin = sweep as f32 + envelope as f32;
        if !origin.is_finite() || !margin.is_finite() || sweep < 0. || envelope < 0. {
            return Err(());
        }
        let margins = [envelope as f32, sweep as f32];
        let world = mesh
            .scalar_proxy_bounds(frame, margins[0], margins[1])
            .ok_or(())?;
        if !slab_test(self.from, self.to - self.from)?(world) {
            return Ok(None);
        }
        let a = transform.inverse_rotate(self.from - transform.origin);
        let b = transform.inverse_rotate(self.to - transform.origin);
        let start = self.from.widened();
        let direction = self.to.widened() - start;
        let mut fraction = 1_f32;
        let mut hit = None;
        let faces = mesh.ray_faces(margins, slab_test(a, b - a)?).ok_or(())?;
        for id in faces {
            let face = mesh.faces()[id];
            let vertices = face.map(|i| {
                let v = mesh.vertices()[i];
                origin + Vec3::new(x.dot(v), y.dot(v), z.dot(v))
            });
            if !vertices.iter().all(|&v| V::narrow(v).widened().is_finite()) {
                return Err(());
            }
            let Some((t, normal)) = triangle(start, direction, vertices, margin.into()) else {
                continue;
            };
            let t = t as f32;
            if t < fraction {
                fraction = t;
                let normal = V::narrow(normal.normalized()).widened().normalized();
                let center = (self.from * (1. - t) + self.to * t).widened();
                let point = center - normal * f64::from(envelope as f32);
                if !point.is_finite() || !normal.is_finite() {
                    return Err(());
                }
                let entry = PrimitiveHit {
                    point,
                    normal,
                    fraction: t.into(),
                };
                hit = Some((id, entry));
            }
        }
        Ok(hit)
    }
}

// Evaluate a shared edge in one canonical order. Adjacent triangles
// see exactly opposite signed volumes, even at grazing incidence.
fn crosses([a, b, c]: [Vec3; 3], q: Vec3, d: Vec3) -> bool {
    let volume = |u: Vec3, v: Vec3| {
        if [v.x, v.y, v.z] < [u.x, u.y, u.z] {
            -(v - q).cross(u - q).dot(d)
        } else {
            (u - q).cross(v - q).dot(d)
        }
    };
    let w = [volume(a, b), volume(b, c), volume(c, a)];
    w.iter().all(|&x| x >= 0.) || w.iter().all(|&x| x <= 0.)
}

// Entry root of a t² + 2 b t + c = 0.
fn entry(a: f64, b: f64, c: f64) -> Option<f64> {
    let disc = b * b - a * c;
    (a > 0. && disc >= 0.).then(|| (-b - disc.sqrt()) / a)
}

fn triangle(start: Vec3, d: Vec3, v: [Vec3; 3], r: f64) -> Option<(f64, Vec3)> {
    let [a, b, c] = v;
    let area = (b - a).cross(c - a);
    let length = area.norm_squared().sqrt();
    if length == 0. {
        return None;
    }
    let mut n = area * (1. / length);
    let h = (start - a).dot(n);
    if h < 0. {
        n = -n;
    }
    let h = h.abs();
    let edges = [(a, b - a), (b, c - b), (c, a - c)];
    // Reject entry from within this triangle's own swept layer. A
    // different triangle in the same shell can still be hit later.
    if h <= r && crosses(v, start, n) {
        return None;
    }
    for (p, e) in edges {
        let offset = start - p;
        let u = (offset.dot(e) / e.norm_squared()).clamp(0., 1.);
        if (offset - e * u).norm_squared() <= r * r {
            return None;
        }
    }
    let mut best = 1.;
    let mut normal = None;
    let rate = d.dot(n);
    if rate < 0. {
        let t = (r - h) / rate;
        if (0.0..best).contains(&t) && crosses(v, start - n * r, d) {
            best = t;
            normal = Some(n);
        }
    }
    if r > 0. {
        for (p, e) in edges {
            let w = start - p;
            let ee = e.norm_squared();
            let u = w.cross(e);
            let z = d.cross(e);
            if let Some(t) = entry(z.norm_squared(), u.dot(z), u.norm_squared() - r * r * ee) {
                let delta = start + d * t - p;
                let along = delta.dot(e) / ee;
                if (0.0..best).contains(&t) && (0.0..=1.).contains(&along) {
                    normal = Some(delta - e * along);
                    best = t;
                }
            }
            if let Some(t) = entry(d.norm_squared(), w.dot(d), w.norm_squared() - r * r) {
                if (0.0..best).contains(&t) {
                    normal = Some(start + d * t - p);
                    best = t;
                }
            }
        }
    }
    Some((best, normal?))
}
