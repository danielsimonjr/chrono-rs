/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/
//! Altered Rust port of cbtSubsimplexConvexCast for point rays against
//! Chrono primitive collision shapes. This reproduces Bullet's f32
//! convergence threshold and does not compute analytic roots.

use super::{
    bullet_queries::InvalidQuery,
    scalar::{Core, Transform, V},
    simplex::Simplex,
    Capsule, Cuboid, Cylinder, Primitive, Sphere,
};
use crate::math::{Frame, Vec3};

#[derive(Debug, Clone, Copy)]
pub enum RayPrimitive {
    Sphere(f64),
    /// Box and safe margin, excluding the collision envelope.
    Box(Cuboid, f64),
    Capsule(Capsule),
    /// Cylinder and safe margin, excluding the collision envelope.
    Cylinder(Cylinder, f64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrimitiveHit {
    /// World witness after subtracting the envelope along the unit normal.
    pub point: Vec3,
    pub normal: Vec3,
    /// Fraction on the padded shape, before correcting the witness.
    pub fraction: f64,
}

// The box uses sharp outer vertices. Cylinder and rounded shapes
// add a normalized support offset to the core in local coordinates.
fn support(core: Core, margin: f32, d: V) -> V {
    if let Core::Box(h) = core {
        return Core::Box(h + V(margin, margin, margin)).support(d);
    }
    let base = if matches!(core, Core::Capsule { .. }) && d.sq() < 1e-4 {
        core.support(V(1., 0., 0.))
    } else {
        core.support(d)
    };
    if margin == 0. {
        return base;
    }
    let n = if d.sq() < f32::EPSILON * f32::EPSILON {
        V(-1., -1., -1.)
    } else {
        d
    };
    base + n.unit() * margin
}

/// Cast against one primitive at the supplied pose, including its fresh
/// Bullet proxy bounds. An interior start or exact end fraction is a miss.
/// Non-finite, invalid or coincident scalar endpoints return an error.
pub fn primitive_ray(
    from: Vec3,
    to: Vec3,
    frame: Frame,
    shape: RayPrimitive,
    envelope: f64,
) -> Result<Option<PrimitiveHit>, InvalidQuery> {
    let (shape, safe) = match shape {
        RayPrimitive::Sphere(r) => (Primitive::Sphere(Sphere::new(r).ok_or(InvalidQuery)?), 0.),
        RayPrimitive::Box(b, m) => (Primitive::Cuboid(b), m),
        RayPrimitive::Cylinder(c, m) => (Primitive::Cylinder(c), m),
        RayPrimitive::Capsule(c) => (Primitive::Capsule(c), 0.),
    };
    let margin = safe as f32 + envelope as f32;
    let (a, b) = (V::narrow(from), V::narrow(to));
    let r = b - a;
    if safe < 0. || envelope < 0. || !margin.is_finite() || !r.sq().is_normal() {
        return Err(InvalidQuery);
    }
    let env = f64::from(envelope as f32);
    // Chrono adds the envelope before casting each dimension to f32.
    let shape = shape.expanded(env).ok_or(InvalidQuery)?;
    let (core, rounding) = shape.scalar_core(0., margin).ok_or(InvalidQuery)?;
    let tr = Transform::new(frame).ok_or(InvalidQuery)?;
    core_ray([a, b], tr, core, rounding, env)
}

/// Cast from `a` to `b` against a convex core with the support margin `rounding`, which includes the envelope `env`.
pub(super) fn core_ray(
    [a, b]: [V; 2],
    mut tr: Transform,
    core: Core,
    rounding: f32,
    env: f64,
) -> Result<Option<PrimitiveHit>, InvalidQuery> {
    let r = b - a;
    let bounds = core.bounds(&tr, rounding).ok_or(InvalidQuery)?.aabb();
    if !bounds.min.is_finite()
        || !bounds.max.is_finite()
        || !super::ray::slab_test(a, r).map_err(|_| InvalidQuery)?(bounds)
    {
        return Ok(None);
    }
    let center = tr.origin;
    let vertex = |tr: &Transform, d| tr.apply(support(core, rounding, tr.inverse_rotate(d)));
    let lerp = |t: f32| a * (1. - t) + b * t;
    let mut simplex = Simplex::default();
    let mut v = a - vertex(&tr, r);
    let mut origin = a;
    let mut normal = V::default();
    let mut t = 0.;
    for _ in 0..32 {
        if !v.sq().is_finite() {
            return Err(InvalidQuery);
        }
        if v.sq() <= 1e-4 {
            break;
        }
        let p = origin;
        let q = vertex(&tr, v);
        let w = p - q;
        let vw = v.dot(w);
        if !vw.is_finite() {
            return Err(InvalidQuery);
        }
        if vw > 0. {
            let vr = v.dot(r);
            if vr >= -(f32::EPSILON * f32::EPSILON) {
                return Ok(None);
            }
            t -= vw / vr;
            if t >= 1. {
                return Ok(None);
            }
            normal = v;
            origin = lerp(t);
            // Even a stationary shape interpolates both origins in f32.
            tr.origin = center * (1. - t) + center * t;
        }
        // The current support pair predates any advance above. Bullet
        // retains the simplex between advances and skips repeated vertices.
        if !simplex.contains(w) {
            let Some(axis) = simplex.push(p, q) else {
                break;
            };
            v = axis;
        }
    }
    if normal.sq() < f32::EPSILON * f32::EPSILON {
        return Ok(None);
    }
    let n = normal.unit();
    if n.dot(r) >= 0. {
        return Ok(None);
    }
    let normal = n.unit().widened().normalized();
    let point = lerp(t).widened() - normal * env;
    if !point.is_finite() || !normal.is_finite() {
        return Err(InvalidQuery);
    }
    Ok(Some(PrimitiveHit {
        point,
        normal,
        fraction: t.into(),
    }))
}
