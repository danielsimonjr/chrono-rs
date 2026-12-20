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
//! Altered scalar Rust ports of cbtSphereSphereCollisionAlgorithm and the
//! segment specializations of cbtConvexConvexAlgorithm.
use crate::geometry::{
    scalar::{Core, Transform, V},
    ScalarContact,
};

fn point(b: V, normal: V, distance: f32) -> ScalarContact {
    ScalarContact {
        point_a: (b + normal * distance).widened(),
        point_b: b.widened(),
        normal_on_b: normal.widened(),
        distance: distance.into(),
    }
}

pub(super) fn spheres([a, b]: &[Transform; 2], [ra, rb]: [f32; 2]) -> Option<ScalarContact> {
    let diff = a.origin - b.origin;
    let len = diff.len();
    if len > ra + rb {
        return None;
    }
    let n = if len > f32::EPSILON {
        diff * len.recip()
    } else {
        V(1., 0., 0.)
    };
    Some(point(b.origin + n * rb, n, len - (ra + rb)))
}

fn segment(shape: Core, frame: &Transform) -> (V, f32) {
    let [x, y, z] = frame.rows;
    match shape {
        Core::Capsule { half_height } => (V(x.2, y.2, z.2), half_height),
        // Bullet assigns the zero-length segment its local Y axis.
        Core::Sphere => (V(x.1, y.1, z.1), 0.),
        _ => unreachable!(),
    }
}

// The first tangent returned by cbtPlaneSpace1.
fn tangent(V(x, y, z): V) -> V {
    if z.abs() > std::f32::consts::FRAC_1_SQRT_2 {
        V(0., -z, y) * (y * y + z * z).sqrt().recip()
    } else {
        V(-y, x, 0.) * (x * x + y * y).sqrt().recip()
    }
}

pub(super) fn capsules(
    [first, second]: [Core; 2],
    [a, b]: &[Transform; 2],
    [ra, rb]: [f32; 2],
    threshold: f32,
) -> Option<ScalarContact> {
    let (u, ha) = segment(first, a);
    let (v, hb) = segment(second, b);
    let delta = b.origin - a.origin;
    let uv = u.dot(v);
    let du = u.dot(delta);
    let dv = v.dot(delta);
    let denom = 1. - uv * uv;
    // Parallel segments start at the midpoint of A, even if another
    // pair of points would minimize the distance equally well.
    let mut ta = if denom == 0. {
        0.
    } else {
        ((du - dv * uv) / denom).clamp(-ha, ha)
    };
    let mut tb = ta * uv - dv;
    if tb < -hb || tb > hb {
        tb = tb.clamp(-hb, hb);
        ta = (tb * uv + du).clamp(-ha, ha);
    }
    let offset_b = v * tb;
    let separation = delta - u * ta + offset_b;
    let distance = separation.len() - ra - rb;
    if distance >= threshold {
        return None;
    }
    let n = if separation.sq() <= f32::EPSILON * f32::EPSILON {
        tangent(u)
    } else {
        -separation.unit()
    };
    Some(point(b.origin + offset_b + n * rb, n, distance))
}
