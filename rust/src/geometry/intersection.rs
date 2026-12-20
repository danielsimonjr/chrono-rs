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

//! Altered Rust port of the independent libccd check in cbtGjkPairDetector.cpp.
//! See rust/libccd-LICENSE for the original libccd BSD terms.
//! This only requests a penetration query. It does not supply a distance or
//! reuse the subsequent Voronoi simplex.

use super::scalar::V;

const ZERO: V = V(0., 0., 0.);

fn zero(x: f32) -> bool {
    x.abs() < f32::EPSILON
}

fn equal(a: f32, b: f32) -> bool {
    let diff = (a - b).abs();
    zero(diff) || diff < f32::EPSILON * a.abs().max(b.abs())
}

fn same(a: V, b: V) -> bool {
    equal(a.0, b.0) && equal(a.1, b.1) && equal(a.2, b.2)
}

// Bullet's triangle fallback requests a witness for the last two edges,
// changing the order of operations for interior segment projections.
fn segment_sq(p: V, start: V, end: V, witness: bool) -> f32 {
    let d = end - start;
    let a = start - p;
    let t = -a.dot(d) / d.sq();
    if t < 0. || zero(t) {
        a.sq()
    } else if t > 1. || equal(t, 1.) {
        (end - p).sq()
    } else if witness {
        (d * t + start - p).sq()
    } else {
        (d * t + a).sq()
    }
}

fn triangle_sq(point: V, origin: V, b: V, c: V) -> f32 {
    let ab = b - origin;
    let ac = c - origin;
    let a = origin - point;
    // cbtVec3PointTriDist2 promotes dot products to double for the solve,
    // but passes the resulting coordinates to float comparison helpers.
    let u = f64::from(a.sq());
    let v = f64::from(ab.sq());
    let w = f64::from(ac.sq());
    let p = f64::from(a.dot(ab));
    let q = f64::from(a.dot(ac));
    let r = f64::from(ab.dot(ac));
    let s = (q * r - w * p) / (w * v - r * r);
    let t = (-s * r - q) / w;
    let below_one = |x: f64| x < 1. || equal(x as f32, 1.);
    let inside = |x: f64| (x > 0. || zero(x as f32)) && below_one(x);
    if inside(s) && inside(t) && below_one(t + s) {
        return (s * s * v + t * t * w + 2. * s * t * r + 2. * s * p + 2. * t * q + u) as f32;
    }
    let mut best = segment_sq(point, origin, b, false);
    for d in [
        segment_sq(point, origin, c, true),
        segment_sq(point, b, c, true),
    ] {
        if d < best {
            best = d;
        }
    }
    best
}

// Store the newest vertex first. A fourth support is reduced immediately.
enum Simplex {
    Point(V),
    Edge(V, V),
    Face(V, V, V),
}

enum Step {
    Hit,
    Miss,
    Next(Simplex, V),
}

fn edge(a: V, b: V) -> Step {
    let ab = b - a;
    let dot = ab.dot(-a);
    let n = ab.cross(-a);
    if zero(n.sq()) && dot > 0. {
        Step::Hit
    } else if zero(dot) || dot < 0. {
        Step::Next(Simplex::Point(a), -a)
    } else {
        Step::Next(Simplex::Edge(a, b), n.cross(ab))
    }
}

fn face(a: V, b: V, c: V) -> Step {
    if zero(triangle_sq(ZERO, a, b, c)) {
        return Step::Hit;
    }
    if same(a, b) || same(a, c) {
        return Step::Miss;
    }
    let ab = b - a;
    let ac = c - a;
    let n = ab.cross(ac);
    let towards_origin = |v: V| {
        let dot = v.dot(-a);
        zero(dot) || dot > 0.
    };
    if towards_origin(n.cross(ac)) {
        if towards_origin(ac) {
            return Step::Next(Simplex::Edge(a, c), ac.cross(-a).cross(ac));
        }
    } else if !towards_origin(ab.cross(n)) {
        return if towards_origin(n) {
            Step::Next(Simplex::Face(a, b, c), n)
        } else {
            Step::Next(Simplex::Face(a, c, b), -n)
        };
    }
    if towards_origin(ab) {
        Step::Next(Simplex::Edge(a, b), ab.cross(-a).cross(ab))
    } else {
        Step::Next(Simplex::Point(a), -a)
    }
}

fn sign(x: f32) -> i8 {
    if zero(x) {
        0
    } else if x < 0. {
        -1
    } else {
        1
    }
}

fn tetrahedron(a: V, b: V, c: V, d: V) -> Step {
    // Bullet rejects this degeneracy before testing the four faces.
    if zero(triangle_sq(a, b, c, d)) {
        return Step::Miss;
    }
    if [(a, b, c), (a, c, d), (a, b, d), (b, c, d)]
        .into_iter()
        .any(|(x, y, z)| zero(triangle_sq(ZERO, x, y, z)))
    {
        return Step::Hit;
    }
    let ab = b - a;
    let ac = c - a;
    let ad = d - a;
    let outside = |n: V, opposite: V| sign(n.dot(-a)) != sign(n.dot(opposite));
    if outside(ac.cross(ad), ab) {
        face(a, c, d)
    } else if outside(ad.cross(ab), ac) {
        face(a, d, b)
    } else if outside(ab.cross(ac), ad) {
        face(a, b, c)
    } else {
        Step::Hit
    }
}

/// The scalar distance path supplies A(-axis), B(axis). The intersection
/// path uses the opposite axis, starting with Minkowski support along +X.
pub(super) fn intersects(support: impl Fn(V) -> (V, V)) -> bool {
    let difference = |direction: V| {
        let (p, q) = support(-direction);
        p - q
    };
    let initial = difference(V(1., 0., 0.));
    let mut simplex = Simplex::Point(initial);
    let mut dir = -initial;
    for _ in 0..1000 {
        let a = difference(dir);
        if a.dot(dir) < 0. {
            return false;
        }
        let step = match simplex {
            Simplex::Point(b) => edge(a, b),
            Simplex::Edge(b, c) => face(a, b, c),
            Simplex::Face(b, c, d) => tetrahedron(a, b, c, d),
        };
        match step {
            Step::Hit => return true,
            Step::Miss => return false,
            Step::Next(next, direction) => {
                // This squared threshold also subsumes cbtVector3::fuzzyZero.
                if direction.sq() < f32::EPSILON {
                    return false;
                }
                simplex = next;
                dir = direction;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    const X: V = V(1., 0., 0.);
    const Y: V = V(0., 1., 0.);
    const Z: V = V(0., 0., 1.);

    #[test]
    fn positive_x_seed_and_segment_decisions() {
        let interval = |center: f32| {
            let first = std::cell::Cell::new(true);
            intersects(|axis| {
                if first.replace(false) {
                    assert_eq!(axis.0, -1.);
                }
                let end = if axis.0 > 0. { -1. } else { 1. };
                (X * end, X * center)
            })
        };
        assert!(interval(0.5));
        assert!(!interval(1.25));
        // Landing exactly on an endpoint yields a zero search direction.
        assert!(!interval(1.));
        assert!(!interval(-1.));
    }

    #[test]
    fn face_and_volume_contact_respect_degeneracy_order() {
        assert!(matches!(face(X, Y, -X - Y), Step::Hit));
        assert!(matches!(face(X, Y, X), Step::Miss));
        assert!(matches!(tetrahedron(X, Y, Z, -X - Y - Z), Step::Hit));
        assert!(matches!(tetrahedron(Z, X, Y, -X - Y), Step::Hit));
        assert!(matches!(tetrahedron(X, X, Y, -X - Y), Step::Miss));
    }
}
