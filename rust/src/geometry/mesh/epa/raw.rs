/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2008 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not
claim that you wrote the original software. If you use this software in a
product, an acknowledgment in the product documentation would be appreciated
but is not required.
2. Altered source versions must be plainly marked as such, and must not be
misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

/*
GJK-EPA collision solver by Nathanael Presson, 2008
*/
/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2006 Erwin Coumans  http://continuousphysics.com/Bullet/

EPA Copyright (c) Ricardo Padrela 2006

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not claim that you wrote the original software. If you use this software in a product, an acknowledgment in the product documentation would be appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/
//! Altered scalar port of cbtGjkEpa2.cpp and the guess sequence from
//! cbtGjkEpaPenetrationDepthSolver.cpp.
use super::{epa, Core, Pair, Sample, ACCURACY, V};
use crate::geometry::scalar::Transform;

// Bullet expands the determinant in this order, even on nearly flat faces.
fn det(a: V, b: V, c: V) -> f32 {
    a.1 * b.2 * c.0 + a.2 * b.0 * c.1 - a.0 * b.2 * c.1 - a.1 * b.0 * c.2 + a.0 * b.1 * c.2
        - a.2 * b.1 * c.0
}

const X: V = V(1., 0., 0.);
const Y: V = V(0., 1., 0.);
const Z: V = V(0., 0., 1.);

fn safe(v: V) -> V {
    if v.sq() >= f32::EPSILON * f32::EPSILON {
        v.unit()
    } else {
        X
    }
}

fn columns([x, y, z]: [V; 3]) -> [V; 3] {
    [V(x.0, y.0, z.0), V(x.1, y.1, z.1), V(x.2, y.2, z.2)]
}

/// Already recentered input transforms. Both witnesses are in centered
/// world space, but Bullet's cached axis is in the first shape's frame.
pub(in crate::geometry) fn penetration(
    left: Core,
    mesh: &Transform,
    primitive: &Transform,
    core: Core,
    mesh_first: bool,
    mesh_margin: f32,
    primitive_margin: f32,
) -> Option<(V, V, V, bool)> {
    let (first, second) = if mesh_first {
        (mesh, primitive)
    } else {
        (primitive, mesh)
    };
    let delta = second.origin - first.origin;
    let pair = Pair {
        left,
        core,
        primitive_first: !mesh_first,
        shift: first.inverse_rotate(delta),
        r: columns(mesh.rows).map(|axis| primitive.inverse_rotate(axis)),
        mesh_radius: mesh_margin,
        primitive_margin,
    };
    for guess in [
        safe(delta),
        safe(-delta),
        Z,
        Y,
        X,
        X + Y,
        X + Y + Z,
        Y + Z,
        X + Z,
    ] {
        for margins in [true, false] {
            let Some((a, b, axis)) = solve(&pair, guess, margins) else {
                continue;
            };
            let (a, b) = (first.apply(a), first.apply(b));
            return (a.sq().is_finite() && b.sq().is_finite() && axis.sq().is_finite())
                .then_some((a, b, axis, margins));
        }
    }
    None
}

// A retained vertex may have zero weight. Keeping it in the simplex is
// essential for the next reduction and for the initial EPA tetrahedron.
#[derive(Default)]
struct Projection {
    d2: f32,
    weight: [Option<f32>; 4],
}
impl Projection {
    fn segment(a: V, b: V, i: usize, j: usize) -> Option<Self> {
        let e = b - a;
        if e.sq() == 0. {
            return None;
        }
        let t = -a.dot(e) / e.sq();
        let mut p = Self::default();
        p.d2 = if t >= 1. {
            p.weight[j] = Some(1.);
            b.sq()
        } else if t <= 0. {
            p.weight[i] = Some(1.);
            a.sq()
        } else {
            p.weight[i] = Some(1. - t);
            p.weight[j] = Some(t);
            (a + e * t).sq()
        };
        Some(p)
    }
    fn triangle(v: [V; 3], ids: [usize; 3]) -> Option<Self> {
        let [a, b, c] = v;
        let n = (a - b).cross(b - c);
        let sq = n.sq();
        if sq == 0. {
            return None;
        }
        let mut best = None;
        for i in 0..3 {
            let j = (i + 1) % 3;
            if v[i].dot((v[i] - v[j]).cross(n)) > 0. {
                let p = Self::segment(v[i], v[j], ids[i], ids[j])?;
                if best.as_ref().is_none_or(|old: &Self| p.d2 < old.d2) {
                    best = Some(p);
                }
            }
        }
        if best.is_some() {
            return best;
        }
        let q = n * (a.dot(n) / sq);
        let x = (b - c).cross(b - q).len() / n.len();
        let y = (c - a).cross(c - q).len() / n.len();
        let mut result = Self {
            d2: q.sq(),
            ..Self::default()
        };
        result.weight[ids[0]] = Some(x);
        result.weight[ids[1]] = Some(y);
        result.weight[ids[2]] = Some(1. - (x + y));
        Some(result)
    }
    fn tetra([a, b, c, d]: [V; 4]) -> Option<Self> {
        let volume = det(a - d, b - d, c - d);
        if volume == 0. || volume * a.dot((b - c).cross(a - b)) > 0. {
            return None;
        }
        let v = [a, b, c];
        let mut best = None;
        for i in 0..3 {
            let j = (i + 1) % 3;
            if volume * d.dot((v[i] - d).cross(v[j] - d)) > 0. {
                let p = Self::triangle([v[i], v[j], d], [i, j, 3])?;
                if best.as_ref().is_none_or(|old: &Self| p.d2 < old.d2) {
                    best = Some(p);
                }
            }
        }
        // Full rank is terminal. The weights will not be consumed.
        best.or(Some(Self {
            d2: 0.,
            weight: [Some(0.); 4],
        }))
    }
}

// Extend a lower-rank touching simplex using the same coordinate axes and
// orientation as GJK::EncloseOrigin. Recursion is bounded by rank four.
fn enclose(pair: &Pair, points: &mut Vec<Sample>) -> Option<[Sample; 4]> {
    let a = points[0].p;
    let b = points[1].p;
    if points.len() == 4 {
        let mut seed: [Sample; 4] = points.as_slice().try_into().ok()?;
        let [_, _, c, d] = seed.map(|s| s.p);
        let volume = det(a - d, b - d, c - d);
        if volume == 0. {
            return None;
        }
        if volume < 0. {
            seed.swap(0, 1);
        }
        return Some(seed);
    }
    let axes = if points.len() == 3 {
        [(b - a).cross(points[2].p - a), V::default(), V::default()]
    } else {
        [X, Y, Z].map(|axis| (b - a).cross(axis))
    };
    for n in axes {
        if n.sq() > 0. {
            for d in [n, -n] {
                points.push(pair.support(d));
                let seed = enclose(pair, points);
                points.pop();
                if seed.is_some() {
                    return seed;
                }
            }
        }
    }
    None
}

fn solve(pair: &Pair, guess: V, margins: bool) -> Option<(V, V, V)> {
    let first = pair.sample(if margins { guess } else { -guess }, margins);
    let mut points = Vec::with_capacity(4);
    points.push(first);
    let mut weights = [1., 0., 0., 0.];
    let mut last = [first.p; 4];
    let mut ray = first.p;
    let mut alpha = 0_f32;
    let mut inside = false;
    for iteration in 0..128 {
        let len = ray.len();
        if !len.is_finite() {
            return None;
        }
        if len < ACCURACY {
            inside = true;
            break;
        }
        let s = pair.sample(-ray, margins);
        if last.iter().any(|&v| (v - s.p).sq() < ACCURACY) {
            break;
        }
        last[(iteration + 1) % 4] = s.p;
        alpha = alpha.max(ray.dot(s.p) / len);
        if len - alpha <= ACCURACY * len {
            break;
        }
        let a = points[0].p;
        let projection = match points.as_slice() {
            [_] => Projection::segment(a, s.p, 0, 1),
            [_, b] => Projection::triangle([a, b.p, s.p], [0, 1, 2]),
            [_, b, c] => Projection::tetra([a, b.p, c.p, s.p]),
            _ => return None,
        };
        let Some(projection) = projection else {
            break;
        };
        if iteration == 127 {
            return None;
        }
        points.push(s);
        if projection.weight.iter().all(Option::is_some) {
            inside = true;
            break;
        }
        ray = V::default();
        let mut count = 0;
        for (i, weight) in projection.weight.into_iter().enumerate() {
            if let Some(t) = weight {
                points[count] = points[i];
                weights[count] = t;
                ray = ray + points[i].p * t;
                count += 1;
            }
        }
        points.truncate(count);
    }
    if inside != margins {
        return None;
    }
    if !inside {
        let mut a = V::default();
        let mut b = V::default();
        for (s, t) in points.iter().zip(weights) {
            a = a + s.a * t;
            b = b + s.b * t;
        }
        let d = a - b;
        return Some((a, b, if d.len() > ACCURACY { d.unit() } else { d }));
    }
    if points.len() > 1 {
        if let Some(seed) = enclose(pair, &mut points) {
            if let Some((a, n, d)) = epa(pair, seed, true) {
                return Some((a, a - n * d, -n));
            }
            // The initial hull could not be constructed after orientation.
            points[0] = seed[0];
        }
    }
    // EPA's fallback uses one support point and zero penetration.
    Some((points[0].a, points[0].a, -guess.unit()))
}

#[cfg(test)]
mod tests {
    use super::*;

    const TRI: [V; 3] = [V(0., 0., 0.), V(2., 0., 0.), V(0., 2., 0.)];
    const HALF: V = V(0.25, 0.125, 0.1875);

    #[test]
    fn raw_centered_box_witnesses_match_single_precision_bullet() {
        // mesh-refresh.sh, box trial 1. These are the outputs of
        // calcPenDepth before GJK normal correction or manifold refresh.
        let shift = V(0.25, 0.25, 0.07421875);
        let mesh = Transform {
            origin: -shift,
            rows: [X, Y, Z],
        };
        let body = Transform {
            origin: shift,
            rows: [X, Y, Z],
        };
        let (a, b, axis, inside) = penetration(
            Core::Triangle(TRI),
            &mesh,
            &body,
            Core::Box(HALF),
            true,
            0.,
            0.,
        )
        .unwrap();
        assert!(inside);
        assert_eq!((a - V(0.23888889, 0.30555558, -0.07421875)).sq(), 0.);
        assert_eq!((b - V(0.23888889, 0.30555558, -0.11328125)).sq(), 0.);
        assert_eq!((axis + Z).sq(), 0.);
    }

    #[test]
    fn rotated_contacts_keep_cached_axis_in_first_shape_frame() {
        // The sheet points along world X, the box remains axis aligned.
        // Separated cores fall back to the margin-free distance query.
        for gap in [-0.0625, 0.125] {
            let shift = V((HALF.0 + gap) * 0.5, 0.25, 0.25);
            let mesh = Transform {
                origin: -shift,
                rows: [Z, X, Y],
            };
            let body = Transform {
                origin: shift,
                rows: [X, Y, Z],
            };
            for mesh_first in [true, false] {
                let (a, b, axis, inside) = penetration(
                    Core::Triangle(TRI),
                    &mesh,
                    &body,
                    Core::Box(HALF),
                    mesh_first,
                    0.,
                    0.,
                )
                .unwrap();
                assert_eq!(inside, gap < 0.);
                let (sheet, block, expected) = if mesh_first { (a, b, -Z) } else { (b, a, X) };
                assert!((sheet.0 + shift.0).abs() < 1e-6);
                assert!((block - sheet - X * gap).len() < 1e-6);
                assert!((axis - expected).len() < 1e-5);
            }
        }
    }
}
