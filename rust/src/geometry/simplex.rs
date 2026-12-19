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

    Elsevier CDROM license agreements grants nonexclusive license to use the software
    for any purpose, commercial or non-commercial as long as the following credit is included
    identifying the original source of the software:

    Parts of the source are "from the book Real-Time Collision Detection by
    Christer Ericson, published by Morgan Kaufmann Publishers,
    (c) 2005 Elsevier Inc."

*/

//! Altered Rust port of Bullet's scalar cbtVoronoiSimplexSolver.
//! Simplex reduction and witness arithmetic preserve single-precision order.

use super::scalar::V;

#[derive(Default)]
pub(super) struct Simplex {
    a: [V; 4],
    b: [V; 4],
    w: [V; 4],
    count: usize,
    last: Option<V>,
    pair: Option<(V, V)>,
}

struct Region {
    point: V,
    weights: [f32; 3],
    used: [bool; 3],
}

impl Region {
    fn vertex(point: V, i: usize) -> Self {
        let mut weights = [0.; 3];
        let mut used = [false; 3];
        weights[i] = 1.;
        used[i] = true;
        Self {
            point,
            weights,
            used,
        }
    }

    fn edge(point: V, i: usize, j: usize, t: f32) -> Self {
        let mut weights = [0.; 3];
        let mut used = [false; 3];
        weights[i] = 1. - t;
        weights[j] = t;
        // Even t == 0 or t == 1 retains both vertices in the edge region.
        used[i] = true;
        used[j] = true;
        Self {
            point,
            weights,
            used,
        }
    }
}

// Ericson's point-triangle test for p = origin. Feature order determines
// which vertices survive ties and therefore the next support direction.
fn triangle(a: V, b: V, c: V) -> Region {
    let ab = b - a;
    let ac = c - a;
    let d1 = ab.dot(-a);
    let d2 = ac.dot(-a);
    if d1 <= 0. && d2 <= 0. {
        return Region::vertex(a, 0);
    }
    let d3 = ab.dot(-b);
    let d4 = ac.dot(-b);
    if d3 >= 0. && d4 <= d3 {
        return Region::vertex(b, 1);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        let v = d1 / (d1 - d3);
        return Region::edge(a + ab * v, 0, 1, v);
    }
    let d5 = ab.dot(-c);
    let d6 = ac.dot(-c);
    if d6 >= 0. && d5 <= d6 {
        return Region::vertex(c, 2);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        let w = d2 / (d2 - d6);
        return Region::edge(a + ac * w, 0, 2, w);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && d4 - d3 >= 0. && d5 - d6 >= 0. {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return Region::edge(b + (c - b) * w, 1, 2, w);
    }
    let inverse = 1. / (va + vb + vc);
    let v = vb * inverse;
    let w = vc * inverse;
    Region {
        point: a + ab * v + ac * w,
        weights: [1. - v - w, v, w],
        used: [true; 3],
    }
}

struct Face {
    indices: [usize; 3],
    region: Region,
}

// A zero-volume tetrahedron is a failure, whereas enclosing the origin
// gives a valid zero search direction without a new witness pair.
enum Tetrahedron {
    Enclosed,
    Outside(Face),
}

fn tetrahedron(vertices: [V; 4]) -> Option<Tetrahedron> {
    let mut nearest = Tetrahedron::Enclosed;
    let mut best = f32::MAX;
    for [i, j, k, l] in [[0, 1, 2, 3], [0, 2, 3, 1], [0, 3, 1, 2], [1, 3, 2, 0]] {
        let (a, b, c, d) = (vertices[i], vertices[j], vertices[k], vertices[l]);
        let n = (b - a).cross(c - a);
        let side = (d - a).dot(n);
        if !side.is_finite() || side * side < 1e-4_f32 * 1e-4_f32 {
            return None;
        }
        if (-a).dot(n) * side < 0. {
            let region = triangle(a, b, c);
            let distance = region.point.sq();
            if distance < best {
                nearest = Tetrahedron::Outside(Face {
                    indices: [i, j, k],
                    region,
                });
                best = distance;
            }
        }
    }
    Some(nearest)
}

impl Simplex {
    pub(super) fn contains(&self, w: V) -> bool {
        // This threshold is compared directly to squared distance.
        let last = self.last.unwrap_or(V(1e18, 1e18, 1e18));
        (last.0 == w.0 && last.1 == w.1 && last.2 == w.2)
            || self.w[..self.count].iter().any(|v| (*v - w).sq() <= 1e-4)
    }

    pub(super) fn witnesses(&self) -> Option<(V, V)> {
        self.pair
    }

    pub(super) fn push(&mut self, a: V, b: V) -> Option<V> {
        let w = a - b;
        if self.count == 4 || !w.sq().is_finite() {
            return None;
        }
        self.last = Some(w);
        self.w[self.count] = w;
        self.a[self.count] = a;
        self.b[self.count] = b;
        self.count += 1;
        let mut used = [false; 4];
        let pair = match self.count {
            1 => {
                used[0] = true;
                (a, b)
            }
            2 => {
                let edge = self.w[1] - self.w[0];
                let dot = edge.dot(-self.w[0]);
                let t = if dot <= 0. {
                    used[0] = true;
                    0.
                } else if dot < edge.sq() {
                    used[0] = true;
                    used[1] = true;
                    dot / edge.sq()
                } else {
                    used[1] = true;
                    1.
                };
                let blend = |p: [V; 4]| p[0] + (p[1] - p[0]) * t;
                (blend(self.a), blend(self.b))
            }
            _ => {
                let face = if self.count == 3 {
                    Face {
                        indices: [0, 1, 2],
                        region: triangle(self.w[0], self.w[1], self.w[2]),
                    }
                } else {
                    match tetrahedron(self.w)? {
                        Tetrahedron::Enclosed => return Some(V::default()),
                        Tetrahedron::Outside(face) => face,
                    }
                };
                let mut weights = [0.; 4];
                for (index, vertex) in face.indices.into_iter().enumerate() {
                    weights[vertex] = face.region.weights[index];
                    used[vertex] = face.region.used[index];
                }
                if !weights.iter().all(|x| *x >= 0. && x.is_finite()) {
                    return None;
                }
                // Face weights map back to the original vertex order before
                // accumulating, including any dropped zero-weight vertices.
                let blend = |p: [V; 4]| {
                    let q = p[0] * weights[0] + p[1] * weights[1] + p[2] * weights[2];
                    if self.count == 4 {
                        q + p[3] * weights[3]
                    } else {
                        q
                    }
                };
                (blend(self.a), blend(self.b))
            }
        };
        for i in (0..self.count).rev() {
            if !used[i] {
                self.count -= 1;
                self.w[i] = self.w[self.count];
                self.a[i] = self.a[self.count];
                self.b[i] = self.b[self.count];
            }
        }
        let axis = pair.0 - pair.1;
        if !axis.sq().is_finite() {
            return None;
        }
        self.pair = Some(pair);
        Some(axis)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ZERO: V = V(0., 0., 0.);

    fn same(actual: V, expected: V) {
        assert_eq!(
            (actual.0, actual.1, actual.2),
            (expected.0, expected.1, expected.2)
        );
    }

    #[test]
    fn reduced_vertex_threshold_and_last_support_have_distinct_tests() {
        let mut s = Simplex::default();
        assert!(s.witnesses().is_none());
        s.push(V(1., 0., 0.), ZERO).unwrap();
        // The new point is discarded, but its exact value is remembered.
        same(s.push(V(2., 0., 0.), ZERO).unwrap(), V(1., 0., 0.));
        assert_eq!(s.count, 1);
        assert!(s.contains(V(1., 0.01, 0.)));
        assert!(!s.contains(V(1., 0.011, 0.)));
        assert!(s.contains(V(2., 0., 0.)));
        assert!(!s.contains(V(2., 0.001, 0.)));
    }

    #[test]
    fn segment_interpolates_both_supports() {
        let mut s = Simplex::default();
        s.push(V(1., 1., 0.), V(2., 0., 0.)).unwrap();
        same(s.push(V(9., 1., 4.), V(6., 0., 4.)).unwrap(), V(0., 1., 0.));
        let (p, q) = s.witnesses().unwrap();
        same(p, V(3., 1., 1.));
        same(q, V(3., 0., 1.));
    }

    fn base() -> Simplex {
        let mut s = Simplex::default();
        s.push(V(-1., -1., 1.), ZERO).unwrap();
        s.push(V(1., -1., 1.), ZERO).unwrap();
        same(s.push(V(0., 1., 1.), ZERO).unwrap(), V(0., 0., 1.));
        assert_eq!(s.count, 3);
        s
    }

    #[test]
    fn fourth_point_can_replace_first_on_a_closer_face() {
        let mut s = base();
        let d = V(0., -1., 0.);
        // D and C span the closest edge. Swap-removal leaves C then D.
        let axis = s.push(d, ZERO).unwrap();
        assert_eq!(s.count, 2);
        same(s.w[0], V(0., 1., 1.));
        same(s.w[1], d);
        assert!((axis - V(0., -0.2, 0.4)).sq() < 1e-12);
    }

    #[test]
    fn enclosed_origin_returns_zero_and_coplanar_tetrahedron_fails() {
        let mut s = base();
        same(s.push(V(0., 0., -1.), ZERO).unwrap(), ZERO);
        assert_eq!(s.count, 4);
        same(s.witnesses().unwrap().0, V(0., 0., 1.));
        assert!(base().push(V(3., -1., 1.), ZERO).is_none());
        assert!(base().push(V(0., 0., 1.00001), ZERO).is_none());
    }
}
