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
//! Altered Rust implementation of cbtGjkEpa2.cpp for a single triangle and
//! box or Z cylinder with optional support radii. Only used to choose a witness on an existing SAT manifold.
//! The final EPA face (and therefore the torque arm) depends on rounding,
//! support ties and traversal order. Retain Bullet's single precision here.

use crate::math::{Frame, Vec3};

const ACCURACY: f32 = 1e-4;
const PLANE_EPS: f32 = 1e-5;

#[derive(Clone, Copy, Debug, Default)]
struct V(f32, f32, f32);
impl std::ops::Add for V {
    type Output = Self;
    fn add(self, v: Self) -> Self {
        V(self.0 + v.0, self.1 + v.1, self.2 + v.2)
    }
}

impl std::ops::Sub for V {
    type Output = Self;
    fn sub(self, v: Self) -> Self {
        V(self.0 - v.0, self.1 - v.1, self.2 - v.2)
    }
}

impl std::ops::Neg for V {
    type Output = Self;
    fn neg(self) -> Self {
        V(-self.0, -self.1, -self.2)
    }
}

impl std::ops::Mul<f32> for V {
    type Output = Self;
    fn mul(self, t: f32) -> Self {
        V(self.0 * t, self.1 * t, self.2 * t)
    }
}

impl V {
    fn narrow(p: Vec3) -> Self {
        V(p.x as f32, p.y as f32, p.z as f32)
    }
    fn dot(self, v: V) -> f32 {
        self.0 * v.0 + self.1 * v.1 + self.2 * v.2
    }
    fn cross(self, v: V) -> V {
        V(
            self.1 * v.2 - self.2 * v.1,
            self.2 * v.0 - self.0 * v.2,
            self.0 * v.1 - self.1 * v.0,
        )
    }
    fn sq(self) -> f32 {
        self.dot(self)
    }
    fn len(self) -> f32 {
        self.sq().sqrt()
    }
    fn unit(self) -> V {
        self * self.len().recip()
    }
}

#[derive(Clone, Copy, Debug)]
struct Sample {
    p: V,
    a: V,
}
#[derive(Clone, Copy)]
enum Core {
    Box(V),
    Cylinder { radius: f32, half_height: f32 },
}

impl Core {
    fn support(self, d: V) -> V {
        let sign = |x: f32, y: f32| if x >= 0. { y } else { -y };
        match self {
            Self::Box(h) => V(sign(d.0, h.0), sign(d.1, h.1), sign(d.2, h.2)),
            Self::Cylinder {
                radius,
                half_height,
            } => {
                // CylinderLocalSupportZ picks the positive X rim on axial
                // queries, and the upper cap if the axial component is zero.
                let z = sign(d.2, half_height);
                let length = (d.0 * d.0 + d.1 * d.1).sqrt();
                if length == 0. {
                    V(radius, 0., z)
                } else {
                    let scale = radius / length;
                    V(d.0 * scale, d.1 * scale, z)
                }
            }
        }
    }
}

struct Pair {
    tri: [V; 3],
    core: Core,
    center: V,
    r: [V; 3],
    primitive_first: bool,
    mesh_radius: f32,
    primitive_margin: f32,
}

impl Pair {
    fn rot(&self, v: V) -> V {
        let [x, y, z] = self.r;
        V(x.dot(v), y.dot(v), z.dot(v))
    }
    fn inv(&self, v: V) -> V {
        let [x, y, z] = self.r;
        x * v.0 + y * v.1 + z * v.2
    }
    fn support(&self, d: V) -> Sample {
        let d = d.unit();
        let (t, b) = if self.primitive_first {
            (self.rot(-d).unit(), d.unit())
        } else {
            (d.unit(), self.inv(-d).unit())
        };
        // cbtChTriangleShape chooses the last tied vertex.
        let mut p = self.tri[0];
        for &q in &self.tri[1..] {
            if q.dot(t) >= p.dot(t) {
                p = q
            }
        }
        let p = p + t * self.mesh_radius;
        let q = self.core.support(b) + b * self.primitive_margin;
        if self.primitive_first {
            Sample {
                p: q - (self.inv(p) + self.inv(-self.center)),
                a: q,
            }
        } else {
            Sample {
                p: p - (self.rot(q) + self.center),
                a: p,
            }
        }
    }
}
// Barycentric weights for the closest point to zero on a simplex face.
fn triangle([a, b, c]: [V; 3]) -> [f32; 3] {
    let v = [a, b, c];
    let n = (a - b).cross(b - c);
    let mut best = f32::INFINITY;
    let mut w = [0.; 3];
    for i in 0..3 {
        let j = (i + 1) % 3;
        let e = v[j] - v[i];
        if v[i].dot(e.cross(n)) < 0. {
            let t = (-v[i].dot(e) / e.sq()).clamp(0., 1.);
            let d = (v[i] + e * t).sq();
            if d < best {
                best = d;
                w = [0.; 3];
                w[i] = 1. - t;
                w[j] = t;
            }
        }
    }
    if best.is_finite() {
        return w;
    }
    let p = n * (a.dot(n) / n.sq());
    let x = (b - c).cross(b - p).len() / n.len();
    let y = (c - a).cross(c - p).len() / n.len();
    [x, y, 1. - (x + y)]
}
// cbtGjkEpaSolver2 starts a fresh simplex in the first shape's frame,
// with a world-space guess along the difference between frame origins.
fn gjk(pair: &Pair) -> Option<[Sample; 4]> {
    let first = pair.support(if pair.primitive_first {
        -pair.center.unit()
    } else {
        pair.center.unit()
    });
    let mut samples = vec![first];
    let mut ray = first.p;
    for _ in 0..32 {
        if !ray.sq().is_finite() {
            return None;
        }
        if ray.len() < ACCURACY {
            // The origin already lies on a triangle. Extrude along its normal
            // to start EPA with a consistently oriented tetrahedron.
            let [a, b, c] = samples[..] else { return None };
            let n = (b.p - a.p).cross(c.p - a.p);
            if !n.sq().is_normal() {
                return None;
            }
            let d = pair.support(n);
            return (n.dot(d.p - a.p) > 0.).then_some([b, a, c, d]);
        }
        let s = pair.support(-ray);
        if samples.iter().any(|v| (v.p - s.p).sq() < 1e-4) {
            return None;
        }
        samples.push(s);
        let mut w = [0.; 4];
        let a = samples[0].p;
        let b = samples[1].p;
        match samples.len() {
            2 => {
                let e = b - a;
                let t = (-a.dot(e) / e.sq()).clamp(0., 1.);
                w[0] = 1. - t;
                w[1] = t;
            }
            3 => w[..3].copy_from_slice(&triangle([a, b, s.p])),
            4 => {
                let v = [a, b, samples[2].p];
                let d = s.p;
                let volume = (a - d).dot((b - d).cross(v[2] - d));
                if !volume.is_normal() || volume * a.dot((b - v[2]).cross(a - b)) > 0. {
                    return None;
                }
                let mut best = f32::INFINITY;
                for i in 0..3 {
                    let j = (i + 1) % 3;
                    if volume * d.dot((v[i] - d).cross(v[j] - d)) > 0. {
                        let [x, y, z] = triangle([v[i], v[j], d]);
                        let ds = (v[i] * x + v[j] * y + d * z).sq();
                        if ds < best {
                            best = ds;
                            w = [0.; 4];
                            w[i] = x;
                            w[j] = y;
                            w[3] = z
                        }
                    }
                }
                if !best.is_finite() {
                    if volume < 0. {
                        samples.swap(0, 1)
                    }
                    return samples.try_into().ok();
                }
            }
            _ => return None,
        }
        ray = V::default();
        let mut i = 0;
        samples.retain(|v| {
            let weight = w[i];
            i += 1;
            ray = ray + v.p * weight;
            weight != 0.
        });
    }
    None
}

#[derive(Clone, Copy)]
struct Face {
    ids: [usize; 3],
    n: V,
    d: f32,
}

fn face(v: &[Sample], ids: [usize; 3]) -> Option<Face> {
    let p = ids.map(|i| v[i].p);
    let [a, b, c] = p;
    let n = (b - a).cross(c - a);
    let l = n.len();
    if !l.is_finite() || l <= ACCURACY {
        return None;
    }
    // If the projection falls outside this face Bullet ranks it by
    // distance to the first violated edge, including the endpoints.
    let mut d = a.dot(n) / l;
    for i in 0..3 {
        let a = p[i];
        let b = p[(i + 1) % 3];
        let e = b - a;
        if a.dot(e.cross(n)) < 0. {
            d = if a.dot(e) > 0. {
                a.len()
            } else if b.dot(e) < 0. {
                b.len()
            } else {
                ((a.sq() * b.sq() - a.dot(b) * a.dot(b)) / e.sq())
                    .max(0.)
                    .sqrt()
            };
            break;
        }
    }
    Some(Face {
        ids,
        n: n * l.recip(),
        d,
    })
}

fn epa(pair: &Pair) -> Option<(V, V, f32)> {
    let mut v = gjk(pair)?.to_vec();
    let mut faces = vec![];
    for ids in [[0, 1, 2], [1, 0, 3], [2, 1, 3], [0, 2, 3]] {
        faces.push(face(&v, ids)?)
    }
    // Cap work for curved offsets. Bare boxes have only 24 support pairs.
    for _ in 0..64 {
        // Most recently added face wins ties.
        let f = *faces
            .iter()
            .rev()
            .min_by(|a, b| a.d.abs().total_cmp(&b.d.abs()))?;
        let s = pair.support(f.n);
        // Recover the two witnesses from the barycentric combination of
        // supports for the first shape and the Minkowski projection.
        let result = || {
            let proj = f.n * f.d;
            let [a, b, c] = f.ids.map(|i| v[i]);
            let [x, y, z] = [a, b, c].map(|q| q.p - proj);
            let (l, m, n) = (y.cross(z).len(), z.cross(x).len(), x.cross(y).len());
            let sum = l + m + n;
            let q = a.a * (l / sum) + b.a * (m / sum) + c.a * (n / sum);
            if pair.primitive_first {
                (pair.rot(q - proj) + pair.center, -pair.rot(f.n), f.d)
            } else {
                (q, f.n, f.d)
            }
        };
        if s.p.dot(f.n) - f.d <= ACCURACY {
            return Some(result());
        }
        // Walk the connected horizon in winding order. An unordered scan
        // can remove distant nearly coplanar faces and change support ties.
        let mut edges = vec![];
        let mut stack = vec![];
        let mut remove = vec![false; faces.len()];
        remove[faces.iter().position(|t| t.ids == f.ids)?] = true;
        for i in (0..3).rev() {
            stack.push((f.ids[i], f.ids[(i + 1) % 3]))
        }
        while let Some((a, b)) = stack.pop() {
            let (k, t) = faces.iter().enumerate().find(|(_, t)| {
                t.ids
                    .iter()
                    .enumerate()
                    .any(|(i, &id)| id == b && t.ids[(i + 1) % 3] == a)
            })?;
            if remove[k] {
                return Some(result());
            }
            if t.n.dot(s.p) - t.d < -PLANE_EPS {
                edges.push((a, b));
                continue;
            }
            remove[k] = true;
            let c = *t.ids.iter().find(|&&q| q != a && q != b)?;
            stack.push((c, b));
            stack.push((a, c));
        }
        let mut remove = remove.into_iter();
        faces.retain(|_| remove.next() == Some(false));
        let k = v.len();

        if edges.len() < 3 {
            return None;
        }
        for (a, b) in edges {
            let Some(t) = face(&[v[a], v[b], s], [0, 1, 2]) else {
                return Some(result());
            };
            if t.d < -PLANE_EPS {
                return Some(result());
            }
            faces.push(Face {
                ids: [a, b, k],
                ..t
            });
        }
        v.push(s);

        if faces.len() > 132 {
            return None;
        }
    }
    None
}

/// Approximate world points (triangle, box) for intersecting bare cores.
/// Degenerate or unresolved cases defer to the geometric manifold.
pub(super) fn witness(
    tri: [Vec3; 3],
    frame: Frame,
    half: Vec3,
    mesh_first: bool,
    mesh_radius: f64,
    box_radius: f64,
) -> Option<(Vec3, Vec3)> {
    core_witness(
        tri,
        frame,
        Core::Box(V::narrow(half)),
        mesh_first,
        mesh_radius,
        box_radius,
    )
}

/// Approximate world points (triangle, cylinder). The dimensions are for
/// the bare core. The support radius includes safe margin and envelope.
pub(super) fn cylinder_witness(
    tri: [Vec3; 3],
    frame: Frame,
    radius: f64,
    half_height: f64,
    mesh_first: bool,
    mesh_radius: f64,
    cylinder_margin: f64,
) -> Option<(Vec3, Vec3)> {
    core_witness(
        tri,
        frame,
        Core::Cylinder {
            radius: radius as f32,
            half_height: half_height as f32,
        },
        mesh_first,
        mesh_radius,
        cylinder_margin,
    )
}

fn core_witness(
    tri: [Vec3; 3],
    frame: Frame,
    core: Core,
    mesh_first: bool,
    mesh_radius: f64,
    primitive_margin: f64,
) -> Option<(Vec3, Vec3)> {
    let wide = |p: V| Vec3::new(p.0.into(), p.1.into(), p.2.into());
    let center = V::narrow(frame.position);
    let half = match core {
        Core::Box(half) => half,
        Core::Cylinder {
            radius,
            half_height,
        } => V(radius, radius, half_height),
    };
    let tri = tri.map(V::narrow);
    let [mesh_radius, primitive_margin] = [mesh_radius, primitive_margin].map(|x| x as f32);
    if !center.sq().is_normal()
        || !mesh_radius.is_finite()
        || !primitive_margin.is_finite()
        || mesh_radius < 0.
        || primitive_margin < 0.
        || !half.sq().is_finite()
        || half.0 <= 0.
        || half.1 <= 0.
        || half.2 <= 0.
        || !tri.iter().all(|v| v.sq().is_finite())
        || !frame.rotation.is_finite()
        || (frame.rotation.norm() - 1.).abs() > 1e-9
    {
        return None;
    }
    let q = frame.rotation;
    // ChCollisionModelBullet::SyncPosition narrows the rotation matrix,
    // preserving the double-precision quaternion through its construction.
    let qt = q.conjugate();
    let r = [Vec3::X, Vec3::Y, Vec3::Z].map(|axis| V::narrow(qt.rotate(axis)));

    let pair = Pair {
        tri,
        center,
        core,
        r,
        primitive_first: !mesh_first,
        mesh_radius,
        primitive_margin,
    };
    let (a, n, d) = epa(&pair)?;
    // Margins affect which EPA face is selected. Remove their offsets
    // before the caller projects onto the exact core support manifold.
    let (a, b) = (
        wide(a - n * mesh_radius),
        wide(a - n * (d - primitive_margin)),
    );
    (d > 0. && a.is_finite() && b.is_finite()).then_some((a, b))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;
    const TRI: [Vec3; 3] = [Vec3::ZERO, Vec3::new(2., 0., 0.), Vec3::new(0., 2., 0.)];
    const HALF: Vec3 = Vec3::new(0.25, 0.125, 0.1875);

    #[test]
    fn bullet_witness_offsets_for_intersecting_box() {
        // Chrono NSC, zero envelopes, zero safe margin and zero sweep.
        for (axis, angle, x, y) in [
            (Vec3::Z, 0., 0.48888889, 0.55555558),
            (Vec3::Z, 0.6435011087932844, 0.53648072, 0.45493561),
            (Vec3::Y, 0.52, 0.62378979, 0.48624557),
        ] {
            let rotation = Quat::from_axis_angle(axis, angle);
            let depth = 0.0390625;
            let support = rotation.conjugate().rotate(Vec3::Z);
            let z = support.x.abs() * HALF.x + support.z.abs() * HALF.z - depth;
            let frame = Frame::new(Vec3::new(0.5, 0.5, z), rotation);
            for mesh_first in [false, true] {
                let (a, b) = witness(TRI, frame, HALF, mesh_first, 0., 0.).unwrap();
                assert!((a - Vec3::new(x, y, 0.)).norm() < 1e-6);
                assert!((b - a + Vec3::Z * depth).norm() < 1e-6);
            }
        }
    }

    #[test]
    fn offsets_select_the_witness_but_return_core_points() {
        let frame = Frame::new(Vec3::new(0.5, 0.5, 0.1484375), Quat::IDENTITY);
        for mesh_first in [true, false] {
            let (a, b) = witness(TRI, frame, HALF, mesh_first, 0.03125, 0.).unwrap();
            assert!((a - Vec3::new(0.59995455, 0.55553985, 0.)).norm() < 1e-5);
            assert!((b - a + Vec3::Z * 0.0390625).norm() < 1e-5);
            let (a, b) = witness(TRI, frame, HALF, mesh_first, 0., 0.015625).unwrap();
            assert!((a - Vec3::new(0.60004562, 0.55558717, 0.)).norm() < 1e-5);
            assert!((b - a + Vec3::Z * 0.0390625).norm() < 1e-5);
        }
    }

    #[test]
    fn cylinder_support_ties_follow_bullet() {
        let c = Core::Cylinder {
            radius: 0.1875,
            half_height: 0.25,
        };
        for (d, expected) in [
            (V(0., 0., -1.), V(0.1875, 0., -0.25)),
            (V(0., 0., 1.), V(0.1875, 0., 0.25)),
            (V(0., -1., 0.), V(0., -0.1875, 0.25)),
        ] {
            assert_eq!((c.support(d) - expected).sq(), 0.);
        }
    }

    #[test]
    fn cylinder_cap_and_generator_witnesses_match_bullet() {
        let cap = Frame::new(Vec3::new(0.5, 0.5, 0.2109375), Quat::IDENTITY);
        let side = Frame::new(
            Vec3::new(0.5, 0.5, 0.1484375),
            Quat {
                w: 0.5,
                x: 0.5,
                y: 0.5,
                z: 0.5,
            },
        );
        // The side admits a segment of solutions. EPA seeds from the
        // first shape, selecting different axial positions in each order.
        for (frame, mesh_first, x, y, z) in [
            (cap, true, 0.48759541, 0.53181255, -0.0390625),
            (cap, false, 0.48759544, 0.53181255, -0.0390625),
            (side, true, 0.60000008, 0.50027061, -0.03905930),
            (side, false, 0.50023872, 0.49880642, -0.03904718),
        ] {
            let (a, b) = cylinder_witness(TRI, frame, 0.1875, 0.25, mesh_first, 0., 0.).unwrap();
            assert!((a - Vec3::new(x, y, 0.)).norm() < 1e-6);
            assert!((b.z - z).abs() < 1e-6);
        }
        assert!(cylinder_witness(TRI, cap, 0., 0.25, true, 0., 0.).is_none());
    }

    #[test]
    fn degenerate_support_defers_to_sat() {
        let frame = Frame::new(Vec3::new(0.5, 0.5, 0.15), Quat::IDENTITY);
        assert!(witness(TRI, frame, Vec3::ZERO, true, 0., 0.).is_none());
        assert!(witness(TRI, frame, HALF * f64::MAX, false, 0., 0.).is_none());
        assert!(witness(
            TRI,
            Frame::new(Vec3::Z * 2., Quat::IDENTITY),
            HALF,
            true,
            0.,
            0.
        )
        .is_none());
    }
}
