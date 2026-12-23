// Copyright (c) 2016, 2021 projectchrono.org. BSD license, see LICENSE.
//! Minkowski portal refinement of the multicore collision system:
//! `ChNarrowphase::MPRCollision` in ChNarrowphaseMPR.cpp (adapted from
//! XenoCollide) with the support functions of ChCollisionUtilsMPR.cpp and
//! ChCollisionUtils.h. Lengths are in meters, shapes posed in the global
//! frame, arithmetic in the order of the double-precision build.

use super::prims::{valid, ConvexBody, ConvexShape};
use crate::math::{Quat, Vec3};

const MAX_ITERATIONS: usize = 100;
const WHILE_LOOP_MAX: usize = 1000;
const EPS: f64 = f64::EPSILON;

/// One MPR contact: the normal points from the first shape to the second,
/// the points lie on the shapes and the depth is negative in penetration.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MprContact {
    pub normal: Vec3,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub depth: f64,
}

#[derive(Clone, Copy, Default)]
struct Support {
    v: Vec3,
    v1: Vec3,
    v2: Vec3,
}

#[derive(Clone, Copy, Default)]
struct Simplex {
    s0: Support,
    s1: Support,
    s2: Support,
    s3: Support,
    s4: Support,
}

pub(super) fn normalize(v: Vec3) -> Vec3 {
    v / v.dot(v).sqrt()
}

fn is_zero(v: Vec3) -> bool {
    v.x.abs() < EPS && v.y.abs() < EPS && v.z.abs() < EPS
}

fn is_equal(a: f64, b: f64) -> bool {
    let ab = (a - b).abs();
    if ab < EPS {
        return true;
    }
    let (a, b) = (a.abs(), b.abs());
    ab < EPS * if b > a { b } else { a }
}

fn sign(x: f64) -> f64 {
    if x < 0. {
        -1.
    } else if x > 0. {
        1.
    } else {
        0.
    }
}

fn rotate_t(v: Vec3, q: Quat) -> Vec3 {
    Quat::new(q.w, -q.x, -q.y, -q.z).rotate(v)
}

fn mul(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x * b.x, a.y * b.y, a.z * b.z)
}

fn box_support(b: Vec3, n: Vec3) -> Vec3 {
    Vec3::new(sign(n.x) * b.x, sign(n.y) * b.y, sign(n.z) * b.z)
}

fn cylinder_support(radius: f64, hheight: f64, n: Vec3) -> Vec3 {
    let s = (n.x * n.x + n.y * n.y).sqrt();
    let z = if n.z < 0. { -hheight } else { hheight };
    if s < 1e-9 {
        return Vec3::new(radius, 0., z);
    }
    Vec3::new(n.x * radius / s, n.y * radius / s, z)
}

fn max_dot(points: impl Iterator<Item = Vec3>, n: Vec3) -> Vec3 {
    let mut best = -f64::MAX;
    let mut point = Vec3::ZERO;
    for (i, p) in points.enumerate() {
        let d = p.dot(n);
        if i == 0 {
            point = p;
        }
        if d > best {
            best = d;
            point = p;
        }
    }
    point
}

// SupportVertNoMargin: local support of the normalized direction plus the
// envelope sphere.
fn local_support(shape: &ConvexShape, nv: Vec3, envelope: f64, quirks: bool) -> Vec3 {
    let n = normalize(nv);
    let local = match *shape {
        ConvexShape::Sphere { radius } => radius * n,
        ConvexShape::Ellipsoid { semi_axes: b } => {
            let bn = mul(b, n);
            mul(mul(b, b), n) / bn.dot(bn).sqrt()
        }
        ConvexShape::Box { half } => box_support(half, n),
        ConvexShape::Cylinder {
            radius,
            half_length,
        } => cylinder_support(radius, half_length, n),
        ConvexShape::Cone {
            radius,
            half_height,
        } => {
            let sin_angle = radius / (radius * radius + 4. * half_height * half_height).sqrt();
            if n.z > n.dot(n).sqrt() * sin_angle {
                Vec3::new(0., 0., half_height)
            } else {
                let s = (n.x * n.x + n.y * n.y).sqrt();
                if s < 1e-9 {
                    Vec3::new(0., 0., -half_height)
                } else {
                    Vec3::new(n.x * radius / s, n.y * radius / s, -half_height)
                }
            }
        }
        // Capsules lie along local Z (ChCollisionShapeCapsule.h:27, and the
        // PRIMS routines); GetSupportPoint_Seg puts the segment on local X.
        ConvexShape::Capsule {
            radius,
            half_length,
        } => {
            let segment = if quirks {
                Vec3::new(sign(n.x) * half_length, 0., 0.)
            } else {
                Vec3::new(0., 0., sign(n.z) * half_length)
            };
            segment + radius * n
        }
        ConvexShape::RoundedBox { half, sweep } => {
            box_support(half - Vec3::new(sweep, sweep, sweep), n) + sweep * n
        }
        ConvexShape::RoundedCylinder {
            radius,
            half_length,
            sweep,
        } => cylinder_support(radius - sweep, half_length - sweep, n) + sweep * n,
        ConvexShape::ConvexHull(ref p) => max_dot(p.iter().copied(), n),
        ConvexShape::Tetrahedron(ref v) => max_dot(v.iter().copied(), n),
        ConvexShape::Triangle(_) | ConvexShape::Other => unreachable!(),
    };
    local + envelope * n
}

// TransformSupportVert.
fn support(body: &ConvexBody, n: Vec3, envelope: f64, quirks: bool) -> Vec3 {
    match body.shape {
        ConvexShape::Triangle(ref t) => {
            let mut point = t[0];
            let mut dist = t[0].dot(n);
            for p in &t[1..] {
                if p.dot(n) > dist {
                    dist = p.dot(n);
                    point = *p;
                }
            }
            point + envelope * n
        }
        ConvexShape::Tetrahedron(_) => {
            Vec3::ZERO
                + Quat::IDENTITY.rotate(local_support(
                    &body.shape,
                    rotate_t(n, Quat::IDENTITY),
                    envelope,
                    quirks,
                ))
        }
        _ => {
            body.position
                + body.rotation.rotate(local_support(
                    &body.shape,
                    rotate_t(n, body.rotation),
                    envelope,
                    quirks,
                ))
        }
    }
}

fn center(body: &ConvexBody) -> Vec3 {
    match body.shape {
        ConvexShape::Triangle(ref t) => (t[0] + t[1] + t[2]) * (1. / 3.),
        ConvexShape::ConvexHull(ref p) => {
            let mut sum = Vec3::ZERO;
            for &x in p {
                sum += x;
            }
            sum / p.len() as f64 + body.position
        }
        ConvexShape::Tetrahedron(ref v) => (v[0] + v[1] + v[2] + v[3]) / 4.,
        _ => body.position,
    }
}

struct Pair<'a> {
    a: &'a ConvexBody,
    b: &'a ConvexBody,
    envelope: f64,
    quirks: bool,
}

impl Pair<'_> {
    fn support(&self, n: Vec3) -> Support {
        let v1 = support(self.a, -n, self.envelope, self.quirks);
        let v2 = support(self.b, n, self.envelope, self.quirks);
        Support { v: v2 - v1, v1, v2 }
    }

    // -1 no contact, 0 portal found, 1 touching centers, 2 on a segment.
    fn discover(&self, p: &mut Simplex) -> i32 {
        p.s0.v1 = center(self.a);
        p.s0.v2 = center(self.b);
        p.s0.v = p.s0.v2 - p.s0.v1;
        if is_zero(p.s0.v) {
            p.s0.v = Vec3::X;
        }
        let mut n = normalize(-p.s0.v);
        p.s1 = self.support(n);
        if p.s1.v.dot(n) < 0. {
            return -1;
        }
        n = p.s0.v.cross(p.s1.v);
        if is_zero(n) {
            return if is_zero(p.s1.v) { 1 } else { 2 };
        }
        n = normalize(n);
        p.s2 = self.support(n);
        if p.s2.v.dot(n) <= 0. {
            return -1;
        }
        n = normalize((p.s1.v - p.s0.v).cross(p.s2.v - p.s0.v));
        if n.dot(p.s0.v) > 0. {
            std::mem::swap(&mut p.s1, &mut p.s2);
            n = -n;
        }
        for _ in 0..WHILE_LOOP_MAX {
            p.s3 = self.support(n);
            if p.s3.v.dot(n) <= 0. {
                return -1;
            }
            if p.s1.v.cross(p.s3.v).dot(p.s0.v) < 0. {
                p.s2 = p.s3;
                n = normalize((p.s1.v - p.s0.v).cross(p.s3.v - p.s0.v));
                continue;
            }
            if p.s3.v.cross(p.s2.v).dot(p.s0.v) < 0. {
                p.s1 = p.s3;
                n = normalize((p.s3.v - p.s0.v).cross(p.s2.v - p.s0.v));
                continue;
            }
            break;
        }
        0
    }

    fn refine(&self, p: &mut Simplex) -> bool {
        for _ in 0..MAX_ITERATIONS {
            let n = portal_dir(p);
            if n.dot(p.s1.v) >= 0. {
                return true;
            }
            p.s4 = self.support(n);
            if reach_tolerance(p, n) || p.s4.v.dot(n) < 0. {
                return n.dot(p.s1.v) >= 0.;
            }
            expand(p);
        }
        false
    }

    fn penetration(&self, p: &mut Simplex) -> (Vec3, Vec3) {
        for i in 0..MAX_ITERATIONS {
            let dir = portal_dir(p);
            p.s4 = self.support(dir);
            if reach_tolerance(p, dir) || i == MAX_ITERATIONS - 1 {
                return (normalize(dir), find_pos(p));
            }
            expand(p);
        }
        unreachable!()
    }
}

fn expand(p: &mut Simplex) {
    if p.s4.v.cross(p.s1.v).dot(p.s0.v) < 0. {
        if p.s4.v.cross(p.s2.v).dot(p.s0.v) < 0. {
            p.s1 = p.s4;
        } else {
            p.s3 = p.s4;
        }
    } else if p.s4.v.cross(p.s3.v).dot(p.s0.v) < 0. {
        p.s2 = p.s4;
    } else {
        p.s1 = p.s4;
    }
}

fn portal_dir(p: &Simplex) -> Vec3 {
    normalize((p.s2.v - p.s1.v).cross(p.s3.v - p.s1.v))
}

fn find_pos(p: &Simplex) -> Vec3 {
    let n = portal_dir(p);
    let mut b0 = p.s1.v.cross(p.s2.v).dot(p.s3.v);
    let mut b1 = p.s3.v.cross(p.s2.v).dot(p.s0.v);
    let mut b2 = p.s0.v.cross(p.s1.v).dot(p.s3.v);
    let mut b3 = p.s2.v.cross(p.s1.v).dot(p.s0.v);
    let mut sum = b0 + b1 + b2 + b3;
    if sum <= 0. {
        b0 = 0.;
        b1 = p.s2.v.cross(p.s3.v).dot(n);
        b2 = p.s3.v.cross(p.s1.v).dot(n);
        b3 = p.s1.v.cross(p.s2.v).dot(n);
        sum = b1 + b2 + b3;
    }
    let inv = 1. / sum;
    let p1 = (b0 * p.s0.v1 + b1 * p.s1.v1 + b2 * p.s2.v1 + b3 * p.s3.v1) * inv;
    let p2 = (b0 * p.s0.v2 + b1 * p.s1.v2 + b2 * p.s2.v2 + b3 * p.s3.v2) * inv;
    (p1 + p2) * 0.5
}

fn reach_tolerance(p: &Simplex, n: Vec3) -> bool {
    let dv1 = p.s1.v.dot(n);
    let dv2 = p.s2.v.dot(n);
    let dv3 = p.s3.v.dot(n);
    let dv4 = p.s4.v.dot(n);
    let (d1, d2, d3) = (dv4 - dv1, dv4 - dv2, dv4 - dv3);
    let min12 = if d2 < d1 { d2 } else { d1 };
    let min13 = if d3 < d1 { d3 } else { d1 };
    is_equal(min12, EPS) || min13 < EPS
}

/// `ChNarrowphase::MPRCollision` with the collision envelope swept around
/// both shapes. None for invalid input (as for the PRIMS dispatch, plus a
/// negative or non-finite envelope) or a pair whose shapes have no support
/// function; Some(None) when the shapes do not touch. `compiled_quirks`
/// puts the capsule axis on local X, as GetSupportPoint_Capsule does
/// (ChCollisionUtils.h:309-320).
pub fn mpr_collision(
    a: &ConvexBody,
    b: &ConvexBody,
    envelope: f64,
    compiled_quirks: bool,
) -> Option<Option<MprContact>> {
    let supported = |s: &ConvexShape| !matches!(s, ConvexShape::Other);
    if !(envelope.is_finite()
        && envelope >= 0.
        && valid(a)
        && valid(b)
        && supported(&a.shape)
        && supported(&b.shape))
    {
        return None;
    }
    let pair = Pair {
        a,
        b,
        envelope,
        quirks: compiled_quirks,
    };
    let mut p = Simplex::default();
    let (n, point) = match pair.discover(&mut p) {
        0 => {
            if !pair.refine(&mut p) {
                return Some(None);
            }
            pair.penetration(&mut p)
        }
        1 => (normalize(p.s1.v - p.s0.v), (p.s1.v1 + p.s1.v2) * 0.5),
        2 => (normalize(p.s1.v), (p.s1.v1 + p.s1.v2) * 0.5),
        _ => return Some(None),
    };
    // MPRGetPoints projects both supports on the normal through the point.
    let p1 = (support(a, -n, envelope, compiled_quirks) - point).dot(n) * n + point;
    let p2 = (support(b, n, envelope, compiled_quirks) - point).dot(n) * n + point;
    let normal = -n;
    let point_a = p1 - normal * envelope;
    let point_b = p2 + normal * envelope;
    Some(Some(MprContact {
        normal,
        point_a,
        point_b,
        depth: normal.dot(point_b - point_a),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capsule_axis_is_local_z() {
        // A capsule of radius 0.1 and half-length 0.5 standing on Z, and a
        // ball of radius 0.2 resting 0.05 into its upper cap.
        let capsule = ConvexBody {
            shape: ConvexShape::Capsule {
                radius: 0.1,
                half_length: 0.5,
            },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        };
        let ball = ConvexBody {
            shape: ConvexShape::Sphere { radius: 0.2 },
            position: Vec3::Z * 0.75,
            rotation: Quat::IDENTITY,
        };
        let c = mpr_collision(&capsule, &ball, 0., false).unwrap().unwrap();
        assert!((c.depth + 0.05).abs() < 1e-9, "{c:?}");
        assert!((c.normal - Vec3::Z).norm() < 1e-9);
        // With the segment on X the cap is at z = 0.1: no contact.
        assert_eq!(mpr_collision(&capsule, &ball, 0., true), Some(None));
    }
}
