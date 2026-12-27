// Copyright (c) 2016, 2021 projectchrono.org. BSD license, see LICENSE.
//! Primitive narrowphase of the multicore collision system:
//! `ChNarrowphase::PRIMSCollision` in ChNarrowphasePRIMS.cpp with the box,
//! cylinder and triangle utilities of ChCollisionUtilsPRIMS.cpp and
//! ChCollisionUtils.h. Lengths are in meters. Shapes are posed in the global
//! frame. Arithmetic follows the double-precision `real` build of Chrono
//! (`USE_COLLISION_DOUBLE`), operation by operation, including the single
//! precision literals that some routines compare against.

use crate::math::{Quat, Vec3};

/// Fictitious curvature radius at corners and edges, the default of
/// `ChNarrowphase::SetDefaultEdgeRadius`.
pub const DEFAULT_EDGE_RADIUS: f64 = 0.1;
/// Largest number of contacts that one pair can produce (box face pairs).
pub const MAX_CONTACTS: usize = 24;

/// A convex shape of the multicore collision system, as `ConvexShapeCustom`
/// and the other `ConvexBase` classes of ChConvexShape.h present it.
#[derive(Clone, Debug, PartialEq)]
pub enum ConvexShape {
    /// `ChCollisionShape::Type::SPHERE`.
    Sphere { radius: f64 },
    /// `ELLIPSOID` with semi-axes along local X, Y and Z (MPR only).
    Ellipsoid { semi_axes: Vec3 },
    /// `CAPSULE`: radius and half-length of the axis, local Z in PRIMS.
    Capsule { radius: f64, half_length: f64 },
    /// `CYLINDER` along local Z: radius and half-length.
    Cylinder { radius: f64, half_length: f64 },
    /// `CONE` along local Z: base radius and half-height (MPR only).
    Cone { radius: f64, half_height: f64 },
    /// `ROUNDEDCYL`: outer radius and half-length, and the sweep radius.
    RoundedCylinder {
        radius: f64,
        half_length: f64,
        sweep: f64,
    },
    /// `BOX` with half-dimensions.
    Box { half: Vec3 },
    /// `ROUNDEDBOX` with outer half-dimensions and the sweep radius.
    RoundedBox { half: Vec3, sweep: f64 },
    /// `CONVEXHULL`: local points, at most [`MAX_HULL_POINTS`] (MPR only).
    ConvexHull(Vec<Vec3>),
    /// `TRIANGLE` with global vertices. The pose of the shape is ignored.
    Triangle([Vec3; 3]),
    /// `TETRAHEDRON` with global nodes (MPR only). The pose is ignored.
    Tetrahedron([Vec3; 4]),
    /// A type without a narrowphase routine (barrel, mesh, path, ...).
    Other,
}

/// Largest point count of a convex hull.
pub const MAX_HULL_POINTS: usize = 4096;

/// A shape with its global pose (`ConvexBase::A()` and `R()`).
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexBody {
    pub shape: ConvexShape,
    pub position: Vec3,
    pub rotation: Quat,
}

impl Default for ConvexBody {
    /// `ConvexBase()` and `ConvexShapeCustom()`: type 0, a sphere, of radius
    /// zero at the origin. No routine takes it before it has a radius.
    fn default() -> Self {
        Self {
            shape: ConvexShape::Sphere { radius: 0. },
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        }
    }
}

impl ConvexShape {
    /// `ConvexShapeTetrahedron(indices, nodes)`: the four nodes that
    /// `TetIndex()` selects from `TetNodes()` (global, m). None for an index
    /// out of range or a node that is not finite.
    pub fn tetrahedron(indices: [usize; 4], nodes: &[Vec3]) -> Option<Self> {
        let mut v = [Vec3::ZERO; 4];
        for (v, i) in v.iter_mut().zip(indices) {
            *v = *nodes.get(i).filter(|p| p.is_finite())?;
        }
        Some(Self::Tetrahedron(v))
    }
}

/// One contact in the order PRIMS writes it. The normal points from the
/// first shape to the second, except for a box and a triangle, where it
/// points from the triangle to the box; a negative depth is a penetration.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PrimsContact {
    pub normal: Vec3,
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub depth: f64,
    pub effective_radius: f64,
}

/// Settings of one call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PrimsOptions {
    /// Largest reported gap; the multicore system passes twice the envelope.
    pub separation: f64,
    /// Curvature radius for edge and corner contacts.
    pub edge_radius: f64,
    /// Reproduce four defects of the C++ code (see the module tests): the
    /// cap chosen on the second of two parallel disjoint capsules, the length
    /// of the Y separating axis in the box and triangle overlap test, and the
    /// normal of box and of box and triangle contacts whose points coincide.
    pub compiled_quirks: bool,
}

impl Default for PrimsOptions {
    fn default() -> Self {
        Self {
            separation: 0.,
            edge_radius: DEFAULT_EDGE_RADIUS,
            compiled_quirks: false,
        }
    }
}

/// Result of `PRIMSCollision`: `handled` is its return value. The box and
/// triangle routine computes contacts but returns false, so the multicore
/// dispatch discards them (or falls back to MPR).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PrimsOutcome {
    pub handled: bool,
    pub contacts: Vec<PrimsContact>,
}

const NEAR: f64 = 1e-12;
// `1e-12f` and `1e-4f` in the C++ source.
fn near_f() -> f64 {
    f64::from(1e-12_f32)
}

// Clamp of multicore_math, which swaps reversed bounds.
fn clamp(x: f64, lo: f64, hi: f64) -> f64 {
    let (lo, hi) = if lo > hi { (hi, lo) } else { (lo, hi) };
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

fn is_equal(a: f64, b: f64) -> bool {
    let ab = (a - b).abs();
    if ab < f64::EPSILON {
        return true;
    }
    let (a, b) = (a.abs(), b.abs());
    ab < f64::EPSILON * if b > a { b } else { a }
}

fn conj(q: Quat) -> Quat {
    Quat::new(q.w, -q.x, -q.y, -q.z)
}

pub(super) fn rotate(v: Vec3, q: Quat) -> Vec3 {
    q.rotate(v)
}

pub(super) fn rotate_t(v: Vec3, q: Quat) -> Vec3 {
    conj(q).rotate(v)
}

pub(super) fn mult(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w - a.z * b.y + a.y * b.z,
        a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
        a.w * b.z + a.z * b.w - a.y * b.x + a.x * b.y,
    )
}

fn inv(a: Quat) -> Quat {
    let t = a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w;
    let c = conj(a);
    Quat::new(c.w / t, c.x / t, c.y / t, c.z / t)
}

fn amat_w(q: Quat) -> Vec3 {
    let e0e0 = q.w * q.w;
    let e0e1 = q.w * q.x;
    let e0e2 = q.w * q.y;
    let e1e3 = q.x * q.z;
    let e2e3 = q.y * q.z;
    let e3e3 = q.z * q.z;
    Vec3::new(
        (e1e3 + e0e2) * 2.,
        (e2e3 - e0e1) * 2.,
        (e0e0 + e3e3) * 2. - 1.,
    )
}

// Mat33(quaternion) of multicore_math, indexed [row][column].
pub(crate) fn mat33(q: Quat) -> [[f64; 3]; 3] {
    let (w, x, y, z) = (q.w, q.x, q.y, q.z);
    [
        [
            1. - 2. * y * y - 2. * z * z,
            2. * x * y - 2. * z * w,
            2. * x * z + 2. * y * w,
        ],
        [
            2. * x * y + 2. * z * w,
            1. - 2. * x * x - 2. * z * z,
            2. * y * z - 2. * x * w,
        ],
        [
            2. * x * z - 2. * y * w,
            2. * y * z + 2. * x * w,
            1. - 2. * x * x - 2. * y * y,
        ],
    ]
}

fn length(v: Vec3) -> f64 {
    v.dot(v).sqrt()
}

fn to_parent(p: Vec3, q: Quat, local: Vec3) -> Vec3 {
    p + rotate(local, q)
}

fn to_local(p: Vec3, q: Quat, global: Vec3) -> Vec3 {
    rotate_t(global - p, q)
}

pub(super) fn triangle_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let n = (b - a).cross(c - a);
    n / length(n)
}

/// Projection of a point on a triangle, `snap_to_triangle_bary`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TriangleSnap {
    /// True on an edge or a vertex, false inside the face.
    pub on_edge: bool,
    /// Closest point of the triangle (m).
    pub point: Vec3,
    /// Weights of the vertices A, B and C: `point = x A + y B + z C`.
    pub barycentric: Vec3,
}

// Ericson's closest point on a triangle (snap_to_triangle and
// snap_to_triangle_bary, which differ in the weights only).
fn snap(a: Vec3, b: Vec3, c: Vec3, p: Vec3, quirks: bool) -> TriangleSnap {
    let edge = |point, x, y, z| TriangleSnap {
        on_edge: true,
        point,
        barycentric: Vec3::new(x, y, z),
    };
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0. && d2 <= 0. {
        return edge(a, 1., 0., 0.);
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0. && d4 <= d3 {
        return edge(b, 0., 1., 0.);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0. && d1 >= 0. && d3 <= 0. {
        let v = d1 / (d1 - d3);
        return edge(a + v * ab, 1. - v, v, 0.);
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0. && d5 <= d6 {
        return edge(c, 0., 0., 1.);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0. && d2 >= 0. && d6 <= 0. {
        let w = d2 / (d2 - d6);
        return edge(a + w * ac, 1. - w, 0., w);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0. && (d4 - d3) >= 0. && (d5 - d6) >= 0. {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return edge(b + w * (c - b), 0., 1. - w, w);
    }
    let denom = 1. / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    TriangleSnap {
        on_edge: false,
        point: a + v * ab + w * ac,
        barycentric: if quirks {
            Vec3::new(v, w, 1. - v - w)
        } else {
            Vec3::new(1. - v - w, v, w)
        },
    }
}

fn snap_to_triangle(a: Vec3, b: Vec3, c: Vec3, p: Vec3) -> (bool, Vec3) {
    let s = snap(a, b, c, p, false);
    (s.on_edge, s.point)
}

/// `snap_to_triangle_bary`: the point of a triangle closest to `p`, with its
/// barycentric coordinates in the order of the vertices. Inside the face C++
/// returns `(v, w, u)` with `p = u A + v B + w C`
/// (ChCollisionUtilsMPR.cpp:172), against its own comment and its edge and
/// vertex branches; `compiled_quirks` gives that order. None when an input
/// or the result is not finite.
pub fn snap_to_triangle_bary(
    triangle: [Vec3; 3],
    p: Vec3,
    compiled_quirks: bool,
) -> Option<TriangleSnap> {
    let [a, b, c] = triangle;
    if !(p.is_finite() && triangle.iter().all(|x| x.is_finite())) {
        return None;
    }
    let s = snap(a, b, c, p, compiled_quirks);
    (s.point.is_finite() && s.barycentric.is_finite()).then_some(s)
}

/// `FindTriIndex`: the face of a tetrahedron closest to `p` and the
/// barycentric coordinates of the closest point on it. Face k leaves out the
/// k-th node and keeps the others in order; the first of equal distances
/// wins. The coordinates follow [`snap_to_triangle_bary`], as does None.
pub fn find_tri_index(p: Vec3, nodes: [Vec3; 4], compiled_quirks: bool) -> Option<(usize, Vec3)> {
    let [i, j, k, l] = nodes;
    let mut best = f64::MAX;
    let mut found = None;
    for (face, t) in [[j, k, l], [i, k, l], [i, j, l], [i, j, k]]
        .into_iter()
        .enumerate()
    {
        let s = snap_to_triangle_bary(t, p, compiled_quirks)?;
        let d = p - s.point;
        if d.dot(d) < best {
            best = d.dot(d);
            found = Some((face, s.barycentric));
        }
    }
    found
}

pub(super) fn point_in_triangle(a: Vec3, b: Vec3, c: Vec3, p: Vec3) -> bool {
    let v0 = c - a;
    let v1 = b - a;
    let v2 = p - a;
    let dot00 = v0.dot(v0);
    let dot01 = v0.dot(v1);
    let dot02 = v0.dot(v2);
    let dot11 = v1.dot(v1);
    let dot12 = v1.dot(v2);
    let inv_denom = 1. / (dot00 * dot11 - dot01 * dot01);
    let u = (dot11 * dot02 - dot01 * dot12) * inv_denom;
    let v = (dot00 * dot12 - dot01 * dot02) * inv_denom;
    let tol = 10. * f64::EPSILON;
    u > -tol && v > -tol && u + v < 1. + tol
}

// 0 inside, 1 cap, 2 side, 3 rim.
fn snap_to_cylinder(rad: f64, hlen: f64, loc: &mut Vec3) -> u32 {
    let mut code = 0;
    if loc.z > hlen {
        code |= 1;
        loc.z = hlen;
    } else if loc.z < -hlen {
        code |= 1;
        loc.z = -hlen;
    }
    let d2 = loc.x * loc.x + loc.y * loc.y;
    if d2 > rad * rad {
        code |= 2;
        let d = d2.sqrt();
        loc.x *= rad / d;
        loc.y *= rad / d;
    }
    code
}

// Bit i set if axis i snapped: 0 interior, 1/2/4 face, 3/5/6 edge, 7 corner.
fn snap_to_box(h: Vec3, loc: &mut Vec3) -> u32 {
    let mut code = 0;
    for i in 0..3 {
        if loc[i].abs() > h[i] {
            code |= 1 << i;
            loc[i] = if loc[i] > 0. { h[i] } else { -h[i] };
        }
    }
    code
}

fn box_closest_feature(dir: Vec3) -> u32 {
    let threshold = 0.01;
    u32::from(dir.x.abs() > threshold)
        | u32::from(dir.y.abs() > threshold) << 1
        | u32::from(dir.z.abs() > threshold) << 2
}

fn box_farthest_corner(h: Vec3, dir: Vec3) -> Vec3 {
    Vec3::new(
        if dir.x < 0. { h.x } else { -h.x },
        if dir.y < 0. { h.y } else { -h.y },
        if dir.z < 0. { h.z } else { -h.z },
    )
}

/// `box_closest_corner`: the corner of a box of half-dimensions `h` that is
/// farthest along `dir`, in the box frame. A zero component takes the
/// negative side.
pub fn box_closest_corner(h: Vec3, dir: Vec3) -> Vec3 {
    box_farthest_corner(h, -dir)
}

/// `get_face_normal`: the outward normal of the box face that holds
/// `on_face`, for the feature code 1 (X face), 2 (Y) or 4 (Z). A zero
/// coordinate counts as the negative side. None for another code, on which
/// C++ asserts.
pub fn get_face_normal(on_face: Vec3, code: u32) -> Option<Vec3> {
    let axis = [1, 2, 4].iter().position(|&c| c == code)?;
    let mut normal = Vec3::ZERO;
    normal[axis] = if on_face[axis] > 0. { 1. } else { -1. };
    Some(normal)
}

fn snap_to_box_face(h: Vec3, on_box: Vec3, code: u32, p: Vec3) -> Vec3 {
    let side = (code >> 1) as usize;
    let mut r = p;
    r[side] = on_box[side];
    for i in [(side + 1) % 3, (side + 2) % 3] {
        r[i] = clamp(r[i], -h[i], h[i]);
    }
    r
}

fn snap_to_box_edge(h: Vec3, on_box: Vec3, code: u32, p: Vec3) -> Vec3 {
    let axis = ((!code & 7) >> 1) as usize;
    let (mut p1, mut p2) = (on_box, on_box);
    p1[axis] = -h[axis];
    p2[axis] = h[axis];
    let edge = p2 - p1;
    let t = (p - p1).dot(edge) / (length(edge) * length(edge));
    p1 + t * edge
}

fn edge_corners(on_edge: Vec3, code: u32) -> [Vec3; 2] {
    let axis = ((!code & 7) >> 1) as usize;
    let mut other = on_edge;
    other[axis] = -other[axis];
    [on_edge, other]
}

fn face_corners(on_face: Vec3, code: u32) -> [Vec3; 4] {
    // (a, b): the first flipped axis, then the second.
    let (a, b) = match code >> 1 {
        0 => (1, 2),
        1 => (2, 0),
        _ => (0, 1),
    };
    let mut c1 = on_face;
    c1[a] = -c1[a];
    let mut c2 = c1;
    c2[b] = -c1[b];
    let mut c3 = on_face;
    c3[b] = c2[b];
    [on_face, c1, c2, c3]
}

// Projection of a point within `separation` of a box face: (projection,
// outward normal, signed height).
fn point_vs_face(
    h: Vec3,
    on_face: Vec3,
    code: u32,
    p: Vec3,
    separation: f64,
) -> Option<(Vec3, Vec3, f64)> {
    let i = (code >> 1) as usize;
    let inext = (i + 1) % 3;
    let iprev = (i + 2) % 3;
    if p[inext].abs() > h[inext] || p[iprev].abs() > h[iprev] {
        return None;
    }
    let normal = get_face_normal(on_face, code)?;
    let dist = normal[i] * p[i] - h[i];
    if dist > separation {
        return None;
    }
    let mut result = p;
    result[i] = normal[i] * h[i];
    Some((result, normal, dist))
}

// Closest points between a box edge and a segment, if both are interior:
// (point on the edge, point on the segment).
fn segment_vs_edge(h: Vec3, on_edge: Vec3, code: u32, p1: Vec3, p2: Vec3) -> Option<(Vec3, Vec3)> {
    let i = ((!code & 7) >> 1) as usize;
    let s = p2 - p1;
    let e = s.dot(s);
    let d = e - s[i] * s[i];
    if d < 3e-4 * e {
        return None;
    }
    let r = on_edge - p1;
    let ts = (s.dot(r) - s[i] * r[i]) / d;
    let eps = 1e-8 * e;
    if ts < eps || ts > 1. - eps {
        return None;
    }
    let te = s[i] * ts - r[i];
    let mut loc_e = on_edge;
    loc_e[i] += te;
    if loc_e[i].abs() > h[i] {
        return None;
    }
    Some((loc_e, p1 + s * ts))
}

// Separating axis test of two boxes in the frame of the first: Some((-1 or
// +1, direction of least overlap)) unless farther apart than `separation`.
fn box_intersects_box(
    h1: Vec3,
    h2: Vec3,
    pos: Vec3,
    rot: Quat,
    separation: f64,
) -> Option<(i32, Vec3)> {
    let r = mat33(rot);
    let ra = r.map(|row| row.map(f64::abs));
    let mut min_overlap = f64::MAX;
    let mut dir = Vec3::ZERO;
    for i in 0..3 {
        let r2 = ra[i][0] * h2[0] + ra[i][1] * h2[1] + ra[i][2] * h2[2];
        let overlap = h1[i] + r2 - pos[i].abs() + separation;
        if overlap <= 0. {
            return None;
        }
        if overlap < min_overlap {
            dir = Vec3::ZERO;
            dir[i] = 1.;
            min_overlap = overlap;
        }
    }
    for i in 0..3 {
        let r1 = ra[0][i] * h1[0] + ra[1][i] * h1[1] + ra[2][i] * h1[2];
        let overlap = r1 + h2[i] - (r[0][i] * pos[0] + r[1][i] * pos[1] + r[2][i] * pos[2]).abs()
            + separation;
        if overlap <= 0. {
            return None;
        }
        if overlap < min_overlap {
            dir = Vec3::new(r[0][i], r[1][i], r[2][i]);
            min_overlap = overlap;
        }
    }
    for [x1, y1, z1] in [[0, 1, 2], [1, 2, 0], [2, 0, 1]] {
        for [x2, y2, z2] in [[0, 1, 2], [1, 2, 0], [2, 0, 1]] {
            let mut cross = Vec3::ZERO;
            cross[y1] = -r[z1][x2];
            cross[z1] = r[y1][x2];
            let length_sqr = cross.dot(cross);
            if length_sqr > 1e-6 {
                let r1 = h1[y1] * ra[z1][x2] + h1[z1] * ra[y1][x2];
                let r2 = h2[y2] * ra[x1][z2] + h2[z2] * ra[x1][y2];
                let mut overlap =
                    r1 + r2 - (pos[z1] * r[y1][x2] - pos[y1] * r[z1][x2]).abs() + separation;
                if overlap <= 0. {
                    return None;
                }
                let oo_len = 1. / length_sqr.sqrt();
                overlap *= oo_len;
                if overlap < min_overlap {
                    dir = cross * oo_len;
                    min_overlap = overlap;
                }
            }
        }
    }
    Some((if min_overlap >= separation { -1 } else { 1 }, dir))
}

fn max3(a: f64, b: f64, c: f64) -> f64 {
    let m = if a > b { a } else { b };
    if m > c {
        m
    } else {
        c
    }
}

fn min3(a: f64, b: f64, c: f64) -> f64 {
    let m = if a < b { a } else { b };
    if m < c {
        m
    } else {
        c
    }
}

// Ericson's 13 axes for a box and a triangle in the box frame: -1 overlap,
// +1 within `separation`, None when farther apart.
fn box_intersects_triangle(h: Vec3, v: [Vec3; 3], separation: f64, quirks: bool) -> Option<i32> {
    let hs = h + Vec3::new(separation, separation, separation);
    let mut min_overlap = f64::MAX;
    // The sign is tested before the division by the axis length.
    let mut keep = |overlap: f64, len: f64| {
        if overlap <= 0. {
            return None;
        }
        let overlap = overlap / len;
        if overlap < min_overlap {
            min_overlap = overlap;
        }
        Some(())
    };
    for i in 0..3 {
        keep(max3(v[0][i], v[1][i], v[2][i]) + hs[i], 1.)?;
        keep(hs[i] - min3(v[0][i], v[1][i], v[2][i]), 1.)?;
    }
    let n = triangle_normal(v[0], v[1], v[2]);
    let r = hs[0] * n[0].abs() + hs[1] * n[1].abs() + hs[2] * n[2].abs();
    keep(r - n.dot(v[0]).abs(), 1.)?;
    let f = [v[1] - v[0], v[2] - v[1], v[0] - v[2]];
    let project = |r: f64, p: [f64; 3]| {
        let m = min3(p[0], p[1], p[2]);
        let big = max3(p[0], p[1], p[2]);
        let lo = m + r;
        let hi = -big - r;
        2. * r - if lo > hi { lo } else { hi }
    };
    for fi in f {
        let a0 = Vec3::new(0., -fi.z, fi.y);
        let len = length(a0);
        if len > 1e-10 {
            let r0 = hs.y * fi.z.abs() + hs.z * fi.y.abs();
            let p = v.map(|w| -w.y * fi.z + w.z * fi.y);
            keep(project(r0, p), len)?;
        }
        // [0, 1, 0] x f is (f.z, 0, -f.x); the C++ code builds (f.z, 0, -f.z).
        let a1 = if quirks {
            Vec3::new(fi.z, 0., -fi.z)
        } else {
            Vec3::new(fi.z, 0., -fi.x)
        };
        let len = length(a1);
        if len > 1e-10 {
            let r1 = hs.x * fi.z.abs() + hs.z * fi.x.abs();
            let p = v.map(|w| w.x * fi.z - w.z * fi.x);
            keep(project(r1, p), len)?;
        }
        let a2 = Vec3::new(-fi.y, fi.x, 0.);
        let len = length(a2);
        if len > 1e-10 {
            let r2 = hs.x * fi.y.abs() + hs.y * fi.x.abs();
            let p = v.map(|w| -w.x * fi.y + w.y * fi.x);
            keep(project(r2, p), len)?;
        }
    }
    Some(if min_overlap >= separation { -1 } else { 1 })
}

fn contact(
    normal: Vec3,
    point_a: Vec3,
    point_b: Vec3,
    depth: f64,
    effective_radius: f64,
) -> PrimsContact {
    PrimsContact {
        normal,
        point_a,
        point_b,
        depth,
        effective_radius,
    }
}

/// `sphere_sphere`: one contact unless farther apart than the separation or
/// with centers closer than 1e-6.
pub fn sphere_sphere(
    pos1: Vec3,
    radius1: f64,
    pos2: Vec3,
    radius2: f64,
    separation: f64,
) -> Option<PrimsContact> {
    let delta = pos2 - pos1;
    let dist2 = delta.dot(delta);
    let rad_sum = radius1 + radius2;
    let rad_sum_s = rad_sum + separation;
    if dist2 >= rad_sum_s * rad_sum_s || dist2 < NEAR {
        return None;
    }
    let dist = dist2.sqrt();
    let norm = delta / dist;
    Some(contact(
        norm,
        pos1 + norm * radius1,
        pos2 - norm * radius2,
        dist - rad_sum,
        radius1 * radius2 / rad_sum,
    ))
}

/// `capsule_sphere`: the capsule axis is local Z with half-length `hlen1`.
pub fn capsule_sphere(
    pos1: Vec3,
    rot1: Quat,
    radius1: f64,
    hlen1: f64,
    pos2: Vec3,
    radius2: f64,
    separation: f64,
) -> Option<PrimsContact> {
    let w = amat_w(rot1);
    let alpha = clamp((pos2 - pos1).dot(w), -hlen1, hlen1);
    let loc = pos1 + alpha * w;
    let rad_sum = radius1 + radius2;
    let rad_sum_s = rad_sum + separation;
    let delta = pos2 - loc;
    let dist2 = delta.dot(delta);
    if dist2 >= rad_sum_s * rad_sum_s || dist2 <= near_f() {
        return None;
    }
    let dist = dist2.sqrt();
    let norm = delta / dist;
    Some(contact(
        norm,
        loc + norm * radius1,
        pos2 - norm * radius2,
        dist - rad_sum,
        radius1 * radius2 / rad_sum,
    ))
}

/// `cylinder_sphere`: no contact while the sphere center is inside.
#[allow(clippy::too_many_arguments)]
pub fn cylinder_sphere(
    pos1: Vec3,
    rot1: Quat,
    radius1: f64,
    hlen1: f64,
    pos2: Vec3,
    radius2: f64,
    separation: f64,
    edge_radius: f64,
) -> Option<PrimsContact> {
    let sphere = to_local(pos1, rot1, pos2);
    let mut cyl = sphere;
    let code = snap_to_cylinder(radius1, hlen1, &mut cyl);
    if code == 0 {
        return None;
    }
    let delta = sphere - cyl;
    let dist2 = delta.dot(delta);
    let radius2_s = radius2 + separation;
    if dist2 >= radius2_s * radius2_s || dist2 <= near_f() {
        return None;
    }
    let dist = dist2.sqrt();
    let norm = rotate(delta / dist, rot1);
    let eff = match code {
        1 => radius2,
        2 => radius1 * radius2 / (radius1 + radius2),
        _ => radius2 * edge_radius / (radius2 + edge_radius),
    };
    Some(contact(
        norm,
        to_parent(pos1, rot1, cyl),
        pos2 - norm * radius2,
        dist - radius2,
        eff,
    ))
}

/// `roundedcyl_sphere`: `radius1` and `hlen1` are outer sizes; `srad1` sweeps
/// the skeleton cylinder.
#[allow(clippy::too_many_arguments)]
pub fn roundedcyl_sphere(
    pos1: Vec3,
    rot1: Quat,
    radius1: f64,
    hlen1: f64,
    srad1: f64,
    pos2: Vec3,
    radius2: f64,
    separation: f64,
) -> Option<PrimsContact> {
    let sphere = to_local(pos1, rot1, pos2);
    let mut cyl = sphere;
    let code = snap_to_cylinder(radius1 - srad1, hlen1 - srad1, &mut cyl);
    if code == 0 {
        return None;
    }
    let rad_sum = srad1 + radius2;
    let rad_sum_s = rad_sum + separation;
    let delta = sphere - cyl;
    let dist2 = delta.dot(delta);
    if dist2 >= rad_sum_s * rad_sum_s || dist2 <= near_f() {
        return None;
    }
    let dist = dist2.sqrt();
    let depth = dist - rad_sum;
    let norm = rotate(delta / dist, rot1);
    let pt2 = pos2 - norm * radius2;
    let eff = match code {
        1 => radius2,
        2 => radius1 * radius2 / (radius1 + radius2),
        _ => srad1 * radius2 / (srad1 + radius2),
    };
    Some(contact(norm, pt2 - depth * norm, pt2, depth, eff))
}

/// `box_sphere` with half-dimensions `hdims1`.
pub fn box_sphere(
    pos1: Vec3,
    rot1: Quat,
    hdims1: Vec3,
    pos2: Vec3,
    radius2: f64,
    separation: f64,
    edge_radius: f64,
) -> Option<PrimsContact> {
    let sphere = to_local(pos1, rot1, pos2);
    let mut on_box = sphere;
    let code = snap_to_box(hdims1, &mut on_box);
    let delta = sphere - on_box;
    let dist2 = delta.dot(delta);
    let radius2_s = radius2 + separation;
    if dist2 >= radius2_s * radius2_s || dist2 <= near_f() {
        return None;
    }
    let dist = dist2.sqrt();
    let norm = rotate(delta / dist, rot1);
    let eff = if code != 1 && code != 2 && code != 4 {
        radius2 * edge_radius / (radius2 + edge_radius)
    } else {
        radius2
    };
    Some(contact(
        norm,
        to_parent(pos1, rot1, on_box),
        pos2 - norm * radius2,
        dist - radius2,
        eff,
    ))
}

/// `roundedbox_sphere` with outer half-dimensions and sweep radius `srad1`.
#[allow(clippy::too_many_arguments)]
pub fn roundedbox_sphere(
    pos1: Vec3,
    rot1: Quat,
    hdims1: Vec3,
    srad1: f64,
    pos2: Vec3,
    radius2: f64,
    separation: f64,
) -> Option<PrimsContact> {
    let sphere = to_local(pos1, rot1, pos2);
    let mut on_box = sphere;
    let code = snap_to_box(hdims1 - Vec3::new(srad1, srad1, srad1), &mut on_box);
    let rad_sum = srad1 + radius2;
    let rad_sum_s = rad_sum + separation;
    let delta = sphere - on_box;
    let dist2 = delta.dot(delta);
    if dist2 >= rad_sum_s * rad_sum_s || dist2 <= near_f() {
        return None;
    }
    let dist = dist2.sqrt();
    let depth = dist - rad_sum;
    let norm = rotate(delta / dist, rot1);
    let pt2 = pos2 - norm * radius2;
    let eff = if code != 1 && code != 2 && code != 4 {
        radius2 * srad1 / (radius2 + srad1)
    } else {
        radius2
    };
    Some(contact(norm, pt2 - depth * norm, pt2, depth, eff))
}

/// `triangle_sphere`: one-sided, only for a center above the face plane.
pub fn triangle_sphere(
    tri: [Vec3; 3],
    pos2: Vec3,
    radius2: f64,
    separation: f64,
    edge_radius: f64,
) -> Option<PrimsContact> {
    let [a1, b1, c1] = tri;
    let radius2_s = radius2 + separation;
    let nrm1 = triangle_normal(a1, b1, c1);
    let h = (pos2 - a1).dot(nrm1);
    if h >= radius2_s || h <= 0. {
        return None;
    }
    let (on_edge, face_loc) = snap_to_triangle(a1, b1, c1, pos2);
    let (norm, depth, eff) = if on_edge {
        let delta = pos2 - face_loc;
        let dist2 = delta.dot(delta);
        if dist2 >= radius2_s * radius2_s || dist2 <= near_f() {
            return None;
        }
        let dist = dist2.sqrt();
        (
            delta / dist,
            dist - radius2,
            radius2 * edge_radius / (radius2 + edge_radius),
        )
    } else {
        (nrm1, h - radius2, radius2)
    };
    Some(contact(norm, face_loc, pos2 - norm * radius2, depth, eff))
}

/// `capsule_capsule`: up to two contacts, two only for parallel axes.
#[allow(clippy::too_many_arguments)]
pub fn capsule_capsule(
    pos1: Vec3,
    rot1: Quat,
    radius1: f64,
    hlen1: f64,
    pos2: Vec3,
    rot2: Quat,
    radius2: f64,
    hlen2: f64,
    separation: f64,
    quirks: bool,
) -> Vec<PrimsContact> {
    let pos = rotate_t(pos2 - pos1, rot1);
    let rot = mult(inv(rot1), rot2);
    let w1 = amat_w(rot1);
    let w2 = amat_w(rot2);
    let w = amat_w(rot);
    let rad_sum = radius1 + radius2;
    let rad_sum_s = rad_sum + separation;
    let rad_sum_s2 = rad_sum_s * rad_sum_s;
    let mut pairs: Vec<(Vec3, Vec3)> = Vec::with_capacity(2);
    let denom = 1. - w.z * w.z;
    if denom < f64::from(1e-4_f32) {
        if pos.x * pos.x + pos.y * pos.y >= rad_sum_s2 {
            return Vec::new();
        }
        let hi = if hlen1 < pos.z + hlen2 {
            hlen1
        } else {
            pos.z + hlen2
        };
        let lo = if -hlen1 < pos.z - hlen2 {
            pos.z - hlen2
        } else {
            -hlen1
        };
        let locs = [hi, lo];
        let at = |s: f64| to_parent(pos1, rot1, Vec3::new(pos.x, pos.y, s));
        if locs[0] > locs[1] {
            pairs.push((pos1 + locs[0] * w1, at(locs[0])));
            pairs.push((pos1 + locs[1] * w1, at(locs[1])));
        } else {
            // The cap of the second capsule nearest the first one is
            // locs[pos.z > 0]; ChNarrowphasePRIMS.cpp:507 indexes by pos.y.
            let second = if quirks { pos.y > 0. } else { pos.z > 0. };
            pairs.push((
                pos1 + locs[usize::from(pos.z < 0.)] * w1,
                at(locs[usize::from(second)]),
            ));
        }
    } else {
        let mut alpha2 = (w.z * pos.z - w.dot(pos)) / denom;
        let mut alpha1 = w.z * alpha2 + pos.z;
        if alpha1 < -hlen1 {
            alpha1 = -hlen1;
            alpha2 = -pos.dot(w) - hlen1 * w.z;
        } else if alpha1 > hlen1 {
            alpha1 = hlen1;
            alpha2 = -pos.dot(w) + hlen1 * w.z;
        }
        if alpha2 < -hlen2 {
            alpha2 = -hlen2;
            alpha1 = clamp(pos.z - hlen2 * w.z, -hlen1, hlen1);
        } else if alpha2 > hlen2 {
            alpha2 = hlen2;
            alpha1 = clamp(pos.z + hlen2 * w.z, -hlen1, hlen1);
        }
        pairs.push((pos1 + alpha1 * w1, pos2 + alpha2 * w2));
    }
    let eff = radius1 * radius2 / rad_sum;
    pairs
        .into_iter()
        .filter_map(|(l1, l2)| {
            let delta = l2 - l1;
            let dist2 = delta.dot(delta);
            if dist2 >= rad_sum_s2 || dist2 < NEAR {
                return None;
            }
            let dist = dist2.sqrt();
            let norm = delta / dist;
            Some(contact(
                norm,
                l1 + norm * radius1,
                l2 - norm * radius2,
                dist - rad_sum,
                eff,
            ))
        })
        .collect()
}

/// `box_capsule`: the capsule axis is clipped to the box inflated by the
/// capsule radius and the separation, giving one or two box-sphere tests.
#[allow(clippy::too_many_arguments)]
pub fn box_capsule(
    pos1: Vec3,
    rot1: Quat,
    hdims1: Vec3,
    pos2: Vec3,
    rot2: Quat,
    radius2: f64,
    hlen2: f64,
    separation: f64,
    edge_radius: f64,
) -> Vec<PrimsContact> {
    let radius2_s = radius2 + separation;
    let pos = rotate_t(pos2 - pos1, rot1);
    let rot = mult(inv(rot1), rot2);
    let w = amat_w(rot);
    let exp = hdims1 + Vec3::new(radius2_s, radius2_s, radius2_s);
    let mut t_min = -f64::MAX;
    let mut t_max = f64::MAX;
    for i in 0..3 {
        if w[i].abs() < 1e-5 {
            if pos[i].abs() > exp[i] {
                return Vec::new();
            }
        } else {
            let t1 = (-exp[i] - pos[i]) / w[i];
            let t2 = (exp[i] - pos[i]) / w[i];
            t_min = t_min.max(if t2 < t1 { t2 } else { t1 });
            t_max = t_max.min(if t1 < t2 { t2 } else { t1 });
            if t_min > t_max {
                return Vec::new();
            }
        }
    }
    let t = [t_min, t_max].map(|s| {
        let mut loc = pos + s * w;
        snap_to_box(hdims1, &mut loc);
        clamp((loc - pos).dot(w), -hlen2, hlen2)
    });
    let spheres = if is_equal(t[0], t[1]) { 1 } else { 2 };
    let mut out = Vec::with_capacity(2);
    for &ti in &t[..spheres] {
        let sphere = pos + w * ti;
        let mut on_box = sphere;
        let code = snap_to_box(hdims1, &mut on_box);
        let delta = sphere - on_box;
        let dist2 = delta.dot(delta);
        if dist2 >= radius2_s * radius2_s || dist2 <= NEAR {
            continue;
        }
        let dist = dist2.sqrt();
        let norm = rotate(delta / dist, rot1);
        let eff = if code != 1 && code != 2 && code != 4 {
            radius2 * edge_radius / (radius2 + edge_radius)
        } else {
            radius2
        };
        out.push(contact(
            norm,
            to_parent(pos1, rot1, on_box),
            to_parent(pos1, rot1, sphere) - norm * radius2,
            dist - radius2,
            eff,
        ));
    }
    out
}

fn axis_pairs() -> [(usize, usize); 4] {
    [(0, 3), (1, 0), (2, 1), (3, 2)]
}

/// `box_box`: corner, edge-edge, face-face (up to 24) and face-edge contacts
/// from the separating axis with the least overlap. Two witness points that
/// coincide to within 16 ulps of the largest coordinate or size have no
/// direction; Chrono then divides by zero (ChNarrowphasePRIMS.cpp:790 and
/// :820). Unless `quirks` is set, such a contact takes the separating axis
/// as its normal and the projected witness difference as its depth.
#[allow(clippy::too_many_arguments)]
pub fn box_box(
    pos_t: Vec3,
    rot_t: Quat,
    h_t: Vec3,
    pos_o: Vec3,
    rot_o: Quat,
    h_o: Vec3,
    separation: f64,
    edge_radius: f64,
    quirks: bool,
) -> Vec<PrimsContact> {
    let pos = rotate_t(pos_o - pos_t, rot_t);
    let rot = mult(inv(rot_t), rot_o);
    let Some((pen, mut dir_t)) = box_intersects_box(h_t, h_o, pos, rot, separation) else {
        return Vec::new();
    };
    if pos.dot(dir_t) > 0. {
        dir_t = -dir_t;
    }
    let pen = f64::from(pen);
    let dir_o = rotate_t(-dir_t, rot);
    let mut corner_t = box_farthest_corner(h_t, dir_t);
    let mut corner_o = box_farthest_corner(h_o, dir_o);
    let code_t = box_closest_feature(dir_t);
    let code_o = box_closest_feature(dir_o);
    let is_edge = |c: u32| c == 3 || c == 5 || c == 6;
    let is_face = |c: u32| c == 1 || c == 2 || c == 4;
    let t_world = |p: Vec3| rotate(p, rot_t) + pos_t;
    let o_world = |p: Vec3| rotate(p, rot_o) + pos_o;
    let o_in_t = |p: Vec3| rotate(p, rot) + pos;
    let t_in_o = |p: Vec3| rotate_t(p - pos, rot);
    let mut out = Vec::new();
    // Contact between two points along the penetration sign.
    let between = |loc_t: Vec3, loc_o: Vec3, eff: f64| {
        let delta = pen * (loc_o - loc_t);
        let dist = delta.dot(delta).sqrt();
        let scale = loc_t
            .norm_inf()
            .max(loc_o.norm_inf())
            .max(h_t.norm_inf())
            .max(h_o.norm_inf());
        if !quirks && dist <= 16. * f64::EPSILON * scale {
            let n = rotate(-dir_t, rot_t);
            return contact(n, loc_t, loc_o, (loc_o - loc_t).dot(n), eff);
        }
        contact(delta / dist, loc_t, loc_o, pen * dist, eff)
    };
    let segment = |out: &mut Vec<PrimsContact>, loc_t: Vec3, loc_o: Vec3, eff: f64| {
        let delta = pen * (loc_o - loc_t);
        if pen == 1. && delta.dot(delta).sqrt() > separation {
            return false;
        }
        out.push(between(loc_t, loc_o, eff));
        true
    };
    if code_t == 7 || code_o == 7 {
        if code_t == 7 {
            if is_edge(code_o) {
                corner_o = snap_to_box_edge(h_o, corner_o, code_o, t_in_o(corner_t));
            } else if is_face(code_o) {
                corner_o = snap_to_box_face(h_o, corner_o, code_o, t_in_o(corner_t));
            }
        } else if is_edge(code_t) {
            corner_t = snap_to_box_edge(h_t, corner_t, code_t, o_in_t(corner_o));
        } else if is_face(code_t) {
            corner_t = snap_to_box_face(h_t, corner_t, code_t, o_in_t(corner_o));
        }
        out.push(between(
            t_world(corner_t),
            o_world(corner_o),
            edge_radius / 2.,
        ));
        return out;
    }
    if is_edge(code_t) && is_edge(code_o) {
        let [c0, c1] = edge_corners(corner_o, code_o).map(o_in_t);
        if let Some((loc_t, loc_o)) = segment_vs_edge(h_t, corner_t, code_t, c0, c1) {
            segment(&mut out, t_world(loc_t), t_world(loc_o), edge_radius / 2.);
        }
        return out;
    }
    let face_hit_t = |out: &mut Vec<PrimsContact>, corner: Vec3| {
        if let Some((loc, nrm, dist)) =
            point_vs_face(h_t, corner_t, code_t, o_in_t(corner), separation)
        {
            out.push(contact(
                rotate(nrm, rot_t),
                t_world(loc),
                o_world(corner),
                dist,
                edge_radius,
            ));
        }
    };
    let face_hit_o = |out: &mut Vec<PrimsContact>, corner: Vec3| {
        if let Some((loc, nrm, dist)) =
            point_vs_face(h_o, corner_o, code_o, t_in_o(corner), separation)
        {
            out.push(contact(
                rotate(-nrm, rot_o),
                t_world(corner),
                o_world(loc),
                dist,
                edge_radius,
            ));
        }
    };
    if is_face(code_t) && is_face(code_o) {
        let corners_t = face_corners(corner_t, code_t);
        let corners_o = face_corners(corner_o, code_o);
        for i in 0..4 {
            face_hit_t(&mut out, corners_o[i]);
            face_hit_o(&mut out, corners_t[i]);
        }
        let code_tn = (code_t | (code_t >> 1) | (code_t << 2)) & 7;
        let code_tp = (code_t | (code_t << 1) | (code_t >> 2)) & 7;
        for (i, &corner) in corners_t.iter().enumerate() {
            let code_e = if i & 1 == 1 { code_tp } else { code_tn };
            for (j1, j2) in axis_pairs() {
                if let Some((loc_t, loc_o)) = segment_vs_edge(
                    h_t,
                    corner,
                    code_e,
                    o_in_t(corners_o[j1]),
                    o_in_t(corners_o[j2]),
                ) {
                    segment(&mut out, t_world(loc_t), t_world(loc_o), edge_radius);
                }
            }
        }
        return out;
    }
    if is_face(code_t) {
        let corners_t = face_corners(corner_t, code_t);
        for corner in edge_corners(corner_o, code_o) {
            face_hit_t(&mut out, corner);
        }
        for (i1, i2) in axis_pairs() {
            if let Some((loc_o, loc_t)) = segment_vs_edge(
                h_o,
                corner_o,
                code_o,
                t_in_o(corners_t[i1]),
                t_in_o(corners_t[i2]),
            ) {
                segment(&mut out, o_world(loc_t), o_world(loc_o), edge_radius);
            }
        }
        return out;
    }
    if is_face(code_o) {
        let corners_o = face_corners(corner_o, code_o);
        for corner in edge_corners(corner_t, code_t) {
            face_hit_o(&mut out, corner);
        }
        for (i1, i2) in axis_pairs() {
            if let Some((loc_t, loc_o)) = segment_vs_edge(
                h_t,
                corner_t,
                code_t,
                o_in_t(corners_o[i1]),
                o_in_t(corners_o[i2]),
            ) {
                segment(&mut out, t_world(loc_t), t_world(loc_o), edge_radius);
            }
        }
    }
    out
}

/// `triangle_box`: box face corners inside the triangle, then the triangle
/// edges clipped to the box face most parallel to it (up to ten contacts).
/// Unlike the other routines, the normals point from the triangle to the
/// box, as in Chrono. A box point and a triangle point that coincide to
/// within 16 ulps take the triangle normal unless `quirks` is set; Chrono
/// divides by zero there (ChNarrowphasePRIMS.cpp:1165).
pub fn triangle_box(
    pos1: Vec3,
    rot1: Quat,
    h: Vec3,
    tri: [Vec3; 3],
    separation: f64,
    edge_radius: f64,
    quirks: bool,
) -> Vec<PrimsContact> {
    let v = tri.map(|p| rotate_t(p - pos1, rot1));
    let Some(pen) = box_intersects_triangle(h, v, separation, quirks) else {
        return Vec::new();
    };
    let pen = f64::from(pen);
    let nrm2 = triangle_normal(tri[0], tri[1], tri[2]);
    let nrm2b = rotate_t(nrm2, rot1);
    let a = nrm2b.abs();
    let code_f = if a[0] > a[1] {
        if a[0] > a[2] {
            1
        } else {
            4
        }
    } else if a[1] > a[2] {
        2
    } else {
        4
    };
    let corner = box_farthest_corner(h, nrm2b);
    let mut out = Vec::new();
    for c in face_corners(corner, code_f) {
        let box_point = pos1 + rotate(c, rot1);
        if point_in_triangle(tri[0], tri[1], tri[2], box_point) {
            let height = (box_point - tri[0]).dot(nrm2);
            if height < separation {
                out.push(contact(
                    nrm2,
                    box_point,
                    box_point - height * nrm2,
                    height,
                    edge_radius,
                ));
            }
        }
    }
    let threshold = 1e-4;
    let mut added = [false; 3];
    let i1 = (code_f >> 1) as usize;
    let i2 = (i1 + 1) % 3;
    let i3 = (i2 + 1) % 3;
    let hs = h + Vec3::new(separation, separation, separation);
    for j in 0..3 {
        let a = v[j];
        let b = v[(j + 1) % 3];
        let ab = b - a;
        let ab_len2 = ab.dot(ab);
        let mut range = [-f64::MAX, f64::MAX];
        for k in [i2, i3] {
            if ab[k].abs() > threshold {
                let ta = (-hs[k] - a[k]) / ab[k];
                let tb = (hs[k] - a[k]) / ab[k];
                let lo = if tb < ta { tb } else { ta };
                let hi = if ta < tb { tb } else { ta };
                range[0] = if range[0] < lo { lo } else { range[0] };
                range[1] = if hi < range[1] { hi } else { range[1] };
            }
        }
        if range[0] > range[1] {
            continue;
        }
        'point: for t0 in range.map(|t| clamp(t, 0., 1.)) {
            let mut tri_point = a + t0 * ab;
            tri_point[i1] = corner[i1];
            tri_point[i2] = clamp(tri_point[i2], -h[i2], h[i2]);
            tri_point[i3] = clamp(tri_point[i3], -h[i3], h[i3]);
            let t = clamp((tri_point - a).dot(ab) / ab_len2, 0., 1.);
            let tri_point = a + t * ab;
            if tri_point[i1].abs() > hs[i1]
                || tri_point[i2].abs() > hs[i2]
                || tri_point[i3].abs() > hs[i3]
            {
                continue;
            }
            let mut box_point = tri_point;
            box_point[i1] = corner[i1];
            box_point[i2] = clamp(box_point[i2], -h[i2], h[i2]);
            box_point[i3] = clamp(box_point[i3], -h[i3], h[i3]);
            let delta = box_point - tri_point;
            let len = length(delta);
            let dist = pen * len;
            if dist > separation {
                continue;
            }
            for (near, k) in [(t < threshold, j), (t > 1. - threshold, (j + 1) % 3)] {
                if near {
                    if added[k] {
                        continue 'point;
                    }
                    added[k] = true;
                }
            }
            // Points that coincide to within 16 ulps have no direction;
            // Chrono divides by the zero distance there.
            let scale = box_point
                .norm_inf()
                .max(tri_point.norm_inf())
                .max(h.norm_inf());
            let normal = if !quirks && len <= 16. * f64::EPSILON * scale {
                nrm2
            } else {
                rotate(delta / dist, rot1)
            };
            out.push(contact(
                normal,
                rotate(box_point, rot1) + pos1,
                rotate(tri_point, rot1) + pos1,
                dist,
                edge_radius,
            ));
        }
    }
    out
}

fn unit(q: Quat) -> bool {
    let n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    n.is_finite() && (n - 1.).abs() <= 1e-9
}

// The PRIMS dispatch without heap-backed shapes, which it never handles.
fn primitive(shape: &ConvexShape) -> ConvexShape {
    match shape {
        ConvexShape::ConvexHull(_) => ConvexShape::Other,
        other => other.clone(),
    }
}

pub(super) fn valid(body: &ConvexBody) -> bool {
    body.position.is_finite() && unit(body.rotation) && valid_shape(&body.shape)
}

pub(super) fn valid_shape(shape: &ConvexShape) -> bool {
    let pos = |x: f64| x.is_finite() && x > 0.;
    let non_neg = |x: f64| x.is_finite() && x >= 0.;
    // A zero half-dimension gives box edges of zero length (NaN in box_box).
    let half = |h: Vec3| pos(h.x) && pos(h.y) && pos(h.z);
    match *shape {
        ConvexShape::Sphere { radius } => pos(radius),
        ConvexShape::Ellipsoid { semi_axes: h } => pos(h.x) && pos(h.y) && pos(h.z),
        ConvexShape::Cone {
            radius,
            half_height,
        } => pos(radius) && pos(half_height),
        ConvexShape::ConvexHull(ref p) => {
            !p.is_empty() && p.len() <= MAX_HULL_POINTS && p.iter().all(|x| x.is_finite())
        }
        ConvexShape::Tetrahedron(ref v) => v.iter().all(|x| x.is_finite()),
        ConvexShape::Capsule {
            radius,
            half_length,
        }
        | ConvexShape::Cylinder {
            radius,
            half_length,
        } => pos(radius) && non_neg(half_length),
        ConvexShape::RoundedCylinder {
            radius,
            half_length,
            sweep,
        } => {
            pos(sweep)
                && pos(radius)
                && non_neg(half_length)
                && radius >= sweep
                && half_length >= sweep
        }
        ConvexShape::Box { half: h } => half(h),
        ConvexShape::RoundedBox { half: h, sweep } => {
            pos(sweep) && half(h) && h.x >= sweep && h.y >= sweep && h.z >= sweep
        }
        ConvexShape::Triangle(ref v) => {
            let n = (v[1] - v[0]).cross(v[2] - v[0]);
            v.iter().all(|p| p.is_finite()) && n.dot(n) > 0. && n.dot(n).is_finite()
        }
        ConvexShape::Other => true,
    }
}

/// `ChNarrowphase::PRIMSCollision` for two posed shapes. Returns None for
/// invalid input: non-finite values, a rotation that is not a unit
/// quaternion, a nonpositive radius or box half-dimension, negative sizes,
/// a sweep radius larger than the outer sizes, a degenerate triangle, a
/// negative separation or a nonpositive edge radius. Otherwise the outcome matches the C++ flag and
/// the contacts in their order. When the shapes swap roles the points swap
/// and the normals flip, as in the C++ dispatch.
pub fn prims_collision(
    a: &ConvexBody,
    b: &ConvexBody,
    options: &PrimsOptions,
) -> Option<PrimsOutcome> {
    use ConvexShape as S;
    let sep = options.separation;
    let er = options.edge_radius;
    if !(sep.is_finite() && sep >= 0. && er.is_finite() && er > 0. && valid(a) && valid(b)) {
        return None;
    }
    let one = |c: Option<PrimsContact>| c.into_iter().collect::<Vec<_>>();
    let flip = |c: Vec<PrimsContact>| {
        c.into_iter()
            .map(|c| contact(-c.normal, c.point_b, c.point_a, c.depth, c.effective_radius))
            .collect::<Vec<_>>()
    };
    let (pa, qa, pb, qb) = (a.position, a.rotation, b.position, b.rotation);
    let (handled, contacts) = match (primitive(&a.shape), primitive(&b.shape)) {
        (S::Sphere { radius: ra }, S::Sphere { radius: rb }) => {
            (true, one(sphere_sphere(pa, ra, pb, rb, sep)))
        }
        (
            S::Capsule {
                radius,
                half_length,
            },
            S::Sphere { radius: rb },
        ) => (
            true,
            one(capsule_sphere(pa, qa, radius, half_length, pb, rb, sep)),
        ),
        (
            S::Sphere { radius: ra },
            S::Capsule {
                radius,
                half_length,
            },
        ) => (
            true,
            flip(one(capsule_sphere(
                pb,
                qb,
                radius,
                half_length,
                pa,
                ra,
                sep,
            ))),
        ),
        (
            S::Cylinder {
                radius,
                half_length,
            },
            S::Sphere { radius: rb },
        ) => (
            true,
            one(cylinder_sphere(
                pa,
                qa,
                radius,
                half_length,
                pb,
                rb,
                sep,
                er,
            )),
        ),
        (
            S::Sphere { radius: ra },
            S::Cylinder {
                radius,
                half_length,
            },
        ) => (
            true,
            flip(one(cylinder_sphere(
                pb,
                qb,
                radius,
                half_length,
                pa,
                ra,
                sep,
                er,
            ))),
        ),
        (
            S::RoundedCylinder {
                radius,
                half_length,
                sweep,
            },
            S::Sphere { radius: rb },
        ) => (
            true,
            one(roundedcyl_sphere(
                pa,
                qa,
                radius,
                half_length,
                sweep,
                pb,
                rb,
                sep,
            )),
        ),
        (
            S::Sphere { radius: ra },
            S::RoundedCylinder {
                radius,
                half_length,
                sweep,
            },
        ) => (
            true,
            flip(one(roundedcyl_sphere(
                pb,
                qb,
                radius,
                half_length,
                sweep,
                pa,
                ra,
                sep,
            ))),
        ),
        (S::Box { half }, S::Sphere { radius: rb }) => {
            (true, one(box_sphere(pa, qa, half, pb, rb, sep, er)))
        }
        (S::Sphere { radius: ra }, S::Box { half }) => {
            (true, flip(one(box_sphere(pb, qb, half, pa, ra, sep, er))))
        }
        (S::RoundedBox { half, sweep }, S::Sphere { radius: rb }) => (
            true,
            one(roundedbox_sphere(pa, qa, half, sweep, pb, rb, sep)),
        ),
        (S::Sphere { radius: ra }, S::RoundedBox { half, sweep }) => (
            true,
            flip(one(roundedbox_sphere(pb, qb, half, sweep, pa, ra, sep))),
        ),
        (S::Triangle(t), S::Sphere { radius: rb }) => {
            (true, one(triangle_sphere(t, pb, rb, sep, er)))
        }
        (S::Sphere { radius: ra }, S::Triangle(t)) => {
            (true, flip(one(triangle_sphere(t, pa, ra, sep, er))))
        }
        (
            S::Capsule {
                radius: ra,
                half_length: ha,
            },
            S::Capsule {
                radius: rb,
                half_length: hb,
            },
        ) => (
            true,
            capsule_capsule(pa, qa, ra, ha, pb, qb, rb, hb, sep, options.compiled_quirks),
        ),
        (
            S::Box { half },
            S::Capsule {
                radius,
                half_length,
            },
        ) => (
            true,
            box_capsule(pa, qa, half, pb, qb, radius, half_length, sep, er),
        ),
        (
            S::Capsule {
                radius,
                half_length,
            },
            S::Box { half },
        ) => (
            true,
            flip(box_capsule(
                pb,
                qb,
                half,
                pa,
                qa,
                radius,
                half_length,
                sep,
                er,
            )),
        ),
        (S::Box { half: ha }, S::Box { half: hb }) => (
            true,
            box_box(pa, qa, ha, pb, qb, hb, sep, er, options.compiled_quirks),
        ),
        (S::Box { half }, S::Triangle(t)) => (
            false,
            triangle_box(pa, qa, half, t, sep, er, options.compiled_quirks),
        ),
        (S::Triangle(t), S::Box { half }) => (
            false,
            flip(triangle_box(
                pb,
                qb,
                half,
                t,
                sep,
                er,
                options.compiled_quirks,
            )),
        ),
        _ => (false, Vec::new()),
    };
    Some(PrimsOutcome { handled, contacts })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn parallel_disjoint_capsules_use_the_nearest_caps() {
        // The second capsule is above the first (pos.z > 0) with pos.y < 0.
        // Nearest caps: z = 0.5 on the first and z = 1.2 - 0.5 on the second.
        let run = |quirks| {
            capsule_capsule(
                Vec3::ZERO,
                Quat::IDENTITY,
                0.2,
                0.5,
                Vec3::new(0.1, -0.2, 1.2),
                Quat::IDENTITY,
                0.15,
                0.5,
                0.1,
                quirks,
            )
        };
        let c = run(false);
        assert_eq!(c.len(), 1);
        let delta = Vec3::new(0.1, -0.2, 0.2);
        assert!((c[0].depth - (0.3 - 0.35)).abs() < 1e-15);
        assert!((c[0].normal - delta / 0.3).norm() < 1e-15);
        assert!((c[0].point_a - Vec3::new(0., 0., 0.5) - c[0].normal * 0.2).norm() < 1e-15);
        // ChNarrowphasePRIMS.cpp:507 takes locs[0] = 0.5 because pos.y < 0, a
        // point on the axis line of the second capsule below its lower cap,
        // and reports a deeper penetration than the shapes have.
        let q = run(true);
        assert_eq!(q.len(), 1);
        assert!((q[0].depth - (0.05f64.sqrt() - 0.35)).abs() < 1e-15);
        assert_eq!(q[0].normal.z, 0.);
        // Mirrored: the second capsule below (pos.z < 0) with pos.y > 0.
        // Nearest caps: z = -0.5 on the first and -1.2 + 0.5 on the second.
        let below = |quirks| {
            capsule_capsule(
                Vec3::ZERO,
                Quat::IDENTITY,
                0.2,
                0.5,
                Vec3::new(0.1, 0.2, -1.2),
                Quat::IDENTITY,
                0.15,
                0.5,
                0.1,
                quirks,
            )
        };
        let c = below(false);
        assert_eq!(c.len(), 1);
        assert!((c[0].depth - (0.3 - 0.35)).abs() < 1e-15);
        assert!((c[0].normal - Vec3::new(0.1, 0.2, -0.2) / 0.3).norm() < 1e-15);
        assert!((c[0].point_a - Vec3::new(0., 0., -0.5) - c[0].normal * 0.2).norm() < 1e-15);
        // pos.y > 0 selects locs[1] = -0.5, below the lower cap of the second.
        let q = below(true);
        assert_eq!(q.len(), 1);
        assert!((q[0].depth - (0.05f64.sqrt() - 0.35)).abs() < 1e-15);
        assert_eq!(q[0].normal.z, 0.);
    }

    #[test]
    fn edge_axis_with_unequal_components_is_normalized() {
        // A triangle edge along f = (2, 0, 1) just outside the unit cube,
        // separated by 0.02 along (1, 0, -2) / sqrt(5), the [0, 1, 0] x f axis.
        let h = Vec3::new(1., 1., 1.);
        let n = Vec3::new(1., 0., -2.) / 5f64.sqrt();
        let p = n * (3. / 5f64.sqrt() + 0.02);
        let f = Vec3::new(2., 0., 1.);
        let tri = [p - f * 0.5, p + f * 0.5, p + n * 0.3 + Vec3::Y * 0.5];
        // The box grows by 0.05 per axis, 0.067 along n: overlap 0.047 < 0.05.
        assert_eq!(box_intersects_triangle(h, tri, 0.05, false), Some(1));
        // The C++ divides by sqrt(2) |f.z| instead of sqrt(5) and reports a
        // penetration (ChCollisionUtilsPRIMS.cpp:415).
        assert_eq!(box_intersects_triangle(h, tri, 0.05, true), Some(-1));
        assert_eq!(box_intersects_triangle(h, tri, 0.005, false), None);
    }

    #[test]
    fn near_parallel_segments_and_box_edges_are_skipped() {
        let h = Vec3::new(1., 1., 1.);
        // Box edge along x through (., 1, 1); code 6 has the y and z bits.
        let on_edge = Vec3::new(1., 1., 1.);
        let cross = |angle: f64| {
            let d = Vec3::new(angle.cos(), angle.sin(), 0.);
            segment_vs_edge(
                h,
                on_edge,
                6,
                Vec3::new(0., 1., 1.2) - d,
                Vec3::new(0., 1., 1.2) + d,
            )
        };
        // sin^2 = 3e-4 near one degree.
        assert!(cross(0.9f64.to_radians()).is_none());
        let (loc_e, loc_s) = cross(1.1f64.to_radians()).unwrap();
        assert!((loc_e - Vec3::new(0., 1., 1.)).norm() < 1e-12);
        assert!((loc_s - Vec3::new(0., 1., 1.2)).norm() < 1e-12);
        assert!(cross(90f64.to_radians()).is_some());
    }

    #[test]
    fn exact_touch_and_coincident_centers_have_no_contact() {
        assert!(sphere_sphere(Vec3::ZERO, 0.5, Vec3::X, 0.5, 0.).is_none());
        assert!(sphere_sphere(Vec3::ZERO, 0.5, Vec3::X, 0.5, 1e-9).is_some());
        assert!(sphere_sphere(Vec3::ZERO, 0.5, Vec3::X * 0.9999999e-6, 0.5, 0.).is_none());
        // Box faces in contact exactly: no overlap along the face normal.
        let h = Vec3::new(0.5, 0.5, 0.5);
        assert!(box_box(
            Vec3::ZERO,
            Quat::IDENTITY,
            h,
            Vec3::Z,
            Quat::IDENTITY,
            h,
            0.,
            0.1,
            false
        )
        .is_empty());
        let stacked = box_box(
            Vec3::ZERO,
            Quat::IDENTITY,
            h,
            Vec3::Z * 0.99,
            Quat::IDENTITY,
            h,
            0.,
            0.1,
            false,
        );
        assert_eq!(stacked.len(), 8);
        assert!(stacked
            .iter()
            .all(|c| (c.depth + 0.01).abs() < 1e-12 && c.normal.z.abs() == 1.));
    }

    #[test]
    fn triangle_in_a_box_face_plane_takes_the_triangle_normal() {
        // The triangle lies in the plane of the lower box face, z = -0.3, and
        // covers the corner (0.5, 0.4): its edges along x and y run on that
        // face, so box and triangle points coincide.
        let tri = [
            Vec3::new(0., 0., -0.3),
            Vec3::new(2., 0., -0.3),
            Vec3::new(0., 2., -0.3),
        ];
        let half = Vec3::new(0.5, 0.4, 0.3);
        let run = |quirks| triangle_box(Vec3::ZERO, Quat::IDENTITY, half, tri, 0.05, 0.1, quirks);
        let c = run(false);
        assert!(!c.is_empty());
        for k in &c {
            // Normals of this routine point from the triangle to the box.
            assert_eq!(k.normal, Vec3::Z, "{k:?}");
            assert_eq!(k.depth, 0.);
            assert_eq!(k.point_a, k.point_b);
        }
        // Chrono divides the zero difference by its zero length
        // (ChNarrowphasePRIMS.cpp:1165).
        assert!(run(true).iter().any(|k| k.normal.x.is_nan()));
    }

    #[test]
    fn touching_edges_take_the_separating_axis() {
        // Edges along x and y cross at z = 2 h with no gap: the witness
        // points coincide up to roundoff.
        let h = 0.25 * 2f64.sqrt();
        let half = |x: f64, y: f64| Vec3::new(x, y, 0.25);
        let qx = Quat::new((PI / 8.).cos(), (PI / 8.).sin(), 0., 0.);
        let qy = Quat::new((PI / 8.).cos(), 0., (PI / 8.).sin(), 0.);
        let run = |quirks| {
            box_box(
                Vec3::ZERO,
                qx,
                half(1., 0.25),
                Vec3::new(0.1, 0.05, 2. * h),
                qy,
                half(0.25, 1.),
                0.03,
                0.1,
                quirks,
            )
        };
        let c = run(false);
        assert_eq!(c.len(), 1);
        assert!((c[0].normal - Vec3::Z).norm() < 1e-12, "{:?}", c[0]);
        assert!(c[0].depth.abs() < 1e-15);
        assert!((c[0].point_a - c[0].point_b).norm() < 1e-15);
        let q = run(true);
        assert_eq!(q.len(), 1);
        // Chrono normalizes the roundoff difference, about (-0.70, 0.60, 0.40).
        assert!(q[0].normal.z < 0.5 && (q[0].normal.norm() - 1.).abs() < 1e-12);
    }
}
