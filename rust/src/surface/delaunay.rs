// Copyright (c) 2026 projectchrono.org. BSD license, see LICENSE.
//! Unconstrained XY point sets. Chrono's Bowyer-Watson ordering is kept
//! separately from the optional hull and empty-circle verification path.
use super::{ConnectedAsset, TriangleMesh, Vec3};
use std::collections::{BTreeMap, BTreeSet};

pub const MAX_DELAUNAY_POINTS: usize = 4096;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DelaunayError {
    /// A point was nonfinite or outside the XY plane.
    InvalidPoint(usize),
    /// The input or intermediate triangulation exceeded a work limit.
    Limit,
    /// No triangles remained after removing the enclosing triangle.
    Empty,
    /// Arithmetic overflow, invalid faces, or a failed consistency check.
    Precision,
}

impl std::fmt::Display for DelaunayError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidPoint(i) => write!(f, "point {i} must be finite with z = 0"),
            Self::Limit => f.write_str("Delaunay work limit exceeded"),
            Self::Empty => f.write_str("point set did not produce any triangles"),
            Self::Precision => f.write_str("could not verify a valid triangulation"),
        }
    }
}
impl std::error::Error for DelaunayError {}

use DelaunayError::{Empty, InvalidPoint, Limit, Precision};
type Face = [usize; 3];

fn cross(a: Vec3, b: Vec3) -> f64 {
    a.x * b.y - a.y * b.x
}

fn bounds(points: &[Vec3]) -> Result<(Vec3, f64), DelaunayError> {
    if points.len() > MAX_DELAUNAY_POINTS {
        return Err(Limit);
    }
    let mut lo = points.first().copied().unwrap_or(Vec3::ZERO);
    let mut hi = lo;
    for (i, p) in points.iter().enumerate() {
        if !p.is_finite() || p.z != 0. {
            return Err(InvalidPoint(i));
        }
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
    }
    let extent = (hi.x - lo.x).max(hi.y - lo.y);
    if !extent.is_finite() {
        return Err(Precision);
    }
    Ok((lo, extent))
}

// Use the same operation order and absolute cutoffs as ChDelaunay2D.
// A failed collinearity test means the face is outside the cavity.
fn circumcircle([a, b, c]: [Vec3; 3]) -> Result<Option<(Vec3, f64)>, DelaunayError> {
    let d = 2. * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-14 {
        return Ok(None);
    }
    let square = |p: Vec3| p.x * p.x + p.y * p.y;
    let [aa, bb, cc] = [a, b, c].map(square);
    let x = (aa * (b.y - c.y) + bb * (c.y - a.y) + cc * (a.y - b.y)) / d;
    let y = (aa * (c.x - b.x) + bb * (a.x - c.x) + cc * (b.x - a.x)) / d;
    let center = Vec3::new(x, y, 0.);
    let r2 = square(a - center);
    if !d.is_finite() || !r2.is_finite() {
        return Err(Precision);
    }
    Ok(Some((center, r2 - 1e-12 * r2.max(1.))))
}

// In checked mode points have unit span. Compare a translated determinant
// to its term magnitudes, treating roundoff-level ties as cocircular.
fn inside([a, b, c]: [Vec3; 3]) -> bool {
    let mut det = 0.;
    let mut scale = 0.;
    for (u, v, w) in [(a, b, c), (b, c, a), (c, a, b)] {
        let length = w.x * w.x + w.y * w.y;
        det += cross(u, v) * length;
        scale += ((u.x * v.y).abs() + (u.y * v.x).abs()) * length;
    }
    det > scale * (32. * f64::EPSILON)
}

fn edges([a, b, c]: Face) -> [(usize, usize); 3] {
    [(a, b), (b, c), (c, a)]
}
fn key(a: usize, b: usize) -> (usize, usize) {
    (a.min(b), a.max(b))
}

fn insert(
    points: &[Vec3],
    lo: Vec3,
    delta: f64,
    checked: bool,
) -> Result<Vec<Face>, DelaunayError> {
    let n = points.len();
    let mut vertices = points.to_vec();
    vertices.extend([
        Vec3::new(lo.x - delta, lo.y - delta, 0.),
        Vec3::new(lo.x + 2. * delta, lo.y - delta, 0.),
        Vec3::new(lo.x + 0.5 * delta, lo.y + 2. * delta, 0.),
    ]);
    if vertices[n..].iter().any(|v| !v.is_finite()) {
        return Err(Precision);
    }
    let mut faces = vec![[n, n + 1, n + 2]];
    let mut circles = Vec::new();
    if !checked {
        circles.push(circumcircle(faces[0].map(|i| vertices[i]))?);
    }
    let mut bad = Vec::new();
    let mut sides = Vec::new();
    let mut counts = BTreeMap::new();
    for (id, &p) in points.iter().enumerate() {
        bad.clear();
        sides.clear();
        counts.clear();
        for (i, &face) in faces.iter().enumerate() {
            let remove = if checked {
                inside(face.map(|j| vertices[j] - p))
            } else if let Some((center, threshold)) = circles[i] {
                let d = p - center;
                let d2 = d.x * d.x + d.y * d.y;
                if !d2.is_finite() {
                    return Err(Precision);
                }
                d2 < threshold
            } else {
                false
            };
            if remove {
                bad.push(i);
                for (a, b) in edges(face) {
                    sides.push((a, b));
                    *counts.entry(key(a, b)).or_insert(0usize) += 1;
                }
            }
        }
        // C++ deletes in descending index order by swapping with the last
        // triangle. Replaying the directed cavity edges preserves face IDs.
        for &i in bad.iter().rev() {
            faces.swap_remove(i);
            if !checked {
                circles.swap_remove(i);
            }
        }
        for &(a, b) in &sides {
            if counts[&key(a, b)] == 1 {
                let face = [id, a, b];
                if !checked {
                    circles.push(circumcircle(face.map(|i| vertices[i]))?);
                }
                faces.push(face);
            }
        }
        // A planar triangulation with the three enclosing vertices has
        // at most 2k + 1 faces after k insertions.
        if faces.len() > 2 * (id + 1) + 1 {
            return Err(Limit);
        }
    }
    faces.retain(|face| face.iter().all(|&i| i < n));
    Ok(faces)
}

/// Raw Chrono triangles in insertion-dependent order. Empty output is
/// valid. Uses the original absolute tolerances and finite supertriangle.
pub fn bowyer_watson(points: &[Vec3]) -> Result<Vec<[usize; 3]>, DelaunayError> {
    let (lo, extent) = bounds(points)?;
    if points.len() < 3 || extent == 0. {
        return Ok(vec![]);
    }
    insert(points, lo, 10. * extent, false)
}

fn asset(points: &[Vec3], mut faces: Vec<Face>) -> Result<ConnectedAsset, DelaunayError> {
    if faces.is_empty() {
        return Err(Empty);
    }
    // ChDelaunay2D stores the original order for normal indices, even
    // when it reverses the face winding for the position indices.
    let normal_indices = faces.iter().map(|f| f.map(Some)).collect();
    for face in &mut faces {
        let [a, b, c] = face.map(|i| points[i]);
        if cross(b - a, c - a) < 0. {
            face.swap(1, 2);
        }
    }
    let mesh = TriangleMesh::new(points.to_vec(), faces).map_err(|_| Precision)?;
    if !mesh.area().is_finite() {
        return Err(Precision);
    }
    Ok(ConnectedAsset {
        normal_indices,
        normals: vec![Vec3::Z; points.len()],
        ..ConnectedAsset::new(mesh)
    })
}

// Verify that distinct points are covered, interior edges have opposite
// directions, the outer boundary is convex, and every open circle is empty.
fn verified(points: &[Vec3], extent: f64, faces: &[Face]) -> bool {
    if faces.is_empty() {
        return false;
    }
    // Scale differences, not coordinates, so subtracting the lower bound
    // does not erase small separations on one side of a long mesh.
    let diff = |p: Vec3, q: Vec3| Vec3::new((p.x - q.x) / extent, (p.y - q.y) / extent, 0.);
    let tolerance = |u: Vec3, v: Vec3| 8. * f64::EPSILON * ((u.x * v.y).abs() + (u.y * v.x).abs());
    let mut used = BTreeSet::new();
    let mut boundary = BTreeSet::new();
    for &face in faces {
        let [a, b, c] = face.map(|i| points[i]);
        let u = diff(b, a);
        let v = diff(c, a);
        if cross(u, v) <= tolerance(u, v)
            || points
                .iter()
                .any(|&p| inside([diff(a, p), diff(b, p), diff(c, p)]))
        {
            return false;
        }
        used.extend(face);
        for side in edges(face) {
            if !boundary.insert(side) {
                return false;
            }
        }
    }
    if used.len() != points.len() {
        return false;
    }
    let mut exterior = 0;
    for &(a, b) in &boundary {
        if boundary.contains(&(b, a)) {
            continue;
        }
        exterior += 1;
        let u = diff(points[b], points[a]);
        if points.iter().any(|&p| {
            let v = diff(p, points[a]);
            cross(u, v) < -tolerance(u, v)
        }) {
            return false;
        }
    }
    exterior + faces.len() + 2 == 2 * points.len()
}

impl ConnectedAsset {
    /// Chrono-compatible XY triangulation with +Z normals. As in Chrono,
    /// repeated or near-coincident input points can remain unused.
    pub fn delaunay_2d(points: &[Vec3]) -> Result<Self, DelaunayError> {
        asset(points, bowyer_watson(points)?)
    }

    /// Triangulate a whole convex hull with uniform normalization and bounded
    /// supertriangle expansion. Require distinct points. A failure to verify
    /// coverage or the floating-point empty-circle criterion returns an error.
    pub fn delaunay_hull(points: &[Vec3]) -> Result<Self, DelaunayError> {
        let (lo, extent) = bounds(points)?;
        if points.len() < 3 || extent == 0. {
            return Err(Empty);
        }
        let unit: Vec<_> = points
            .iter()
            .map(|p| Vec3::new((p.x - lo.x) / extent, (p.y - lo.y) / extent, 0.))
            .collect();
        for scale in [10., 1_024., 1_048_576.] {
            let faces = insert(&unit, Vec3::ZERO, scale, true)?;
            if verified(points, extent, &faces) {
                return asset(points, faces);
            }
        }
        Err(Precision)
    }
}
