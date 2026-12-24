//! Scalar geometry helpers from ChCollisionUtilsBullet.cpp.
//! Inputs use a common coordinate system. Box queries are box-local.
//! Directions must be unit length. Parameters are signed distances.
use super::scalar::V;
use crate::math::Vec3;

// Clip a surface segment against the three pairs of box faces. Return
// parameters along the segment, also used to sample the capsule axis.
pub(super) fn clip(center: V, axis: V, half: V, length: f32, tol: f32) -> Option<[f32; 2]> {
    let mut lo = -1e18_f32;
    let mut hi = 1e18_f32;
    for (c, a, h) in [
        (center.0, axis.0, half.0),
        (center.1, axis.1, half.1),
        (center.2, axis.2, half.2),
    ] {
        if a.abs() < tol {
            if c.abs() > h {
                return None;
            }
        } else {
            let t1 = (-h - c) / a;
            let t2 = (h - c) / a;
            lo = lo.max(t1.min(t2));
            hi = hi.min(t1.max(t2));
            if lo > hi {
                return None;
            }
        }
    }
    (lo <= length && hi >= -length).then_some([lo.max(-length), hi.min(length)])
}

/// Invalid dimensions, direction, tolerance or scalar range.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct InvalidQuery;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxPoint {
    pub point: Vec3,
    /// Axes clamped to the boundary (x=1, y=2, z=4).
    pub mask: u8,
    pub inside: bool,
    /// Signed axis of the nearest supporting plane. On ties, prefer
    /// X to Y to Z, then positive to negative on the selected axis.
    pub face: i8,
}

fn finite(v: V) -> Result<V, InvalidQuery> {
    if v.widened().is_finite() {
        Ok(v)
    } else {
        Err(InvalidQuery)
    }
}

fn unit(v: Vec3) -> Result<V, InvalidQuery> {
    let u = V::narrow(v);
    if (u.sq() - 1.).abs() <= 4. * f32::EPSILON {
        Ok(u)
    } else {
        Err(InvalidQuery)
    }
}

fn half_box(v: Vec3) -> Result<V, InvalidQuery> {
    let h = finite(V::narrow(v))?;
    if h.0 > 0. && h.1 > 0. && h.2 > 0. {
        Ok(h)
    } else {
        Err(InvalidQuery)
    }
}

fn tolerance(t: f64) -> Result<f32, InvalidQuery> {
    let t = t as f32;
    if t > 0. && t < 1. {
        Ok(t)
    } else {
        Err(InvalidQuery)
    }
}

fn length(h: f64) -> Result<f32, InvalidQuery> {
    if h >= 0. && (h as f32).is_finite() && (h == 0. || h as f32 > 0.) {
        Ok(h as f32)
    } else {
        Err(InvalidQuery)
    }
}

pub(super) fn snap(h: V, p: V) -> (V, u8) {
    let q = V(
        p.0.clamp(-h.0, h.0),
        p.1.clamp(-h.1, h.1),
        p.2.clamp(-h.2, h.2),
    );
    let mask = u8::from(p.0 != q.0) | (u8::from(p.1 != q.1) << 1) | (u8::from(p.2 != q.2) << 2);
    (q, mask)
}

pub fn point_box(half: Vec3, point: Vec3) -> Result<BoxPoint, InvalidQuery> {
    let h = half_box(half)?;
    let p = finite(V::narrow(point))?;
    let (q, mask) = snap(h, p);
    let mut face = 0;
    let mut dist = 1e18_f32;
    for (axis, x, r) in [(1, p.0, h.0), (2, p.1, h.1), (3, p.2, h.2)] {
        for (id, offset) in [(axis, x - r), (-axis, x + r)] {
            if offset.abs() < dist {
                face = id;
                dist = offset.abs();
            }
        }
    }
    if face == 0 {
        return Err(InvalidQuery);
    }
    Ok(BoxPoint {
        point: q.widened(),
        mask,
        inside: mask == 0,
        face,
    })
}

/// Orthogonal projection on an infinite line and distance from the line.
pub fn project_line(
    origin: Vec3,
    direction: Vec3,
    point: Vec3,
) -> Result<(Vec3, f64), InvalidQuery> {
    let a = finite(V::narrow(origin))?;
    let d = unit(direction)?;
    let p = finite(V::narrow(point))?;
    let q = finite(a + d * (p - a).dot(d))?;
    let distance = (q - p).len();
    if !distance.is_finite() {
        return Err(InvalidQuery);
    }
    Ok((q.widened(), distance.into()))
}

fn plane(a: V, d: V, p: V, n: V, tol: f32) -> Result<Option<f32>, InvalidQuery> {
    let nd = n.dot(d);
    if nd.abs() < tol {
        return Ok(None);
    }
    let t = n.dot(p - a) / nd;
    if t.is_finite() {
        Ok(Some(t))
    } else {
        Err(InvalidQuery)
    }
}

/// Parallel lines, including those lying in the plane, return no parameter.
pub fn line_plane(
    origin: Vec3,
    direction: Vec3,
    point: Vec3,
    normal: Vec3,
    tol: f64,
) -> Result<Option<f64>, InvalidQuery> {
    let t = plane(
        finite(V::narrow(origin))?,
        unit(direction)?,
        finite(V::narrow(point))?,
        unit(normal)?,
        tolerance(tol)?,
    )?;
    Ok(t.map(f64::from))
}

/// Segment parameterization is center + t direction, with |t| <= half_length.
/// A tangent contact gives an interval with equal endpoints.
pub fn segment_box(
    half: Vec3,
    center: Vec3,
    direction: Vec3,
    half_length: f64,
    tol: f64,
) -> Result<Option<[f64; 2]>, InvalidQuery> {
    let h = half_box(half)?;
    let c = finite(V::narrow(center))?;
    let d = unit(direction)?;
    let length = length(half_length)?;
    if length > 1e18 || c.sq() > 1e36 || h.sq() > 1e36 {
        return Err(InvalidQuery);
    }
    Ok(clip(c, d, h, length, tolerance(tol)?).map(|range| range.map(f64::from)))
}

/// Clip a segment against a finite cylinder including its caps. Both
/// segments use a center, unit direction and half length.
pub fn segment_cylinder(
    segment: (Vec3, Vec3, f64),
    cylinder: (Vec3, Vec3, f64),
    radius: f64,
    tol: f64,
) -> Result<Option<[f64; 2]>, InvalidQuery> {
    let (s, d, h) = (
        finite(V::narrow(segment.0))?,
        unit(segment.1)?,
        length(segment.2)?,
    );
    let (center, axis, height) = (
        finite(V::narrow(cylinder.0))?,
        unit(cylinder.1)?,
        length(cylinder.2)?,
    );
    let r = length(radius)?;
    let tol = tolerance(tol)?;
    let v = s - center;
    let dot = axis.dot(d);
    let axial = v.dot(axis);
    let a = 1. - dot * dot;
    let b = v.dot(d) - axial * dot;
    let c = v.sq() - axial * axial - r * r;
    if height == 0. || r * r == 0. || !c.is_finite() {
        return Err(InvalidQuery);
    }
    let (mut lo, mut hi) = if a.abs() < tol {
        if (v - axis * axial).sq() > r * r {
            return Ok(None);
        }
        (-h, h)
    } else {
        let disc = b * b - a * c;
        if !disc.is_finite() || a < 0. {
            return Err(InvalidQuery);
        }
        if disc < 0. {
            return Ok(None);
        }
        let delta = disc.sqrt();
        ((-b - delta) / a, (-b + delta) / a)
    };
    let top = finite(center + axis * height)?;
    let bottom = finite(center - axis * height)?;
    if let Some(t1) = plane(s, d, top, axis, tol)? {
        let t2 = plane(s, d, bottom, axis, tol)?.ok_or(InvalidQuery)?;
        lo = lo.max(t1.min(t2));
        hi = hi.min(t1.max(t2));
    } else {
        let d1 = axis.dot(top - s).abs();
        let d2 = axis.dot(bottom - s).abs();
        if !d1.is_finite() || !d2.is_finite() {
            return Err(InvalidQuery);
        }
        if d1 > 2. * height || d2 > 2. * height {
            return Ok(None);
        }
    }
    lo = lo.max(-h);
    hi = hi.min(h);
    Ok((lo <= hi).then_some([lo.into(), hi.into()]))
}
