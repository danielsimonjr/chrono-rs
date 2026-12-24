//! Conservative time subdivision for rigid triangles turning about moving origins.
use super::{binary_scale, edges, normal, triangle_sweep, Face, Vec3};
use crate::math::{Frame, Quat};

/// An enclosing time interval in step fractions. The upper sample touches
/// or overlaps. The lower bound may be separated.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImpactInterval {
    pub lower: f64,
    pub upper: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotationSweepError {
    /// Invalid motion, tolerance, geometry or unrepresentable scale.
    InvalidInput,
    /// No reliable decision within the precision or subdivision limit.
    NonConvergence,
}

use RotationSweepError::{InvalidInput, NonConvergence};

pub(in crate::geometry) const MAX_ANGLE: f64 = 1024. * std::f64::consts::TAU;

struct Turn {
    points: Face,
    axis: Vec3,
    angle: f64,
    extent: f64,
}

impl Turn {
    fn new(points: Face, frame: Frame, spin: Vec3) -> Result<Self, RotationSweepError> {
        let angle = spin.norm();
        if !frame.rotation.is_finite()
            || frame.rotation.norm() < f64::MIN_POSITIVE
            || !angle.is_finite()
            || angle > MAX_ANGLE
        {
            return Err(InvalidInput);
        }
        normal(points).map_err(|_| InvalidInput)?;
        let q = frame.rotation.normalized();
        let points = points.map(|p| q.rotate(p));
        let extent = points.map(Vec3::norm).into_iter().fold(0., f64::max);
        Ok(Self {
            points,
            axis: spin.normalized(),
            angle,
            extent,
        })
    }

    fn at(&self, t: f64) -> Face {
        let q = Quat::from_axis_angle(self.axis, self.angle * t);
        self.points.map(|p| q.rotate(p))
    }

    // Each projected vertex coordinate differs from its endpoint chord by
    // at most max|x''| * width² / 8. Translation is linear and the angular
    // acceleration of a vertex has magnitude <= angle² * extent.
    fn deviation(&self, width: f64) -> f64 {
        let angle = self.angle * width;
        self.extent * (angle * angle / 8.).min(2.)
    }
}

#[derive(Clone, Copy)]
struct Sample {
    t: f64,
    faces: [Face; 2],
}

impl Sample {
    fn touching(self, radius: f64) -> Result<bool, RotationSweepError> {
        triangle_sweep(self.faces[0], self.faces[1], [Vec3::ZERO; 2], [radius, 0.])
            .map(|t| t.is_some())
            .map_err(|_| InvalidInput)
    }

    // Separating interval for B-A on a fixed axis.
    fn projection(self, axis: Vec3) -> (f64, f64) {
        let range = |face: Face| {
            let [a, b, c] = face.map(|p| p.dot(axis));
            (a.min(b).min(c), a.max(b).max(c))
        };
        let (amin, amax) = range(self.faces[0]);
        let (bmin, bmax) = range(self.faces[1]);
        (bmin - amax, bmax - amin)
    }
}

// Any fixed direction separating both endpoint hulls *in the same order*
// by more than the radii and chord error excludes the entire interval.
// Midpoint features supply directions only; missing a direction costs work,
// never a sampled miss. Rounded edges require point-edge and point-point
// axes in addition to the usual triangle separating axes.
fn separated(left: Sample, mid: Sample, right: Sample, margin_at: impl Fn(Vec3) -> f64) -> bool {
    let separates = |d: Vec3| {
        let length = d.norm();
        if !length.is_normal() {
            return false;
        }
        let n = d / length;
        let margin = margin_at(n);
        let (lo, hi) = left.projection(n);
        if lo > margin {
            return right.projection(n).0 > margin;
        }
        if hi < -margin {
            return right.projection(n).1 < -margin;
        }
        false
    };
    let [a, b] = mid.faces;
    for [p, q, r] in [a, b] {
        if separates((q - p).cross(r - p)) {
            return true;
        }
    }
    for (p, u) in edges(a) {
        for (q, v) in edges(b) {
            let w = q - p;
            if separates(u.cross(v))
                || separates(w)
                || separates(u.cross(w.cross(u)))
                || separates(v.cross(w.cross(v)))
            {
                return true;
            }
        }
    }
    false
}

/// First contact of closed two-sided triangles with nonnegative spherical
/// offsets of positive sum. Each initial frame poses its local triangle.
/// The frame origins translate by `travel`; world rotation vectors `spin`
/// specify fixed axes and total radians, including up to 1024 full turns.
///
/// Returns `Ok(None)` only if separation is established over the whole step.
/// The returned bracket spans at most `tolerance` (a fraction in `(0,1]`).
/// Exact grazing and very close passes may return `NonConvergence` when
/// floating-point resolution or 16,384 subdivisions cannot certify a result.
/// This query does not integrate motion or apply collision impulses.
pub fn rotating_triangle_sweep(
    triangles: [Face; 2],
    frames: [Frame; 2],
    travel: [Vec3; 2],
    spin: [Vec3; 2],
    radii: [f64; 2],
    tolerance: f64,
) -> Result<Option<ImpactInterval>, RotationSweepError> {
    let mut budget = 1 << 14;
    rotation_with_budget(
        triangles,
        frames,
        travel,
        spin,
        radii,
        Some(tolerance),
        &mut budget,
    )
}

pub(in crate::geometry) fn rotation_with_budget(
    triangles: [Face; 2],
    frames: [Frame; 2],
    travel: [Vec3; 2],
    spin: [Vec3; 2],
    radii: [f64; 2],
    tolerance: Option<f64>,
    budget: &mut usize,
) -> Result<Option<ImpactInterval>, RotationSweepError> {
    // A transient crossing only needs a confirmed interior sample.
    // Do not refine a face pair touching at either discrete endpoint.
    let transient = tolerance.is_none();
    let tolerance = tolerance.unwrap_or(1.);
    let radius = radii[0] + radii[1];
    if !(tolerance > 0. && tolerance <= 1.) {
        return Err(InvalidInput);
    }
    if !radius.is_finite() || radius <= 0. || radii.iter().any(|r| *r < 0.) {
        return Err(InvalidInput);
    }
    let offset = frames[1].position - frames[0].position;
    let speed = travel[1] - travel[0];
    let mut scale = radius;
    for p in triangles.into_iter().flatten().chain([offset, speed]) {
        if !p.is_finite() {
            return Err(InvalidInput);
        }
        scale = scale.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
    }
    let scale = binary_scale(scale);
    let radius = radius / scale;
    let offset = offset / scale;
    let speed = speed / scale;
    let [a, b] = triangles.map(|tri| tri.map(|p| p / scale));
    let a = Turn::new(a, frames[0], spin[0])?;
    let b = Turn::new(b, frames[1], spin[1])?;
    let sample = |t: f64| Sample {
        t,
        faces: [a.at(t), b.at(t).map(|p| p + offset + t * speed)],
    };
    let first = sample(0.);
    if transient && (first.touching(radius)? || sample(1.).touching(radius)?) {
        return Ok(None);
    }
    if a.angle == 0. && b.angle == 0. {
        return triangle_sweep(
            first.faces[0],
            first.faces[1],
            [Vec3::ZERO, speed],
            [radius, 0.],
        )
        .map_err(|_| InvalidInput)
        .map(|hit| hit.map(|t| ImpactInterval { lower: t, upper: t }));
    }
    if !transient && first.touching(radius)? {
        return Ok(Some(ImpactInterval {
            lower: 0.,
            upper: 0.,
        }));
    }
    let last = sample(1.);
    let mut upper = if !transient && last.touching(radius)? {
        1.
    } else {
        f64::INFINITY
    };
    // Conservative projection slack for normalized coordinates, rotation
    // evaluation and rounding the argument to sin/cos over multiple turns.
    let slack = 128. * f64::EPSILON * (1. + a.angle * a.extent + b.angle * b.extent);
    let mut stack = vec![(first, last)];
    let mut remaining = 1 << 14;
    while let Some((left, right)) = stack.pop() {
        // Depth-first in chronological order: all earlier intervals were
        // excluded. A previously confirmed contact is a valid upper bound
        // even if it lies to the right of this narrow unresolved interval.
        if upper < left.t {
            return Err(NonConvergence);
        }
        if upper - left.t <= tolerance {
            return Ok(Some(ImpactInterval {
                lower: left.t,
                upper,
            }));
        }
        let width = right.t - left.t;
        let mid = sample(left.t + 0.5 * width);
        if *budget == 0 {
            return Err(NonConvergence);
        }
        if mid.t <= left.t || mid.t >= right.t || remaining == 0 {
            // A dyadic split can land just before impact. Projection slack
            // then keeps that leaf unresolved while a confirmed hit is
            // in its next sibling. Look ahead only within the requested
            // bracket; a failed probe cannot establish separation.
            let probe = (left.t + 0.5 * tolerance).min(1.);
            if probe > left.t && probe - left.t <= tolerance && sample(probe).touching(radius)? {
                return Ok(Some(ImpactInterval {
                    lower: left.t,
                    upper: probe,
                }));
            }
            return Err(NonConvergence);
        }
        remaining -= 1;
        *budget -= 1;
        let da = a.deviation(width);
        let db = b.deviation(width);
        // Only the component of the test axis perpendicular to each
        // spin axis sees its chord error. In particular a spinning disk
        // has no deviation at all along its own axis.
        let margin_at =
            |n: Vec3| radius + slack + da * n.cross(a.axis).norm() + db * n.cross(b.axis).norm();
        if separated(left, mid, right, margin_at) {
            continue;
        }
        if mid.touching(radius)? {
            upper = mid.t;
        } else {
            stack.push((mid, right));
        }
        stack.push((left, mid));
    }
    if upper.is_finite() {
        Err(NonConvergence)
    } else {
        Ok(None)
    }
}
