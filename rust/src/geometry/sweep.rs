//! Continuous rigid motion of two triangles with spherical offsets.
use super::Vec3;
mod rotation;
pub use rotation::{rotating_triangle_sweep, ImpactInterval, RotationSweepError};
pub(in crate::geometry) use rotation::{rotation_with_budget, MAX_ANGLE};

/// First rotating mesh impact. The reported faces overlap at the upper
/// bound and may be one of several pairs reaching contact within tolerance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotatingMeshImpact {
    pub lower: f64,
    pub upper: f64,
    pub faces: [usize; 2],
}

/// First contact on a pair of indexed surfaces under translation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshImpact {
    /// Fraction of the supplied displacements in `[0, 1]`.
    pub fraction: f64,
    /// Original zero-based face indices in query order.
    pub faces: [usize; 2],
}

/// Invalid geometry or sweep parameters, or an exhausted mesh query budget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InvalidSweep;

// Fraction of the step in which a closest feature remains valid.
struct Interval(f64, f64);
impl Interval {
    // Intersect with x + t*v >= 0.
    fn clip(&mut self, x: f64, v: f64) {
        if v > 0. {
            self.0 = self.0.max(-x / v);
        } else if v < 0. {
            self.1 = self.1.min(-x / v);
        } else if x < 0. {
            self.1 = -1.;
        }
    }
    fn range(&mut self, x: f64, v: f64, lo: f64, hi: f64) {
        self.clip(x - lo, v);
        self.clip(hi - x, -v);
    }
    fn first(self) -> f64 {
        if self.0 <= self.1 {
            self.0
        } else {
            f64::INFINITY
        }
    }

    // Solve |p+t*v| <= r in the subspace perpendicular to a vertex
    // or edge. Use the line's closest approach, avoiding subtraction of
    // two travel-sized squares when a fast particle passes a small target.
    fn ball(self, p: Vec3, v: Vec3, r: f64) -> f64 {
        let Self(lo, hi) = self;
        if lo > hi {
            return f64::INFINITY;
        }
        let start = p + lo * v;
        if start.norm() <= r {
            return lo;
        }
        // Bound the direction without rounding each component to a
        // unit vector. Normalize the cross product only after computing
        // it, preserving exact oblique tangencies such as a 5-12-13 hit.
        let scale = binary_scale(v.x.abs().max(v.y.abs()).max(v.z.abs()));
        let u = v / scale;
        if start.dot(u) >= 0. {
            return f64::INFINITY;
        }
        let end = p + hi * v;
        let approach = -end.dot(u);
        if approach >= 0. {
            // The closest point on the interval is its upper endpoint.
            // Test it directly: a rounded root just above 1 can miss an
            // exact final touch, while clamping can accept a near miss.
            let distance = end.norm();
            if distance > r {
                return f64::INFINITY;
            }
            // Solve backwards from inside the sphere using the
            // rationalized root to avoid cancellation at final touch.
            let gap = (r - distance) * (r + distance);
            if gap == 0. {
                return hi;
            }
            let back = gap / ((approach * approach + u.norm_squared() * gap).sqrt() + approach);
            return (hi - back / scale).max(lo);
        }
        let speed = u.norm();
        let d = p.cross(u).norm() / speed;
        if d > r {
            return f64::INFINITY;
        }
        let half = ((r - d) * (r + d)).sqrt();
        ((-p.dot(u) - half * speed) / u.norm_squared() / scale).clamp(lo, hi)
    }
}

fn binary_scale(size: f64) -> f64 {
    f64::from_bits(size.to_bits() & (0x7ff << 52)).max(f64::MIN_POSITIVE)
}

type Face = [Vec3; 3];
fn edges([a, b, c]: Face) -> [(Vec3, Vec3); 3] {
    [(a, b - a), (b, c - b), (c, a - c)]
}

fn normal([a, b, c]: Face) -> Result<Vec3, InvalidSweep> {
    let cross = (b - a).cross(c - a);
    if cross.norm() < f64::MIN_POSITIVE {
        return Err(InvalidSweep);
    }
    Ok(cross.normalized())
}

// Clip a moving point to the triangular prism, excluding rounded edges.
fn prism(face: Face, n: Vec3, p: Vec3, v: Vec3, r: f64) -> f64 {
    let mut time = Interval(0., 1.);
    time.range((p - face[0]).dot(n), v.dot(n), -r, r);
    for (a, e) in edges(face) {
        let side = n.cross(e);
        time.clip((p - a).dot(side), v.dot(side));
    }
    time.first()
}

/// Earliest fraction in `[0,1]` at which two closed, two-sided triangles
/// translated by the supplied world displacements come within the sum of
/// their radii. Includes tangency and initial overlap. Returns `Ok(None)`
/// on a miss. Both triangles must have area and at least one radius must
/// be positive. Orientations are constant throughout the query.
///
/// This is a geometric query only. It does not advance a system or apply
/// the one-sided winding and shared-feature rules of the discrete solver.
pub fn triangle_sweep(
    first: Face,
    second: Face,
    travel: [Vec3; 2],
    radii: [f64; 2],
) -> Result<Option<f64>, InvalidSweep> {
    let radius = radii[0] + radii[1];
    if !radius.is_finite() || radius <= 0. || radii.iter().any(|r| *r < 0.) {
        return Err(InvalidSweep);
    }
    // Recenter before scaling to avoid overflow in products. Hold A still.
    let a = first.map(|x| x - first[0]);
    let b = second.map(|x| x - first[0]);
    let v = travel[1] - travel[0];
    let mut scale = radius;
    for x in a.into_iter().chain(b).chain([v]) {
        if !x.is_finite() {
            return Err(InvalidSweep);
        }
        scale = scale.max(x.x.abs()).max(x.y.abs()).max(x.z.abs());
    }
    // A power of two preserves binary endpoint tangencies. Dividing
    // all terms by an arbitrary extent can move an exact t=1 outside.
    let scale = binary_scale(scale);
    let a = a.map(|x| x / scale);
    let b = b.map(|x| x / scale);
    let v = v / scale;
    let r = radius / scale;
    if r < f64::MIN_POSITIVE.sqrt() {
        return Err(InvalidSweep);
    }
    let (na, nb) = (normal(a)?, normal(b)?);
    let mut first = f64::INFINITY;
    for (face, n, other, motion) in [(a, na, b, v), (b, nb, a, -v)] {
        for (point, edge) in edges(other) {
            // Initial core intersections can pierce a face away from
            // every vertex and edge pair. Test the static segment itself.
            if prism(face, n, point, edge, 0.).is_finite() {
                return Ok(Some(0.));
            }
            first = first.min(prism(face, n, point, motion, r));
            for (origin, span) in edges(face) {
                let p = point - origin;
                let axis = span.normalized();
                let mut time = Interval(0., 1.);
                time.range(p.dot(axis), motion.dot(axis), 0., span.norm());
                first = first.min(time.ball(p.cross(axis), motion.cross(axis), r));
            }
        }
    }
    for (pa, ea) in edges(a) {
        for (pb, eb) in edges(b) {
            let gap = pb - pa;
            first = first.min(Interval(0., 1.).ball(gap, v, r));
            // For skew edges, the closest points on the infinite lines
            // must lie within both finite segments. Parallel overlaps
            // always admit at least one vertex-edge witness.
            let cross = ea.cross(eb);
            let length = cross.norm();
            if length < f64::MIN_POSITIVE {
                continue;
            }
            let n = cross / length;
            let mut time = Interval(0., 1.);
            time.range(gap.dot(n), v.dot(n), -r, r);
            for dir in [eb.cross(n), ea.cross(n)] {
                time.range(gap.dot(dir), v.dot(dir), 0., length);
            }
            first = first.min(time.first());
        }
    }
    Ok(first.is_finite().then_some(first))
}

// Closest core pair for a separated sample. An intersecting pair need not
// have a unique normal; return no witness rather than inventing one.
pub(crate) fn closest_triangle_cores(first: Face, second: Face) -> Option<[Vec3; 2]> {
    use super::{triangle_projection, TriangleProjection};
    let base = first[0];
    let a = first.map(|p| p - base);
    let b = second.map(|p| p - base);
    let size = a.into_iter().chain(b).map(Vec3::norm).fold(0., f64::max);
    if !size.is_normal() {
        return None;
    }
    let scale = binary_scale(size);
    let a = a.map(|p| p / scale);
    let b = b.map(|p| p / scale);
    let mut best = None;
    let mut distance = f64::INFINITY;
    let mut consider = |pa: Vec3, pb: Vec3| {
        let d = (pb - pa).norm();
        if d < distance {
            distance = d;
            best = Some([pa, pb]);
        }
    };
    for (face, other, reverse) in [(a, b, false), (b, a, true)] {
        let n = normal(face).ok()?;
        for (p, edge) in edges(other) {
            if prism(face, n, p, edge, 0.).is_finite() {
                return None;
            }
            let delta = match triangle_projection(&face, p, n)? {
                TriangleProjection::Face(h) => n * h,
                TriangleProjection::Boundary(_, v) => v,
            };
            if reverse {
                consider(p, p - delta);
            } else {
                consider(p - delta, p);
            }
        }
    }
    // Endpoint minima are already covered. Only interior minima on
    // nonparallel edge pairs remain.
    for (p, u) in edges(a) {
        for (q, v) in edges(b) {
            let cross = u.cross(v);
            let length = cross.norm();
            if !length.is_normal() {
                continue;
            }
            let n = cross / length;
            let s = (q - p).dot(v.cross(n)) / length;
            let t = (q - p).dot(u.cross(n)) / length;
            if (0.0..=1.).contains(&s) && (0.0..=1.).contains(&t) {
                consider(p + s * u, q + t * v);
            }
        }
    }
    let [pa, pb] = best?;
    // The distance vector must support both triangles. Very close cores
    // or ill-conditioned features can leave the direction indeterminate.
    if distance <= 128. * f64::EPSILON {
        return None;
    }
    let d = pb - pa;
    if a.iter().any(|p| (*p - pa).dot(d) > 128. * f64::EPSILON)
        || b.iter().any(|p| (*p - pb).dot(d) < -128. * f64::EPSILON)
    {
        return None;
    }
    Some([base + pa * scale, base + pb * scale])
}
