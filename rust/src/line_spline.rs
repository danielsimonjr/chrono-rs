// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Three-dimensional ChLineBSpline curves and shared ChLine queries.
use crate::{bspline::Basis, color::Color, math::Vec3};

#[derive(Clone, Debug, PartialEq)]
pub struct LineBSpline {
    basis: Basis,
    points: Vec<Vec3>,
    closed: bool,
}

impl LineBSpline {
    /// Open splines default to clamped uniform knots. Closing regenerates
    /// uniformly spaced knots and repeats the first degree controls.
    pub fn new(
        degree: usize,
        mut points: Vec<Vec3>,
        knots: Option<Vec<f64>>,
        closed: bool,
    ) -> Option<Self> {
        if !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        let basis = Basis::for_curve(degree, &mut points, knots, closed)?;
        Some(Self {
            basis,
            points,
            closed,
        })
    }

    pub fn basis(&self) -> &Basis {
        &self.basis
    }

    /// Control points, including the repeated controls of a closed curve.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// ChLineBSpline::SetClosed. Closing appends the first degree controls
    /// and uses uniform knots; reopening drops the last degree controls and
    /// uses clamped uniform knots. Custom knots are discarded in both cases,
    /// as in C++. Setting the current state changes nothing.
    pub fn set_closed(&mut self, closed: bool) -> bool {
        if closed == self.closed {
            return true;
        }
        let degree = self.basis.degree();
        let mut points = self.points.clone();
        if !closed {
            points.truncate(points.len() - degree);
        }
        let Some(basis) = Basis::for_curve(degree, &mut points, None, closed) else {
            return false;
        };
        (self.basis, self.points, self.closed) = (basis, points, closed);
        true
    }

    /// Evaluate at normalized t. Open curves extrapolate their endpoint
    /// polynomials. For closed curves Chrono evaluates the signed t % 1.
    pub fn evaluate(&self, t: f64) -> Option<Vec3> {
        self.sample(t, 0)
    }

    /// Return dP/du in the original knot coordinate, as in GetTangent.
    pub fn tangent(&self, t: f64) -> Option<Vec3> {
        self.sample(t, 1)
    }

    fn sample(&self, t: f64, order: usize) -> Option<Vec3> {
        let u = self.basis.curve_parameter(t, self.closed)?;
        let (first, table) = self.basis.evaluate(u, order)?;
        let mut result = Vec3::ZERO;
        for (&point, &weight) in self.points[first..].iter().zip(&table[order]) {
            result += point * weight;
        }
        result.is_finite().then_some(result)
    }
}

/// Best parameter found by the bounded ChLine search. When the tolerance
/// was missed, the estimate remains usable as an approximate projection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    pub parameter: f64,
    pub converged: bool,
}

/// Chrono's sampled distances use the approximate ChLine projection
/// and are sensitive to parameterization.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveDistance {
    pub mean: f64,
    pub maximum: f64,
}

fn distance_budget(line: &(impl Line + ?Sized), samples: usize) -> Option<()> {
    // Per projection: 4 * complexity intervals, both neighbors, up to
    // twelve iterations, and the final witness. Allow one extra sample.
    let cost = line.complexity().checked_mul(4)?.checked_add(16)?;
    (samples > 0 && samples.checked_add(1)?.checked_mul(cost)? <= 1_000_000).then_some(())
}

// Keep Chrono's repeated floating-point addition. For some sample counts
// (e.g. 10) the last value rounds just below 1 and contributes an extra point.
pub(crate) fn distance_samples(line: &(impl Line + ?Sized), samples: usize) -> Option<Vec<Vec3>> {
    distance_budget(line, samples)?;
    let mut points = Vec::with_capacity(samples + 1);
    let step = 1. / samples as f64;
    let mut t = 0.;
    while t < 1. {
        points.push(line.evaluate(t)?);
        t += step;
    }
    Some(points)
}

pub(crate) enum DistancePass {
    Accumulate,
    Symmetric,
    Directed,
}

// Each Wasm curve owns a separate instance. Split the two directions at
// the sample buffer so both passes can reuse the live native curve.
pub(crate) fn distance_pass(
    target: &(impl Line + ?Sized),
    samples: usize,
    points: impl ExactSizeIterator<Item = Vec3>,
    mut totals: [f64; 2],
    mode: DistancePass,
) -> Option<[f64; 2]> {
    distance_budget(target, samples)?;
    if !(samples..=samples + 1).contains(&points.len())
        || !totals.iter().all(|x| x.is_finite() && *x >= 0.)
    {
        return None;
    }
    for point in points {
        let best = target.nearest(point, 2e-5)?;
        let distance = (point - target.evaluate(best.parameter)?).norm();
        totals[0] += distance;
        totals[1] = totals[1].max(distance);
    }
    match mode {
        DistancePass::Accumulate => (),
        DistancePass::Symmetric => totals[0] /= (samples * 2) as f64,
        DistancePass::Directed => totals[0] /= samples as f64,
    }
    totals[0].is_finite().then_some(totals)
}

/// Local ChIrrNodeShape::UpdateLine wireframe buffer. Normals are +X,
/// UVs are zero, and lighting and culling are disabled. Its degenerate
/// triangles are display primitives and cannot be used for collision.
#[derive(Clone, Debug, PartialEq)]
pub struct DisplayLine {
    pub positions: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
    pub argb: u32,
    /// Sampled min and max after converting to display precision.
    pub bounds: [[f32; 3]; 2],
}

impl DisplayLine {
    fn sample(line: &(impl Line + ?Sized), count: usize, color: Color) -> Option<Self> {
        let (end, degree) = line.sampling();
        let argb = color.irrlicht_argb()?;
        if count == 0 || count == 2 || !samples_allowed(count, degree) {
            return None;
        }
        let mut positions = Vec::with_capacity(count);
        let mut indices = Vec::with_capacity(3 * (count - 1));
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for i in 0..count {
            // Chrono emits Evaluate(0) first, then a full inclusive sweep,
            // so vertices 0 and 1 coincide even on an open curve.
            let t = if i == 0 {
                0.
            } else {
                end * ((i - 1) as f64 / (count - 2) as f64)
            };
            let p = line.evaluate(t)?;
            let xyz = [p.x as f32, p.y as f32, p.z as f32];
            for (d, v) in xyz.into_iter().enumerate() {
                if !v.is_finite() {
                    return None;
                }
                lo[d] = lo[d].min(v);
                hi[d] = hi[d].max(v);
            }
            positions.push(xyz);
            if i > 0 {
                let j = i as u32;
                indices.extend([j - 1, j, j]);
            }
        }
        Some(Self {
            positions,
            indices,
            argb,
            bounds: [lo, hi],
        })
    }
}

/// The limit of the work to display a curve: 65,536 points and 2^24 products of the basis.
fn samples_allowed(count: usize, degree: usize) -> bool {
    count <= 65536 && count <= 16_777_216 / (degree + 1).pow(2)
}

/// Shared operations for ChLine-compatible curves.
pub trait Line {
    fn evaluate(&self, t: f64) -> Option<Vec3>;
    fn complexity(&self) -> usize;
    fn is_closed(&self) -> bool;

    /// The last parameter that a display samples (the duration of a path, or 1) and the largest degree.
    fn sampling(&self) -> (f64, usize) {
        (1., 1)
    }

    /// The points of `ShapeBuilder::CreateLineShape` and `CreatePathShape`: COUNT points at equal
    /// parameter steps from the start to the end. Accept 2..=65536 under the spline work limit.
    fn strip(&self, count: usize) -> Option<Vec<Vec3>> {
        let (end, degree) = self.sampling();
        if count < 2 || !samples_allowed(count, degree) {
            return None;
        }
        let step = end / (count - 1) as f64;
        (0..count).map(|i| self.evaluate(i as f64 * step)).collect()
    }

    /// Sample an Irrlicht line buffer using full path time or normalized
    /// curve coordinates. Chrono defaults to 200 points. Accept one point
    /// or 3..=65536 under the spline work limit. Two gives a zero divisor.
    fn irrlicht_line(&self, count: usize, color: Color) -> Option<DisplayLine> {
        DisplayLine::sample(self, count, color)
    }

    /// One-sided finite difference of ChLine::GetTangent. The result is
    /// unnormalized and uses the global curve parameter.
    fn finite_tangent(&self, t: f64) -> Option<Vec3> {
        let h = 1e-8;
        let (a, b) = if t > 0.5 { (t - h, t) } else { (t, t + h) };
        let v = (self.evaluate(b)? - self.evaluate(a)?) * (1. / h);
        v.is_finite().then_some(v)
    }

    /// Compute ChLine::CurveCurveDist and CurveCurveDistMax in one traversal.
    /// Both curves are sampled over `[0,1)`, even paths with nonunit duration.
    /// The mean divides by twice the requested count, including when rounding
    /// adds a sample. Each direction allows one million projection evaluations.
    fn curve_distance(&self, other: &dyn Line, samples: usize) -> Option<CurveDistance> {
        let targets = distance_samples(other, samples)?;
        let totals = distance_pass(
            self,
            samples,
            targets.into_iter(),
            [0.; 2],
            DistancePass::Accumulate,
        )?;
        let targets = distance_samples(self, samples)?;
        let [mean, maximum] = distance_pass(
            other,
            samples,
            targets.into_iter(),
            totals,
            DistancePass::Symmetric,
        )?;
        Some(CurveDistance { mean, maximum })
    }

    /// ChLine::CurveSegmentDist and CurveSegmentDistMax. Sample only
    /// `other` on `[0,1)` and project its points onto `self`. Chrono
    /// accepts any line as the sampled segment. Duration, rounding and
    /// evaluation limits follow [Self::curve_distance], dividing by N.
    fn segment_distance(&self, other: &dyn Line, samples: usize) -> Option<CurveDistance> {
        let points = distance_samples(other, samples)?;
        let [mean, maximum] = distance_pass(
            self,
            samples,
            points.into_iter(),
            [0.; 2],
            DistancePass::Directed,
        )?;
        Some(CurveDistance { mean, maximum })
    }

    /// Sum chords using ChLine::Length's sample count. Small accumulated
    /// errors at the final endpoint are clamped to the valid interval.
    fn sampled_length(&self, sampling: usize) -> Option<f64> {
        let spans = self
            .complexity()
            .checked_sub(usize::from(!self.is_closed()))?;
        let n = spans.checked_mul(sampling)?;
        if !(1..=1_000_000).contains(&n) {
            return None;
        }
        let mut prev = self.evaluate(0.)?;
        let mut length = 0.;
        let mut t: f64 = 0.;
        let step = 1. / spans as f64 / sampling as f64;
        for _ in 0..n {
            t += step;
            let next = self.evaluate(t.min(1.))?;
            length += (next - prev).norm();
            prev = next;
        }
        length.is_finite().then_some(length)
    }

    /// ChLine::FindNearestLinePoint samples four intervals per control,
    /// then bisects toward the nearer neighbor at most twelve times.
    fn nearest(&self, point: Vec3, tolerance: f64) -> Option<Projection> {
        if !point.is_finite() || !tolerance.is_finite() || tolerance < 0. {
            return None;
        }
        let n = self.complexity().checked_mul(4)?;
        if !(1..=1_000_000).contains(&n) {
            return None;
        }
        let candidate = |u: f64| {
            let t = if self.is_closed() {
                if u < 0. {
                    u + 1.
                } else if u > 1. {
                    u - 1.
                } else {
                    u
                }
            } else {
                u.clamp(0., 1.)
            };
            let p = self.evaluate(t)?;
            let distance = (p - point).norm();
            distance.is_finite().then_some((t, p, distance))
        };
        let mut current = candidate(0.)?;
        for i in 1..=n {
            let test = candidate(i as f64 / n as f64)?;
            if test.2 < current.2 {
                current = test;
            }
        }
        let mut step = 1. / n as f64;
        let mut left = candidate(current.0 - step)?;
        let mut right = candidate(current.0 + step)?;
        for i in 0..12 {
            step *= 0.5;
            let (near, delta) = if left.2 < right.2 {
                right = current;
                (left, -step)
            } else {
                left = current;
                (right, step)
            };
            let converged = (left.1 - right.1).norm() <= tolerance || current.2 <= tolerance;
            if converged || i == 11 {
                return Some(Projection {
                    parameter: if near.2 < current.2 {
                        near.0
                    } else {
                        current.0
                    },
                    converged,
                });
            }
            current = candidate(current.0 + delta)?;
        }
        None
    }
}

/// ChLineBSpline(): a linear segment from (-1,0,0) to (1,0,0).
impl Default for LineBSpline {
    fn default() -> Self {
        Self::new(1, vec![-Vec3::X, Vec3::X], None, false).expect("valid default spline")
    }
}

impl Line for LineBSpline {
    fn sampling(&self) -> (f64, usize) {
        (1., self.basis.degree())
    }
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        self.evaluate(t)
    }
    fn complexity(&self) -> usize {
        self.points.len()
    }
    fn is_closed(&self) -> bool {
        self.closed
    }
}
