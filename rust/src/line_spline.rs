// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Three-dimensional ChLineBSpline curves and shared ChLine queries.
use crate::{bspline::Basis, math::Vec3};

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

/// Shared operations for ChLine-compatible curves.
pub trait Line {
    fn evaluate(&self, t: f64) -> Option<Vec3>;
    fn complexity(&self) -> usize;
    fn is_closed(&self) -> bool;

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

impl Line for LineBSpline {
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
