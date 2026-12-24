// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChBezierCurve's local distance search and ChBezierCurveTracker.
use super::{BezierCurve, CurveSample, Vec3};

const TOL: f64 = 1e-5;

impl BezierCurve {
    /// Choose the initial segment as in ChBezierCurveTracker::Reset.
    pub fn seed_segment(&self, p: Vec3) -> Option<usize> {
        let n = self.segment_count();
        let knot = |i: usize| self.knots[i][0];
        let mut best = f64::INFINITY;
        let mut segment = 0;
        for i in 0..=n {
            let d = (knot(i) - p).norm_squared();
            if !d.is_finite() {
                return None;
            }
            if d < best {
                best = d;
                segment = i;
            }
        }
        if segment == n || (segment > 0 && (knot(segment) - p).dot(knot(segment - 1) - p) < 0.) {
            segment -= 1;
        }
        Some(segment)
    }

    /// Chrono brackets with 20 samples, then compares distances on both
    /// sides of each midpoint. Its final parameter and endpoint handling
    /// differ from the analytic refinement in BezierCurve::track_from.
    pub fn project_segment(&self, i: usize, p: Vec3) -> Option<CurveSample> {
        if i >= self.segment_count() || !p.is_finite() {
            return None;
        }
        let [a, b, c, d] = self.segment_points(i);
        let eval = |t: f64| {
            let u = 1. - t;
            let (u2, t2) = (u * u, t * t);
            a * (u * u2) + b * (3. * t * u2) + c * (3. * t2 * u) + d * (t * t2)
        };
        let dist = |t: f64| {
            let r = (eval(t) - p).norm_squared();
            r.is_finite().then_some(r)
        };
        let mut best = f64::INFINITY;
        let mut j = 0;
        for k in 0..=20 {
            let r = dist(f64::from(k) * 0.05)?;
            if r < best {
                best = r;
                j = k;
            }
        }
        let mut lo = (f64::from(j - 1) * 0.05).max(0.);
        let mut hi = (f64::from(j + 1) * 0.05).min(1.);
        let mut t = 0.;
        while hi - lo > TOL {
            t = (lo + hi) * 0.5;
            if dist(t - TOL)? < dist(t + TOL)? {
                hi = t;
            } else {
                lo = t;
            }
        }
        // Keep the source Bernstein evaluation order here. When a natural
        // spline approaches its end, cancellation in the second derivative
        // influences the direction of the normalized binormal.
        let u = 1. - t;
        let (u2, t2) = (u * u, t * t);
        let sample = CurveSample {
            segment: i,
            t,
            position: eval(t),
            derivative: a * (-3. * u2)
                + b * (3. * u2 - 6. * t * u)
                + c * (6. * t * u - 3. * t2)
                + d * (3. * t2),
            second_derivative: a * (6. * u)
                + b * (-12. * u + 6. * t)
                + c * (6. * u - 12. * t)
                + d * (6. * t),
        };
        (sample.position.is_finite()
            && sample.derivative.is_finite()
            && sample.second_derivative.is_finite())
        .then_some(sample)
    }

    /// Project onto the current interval, considering at most one neighbor.
    /// Returns the updated segment in the sample, with flag -1 or +1 at
    /// the open start or end and 0 otherwise. Closed ends wrap safely.
    pub fn track_segment(&self, i: usize, p: Vec3) -> Option<(CurveSample, i8)> {
        let current = self.project_segment(i, p)?;
        let n = self.segment_count();
        let adjacent = if current.t < TOL {
            if i == 0 && !self.closed {
                return Some((current, -1));
            }
            (i + n - 1) % n
        } else if current.t > 1.0 - TOL {
            if i + 1 == n && !self.closed {
                return Some((current, 1));
            }
            (i + 1) % n
        } else {
            return Some((current, 0));
        };
        let other = self.project_segment(adjacent, p)?;
        let best = if (other.position - p).norm_squared() < (current.position - p).norm_squared() {
            other
        } else {
            current
        };
        Some((best, 0))
    }
}

impl CurveSample {
    /// The T, N, B columns used by ChBezierCurveTracker. Chrono uses
    /// Z cross tangent without normalization on its straight branch.
    /// Use [Self::frame] when an orthonormal basis is required.
    pub fn tracker_axes(self) -> Option<[Vec3; 3]> {
        let t = self.tangent()?;
        let cross = self.derivative.cross(self.second_derivative);
        if !cross.is_finite() {
            return None;
        }
        if cross.norm() > 1e-6 {
            let b = cross.normalized();
            Some([t, b.cross(t), b])
        } else {
            let n = Vec3::Z.cross(t);
            Some([t, n, t.cross(n)])
        }
    }
}
