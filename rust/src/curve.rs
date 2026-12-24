// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Piecewise cubic Bézier paths and coherent tracking, following
//! `ChBezierCurve` and `ChBezierCurveTracker` in `src/chrono/core/ChBezierCurve.cpp`.

use crate::math::Vec3;

mod projection;

#[derive(Debug, Clone)]
pub struct BezierCurve {
    knots: Vec<[Vec3; 3]>,
    closed: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct CurveSample {
    pub segment: usize,
    /// Local parameter in [0, 1]. Both derivatives use this parameter.
    pub t: f64,
    pub position: Vec3,
    pub derivative: Vec3,
    pub second_derivative: Vec3,
}

impl CurveSample {
    /// Unit tangent, undefined at stationary points.
    pub fn tangent(self) -> Option<Vec3> {
        let speed = self.derivative.norm();
        (speed > 0.0 && speed.is_finite()).then(|| self.derivative / speed)
    }

    pub fn curvature(self) -> Option<f64> {
        let tangent = self.tangent()?;
        Some(tangent.cross(self.second_derivative).norm() / self.derivative.norm_squared())
    }

    /// Unit tangent, normal and binormal. On straight sections choose a
    /// perpendicular frame using the vertical axis, or the x axis if vertical.
    pub fn frame(self) -> Option<[Vec3; 3]> {
        let t = self.tangent()?;
        let cross = self.derivative.cross(self.second_derivative);
        let n = if cross.norm() > 1e-6 {
            cross.normalized().cross(t)
        } else {
            let up = if t.z.abs() > 0.999999 {
                Vec3::X
            } else {
                Vec3::Z
            };
            up.cross(t).normalized()
        };
        Some([t, n, t.cross(n)])
    }
}

// Thomas algorithm for a symmetric tridiagonal matrix with unit off-diagonals.
fn solve(rhs: &mut [Vec3], end_diagonal: f64) {
    let n = rhs.len();
    let mut inverse = vec![1.0 / end_diagonal; n];
    rhs[0] *= inverse[0];
    for i in 1..n {
        let d = if i == n - 1 { end_diagonal } else { 4.0 };
        inverse[i] = 1.0 / (d - inverse[i - 1]);
        rhs[i] = (rhs[i] - rhs[i - 1]) * inverse[i];
    }
    for i in (0..n - 1).rev() {
        let correction = rhs[i + 1] * inverse[i];
        rhs[i] -= correction;
    }
}

impl BezierCurve {
    /// Natural cubic spline for an open path, periodic spline for a closed path.
    /// A closed list retains a final point within 1 mm of the first,
    /// otherwise an extra segment returns to the first point.
    pub fn new(mut points: Vec<Vec3>, closed: bool) -> Option<Self> {
        if points.len() < 2 || !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        let end = if closed && (points[0] - *points.last()?).norm_squared() <= 1e-6 {
            points.pop()?
        } else {
            points[0]
        };
        let n = points.len();
        if closed && n < 3 {
            return None;
        }
        // Solve for knot derivatives, equivalent to Chrono's outgoing
        // control points via out[i] = point[i] + tangent[i]/3.
        let mut tangent = vec![Vec3::ZERO; n];
        for i in 1..n - 1 {
            tangent[i] = (points[i + 1] - points[i - 1]) * 3.0;
        }
        if closed {
            // ChBezierCurve couples the end slopes even when the supplied
            // final position differs slightly from the initial one.
            tangent[0] = (points[1] - points[n - 1] + (end - points[0])) * 3.0;
            tangent[n - 1] = (end - points[n - 2]) * 3.0;
            // The periodic matrix is the tridiagonal system plus u u^T,
            // u = [1,0,...,0,1]. Sherman-Morrison preserves linear cost.
            let mut u = vec![Vec3::ZERO; n];
            u[0] = Vec3::X;
            u[n - 1] = Vec3::X;
            solve(&mut tangent, 3.0);
            solve(&mut u, 3.0);
            let correction = (tangent[0] + tangent[n - 1]) / (1.0 + u[0].x + u[n - 1].x);
            for (t, v) in tangent.iter_mut().zip(u) {
                *t -= correction * v.x;
            }
        } else {
            tangent[0] = (points[1] - points[0]) * 3.0;
            tangent[n - 1] = (points[n - 1] - points[n - 2]) * 3.0;
            solve(&mut tangent, 2.0);
        }
        let mut knots: Vec<_> = points
            .into_iter()
            .zip(tangent)
            .map(|(p, v)| [p, p - v / 3.0, p + v / 3.0])
            .collect();
        if closed {
            // Knot-only paths already have a closing endpoint. The explicit
            // control polygon constructor uses a different cutoff at 1 mm.
            knots.push([end, knots[0][1] + (end - knots[0][0]), end]);
        }
        // The unreferenced handles still participate in Write and ArchiveOut.
        knots[0][1] = knots[0][0];
        let last = knots.last_mut()?;
        last[2] = last[0];
        Self::from_knots(knots, closed)
    }

    /// Each row gives the knot, its incoming handle and outgoing handle.
    pub fn with_controls(mut knots: Vec<[Vec3; 3]>, closed: bool) -> Option<Self> {
        if knots.len() < 2 {
            return None;
        }
        if closed {
            let first = knots[0];
            // ChBezierCurve keeps the supplied final knot and handles
            // verbatim when the explicit control polygon is already closed.
            let last = knots.last()?;
            if (first[0] - last[0]).norm_squared() < 1e-6 {
                if (first[1] - last[1]).norm_squared() >= 1e-6
                    || (first[2] - last[2]).norm_squared() >= 1e-6
                {
                    return None;
                }
            } else {
                knots.push(first);
            }
        }
        Self::from_knots(knots, closed)
    }

    pub(crate) fn from_knots(knots: Vec<[Vec3; 3]>, closed: bool) -> Option<Self> {
        if knots.len() < 2 || !knots.iter().flatten().all(|p| p.is_finite()) {
            return None;
        }
        Some(Self { knots, closed })
    }

    /// Replace the entire control polygon, preserving the current closure flag.
    /// As with ChBezierCurve::setPoints, no closing knot is appended.
    pub fn set_points(&mut self, knots: Vec<[Vec3; 3]>) -> Option<()> {
        *self = Self::from_knots(knots, self.closed)?;
        Some(())
    }

    /// Each row contains one knot and its incoming and outgoing handles.
    pub fn knots(&self) -> &[[Vec3; 3]] {
        &self.knots
    }

    pub fn point(&self, index: usize) -> Option<Vec3> {
        Some(self.knots.get(index)?[0])
    }

    pub fn points(&self) -> impl ExactSizeIterator<Item = Vec3> + '_ {
        self.knots.iter().map(|k| k[0])
    }

    /// Write the nine-column ChBezierCurve path format with round-trip
    /// precision. The format omits the closure flag.
    pub fn to_text(&self) -> String {
        use std::fmt::Write;
        let mut text = format!("{}  9\n", self.knots.len());
        for [p, a, b] in &self.knots {
            writeln!(
                text,
                "{}  {}  {}     {}  {}  {}     {}  {}  {}",
                p.x, p.y, p.z, a.x, a.y, a.z, b.x, b.y, b.z
            )
            .unwrap();
        }
        text
    }

    /// Parse Chrono's 3-column knot or 9-column control polygon path format.
    pub fn parse(text: &str, closed: bool) -> Option<Self> {
        let mut lines = text.lines().filter(|line| !line.trim().is_empty());
        let mut header = lines.next()?.split_whitespace();
        let count = header.next()?.parse::<usize>().ok()?;
        let columns = header.next()?.parse::<usize>().ok()?;
        if !matches!(columns, 3 | 9) || header.next().is_some() {
            return None;
        }
        let mut knots = Vec::new();
        for line in lines {
            let mut words = line.split_whitespace();
            let mut point = || {
                Some(Vec3::new(
                    words.next()?.parse().ok()?,
                    words.next()?.parse().ok()?,
                    words.next()?.parse().ok()?,
                ))
            };
            let p = point()?;
            knots.push(if columns == 3 {
                [p; 3]
            } else {
                [p, point()?, point()?]
            });
            if words.next().is_some() {
                return None;
            }
        }
        if knots.len() != count {
            return None;
        }
        if columns == 3 {
            Self::new(knots.into_iter().map(|k| k[0]).collect(), closed)
        } else {
            Self::with_controls(knots, closed)
        }
    }

    pub fn segment_count(&self) -> usize {
        self.knots.len() - 1
    }
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    fn segment_points(&self, segment: usize) -> [Vec3; 4] {
        let a = self.knots[segment];
        let b = self.knots[segment + 1];
        [a[0], a[2], b[1], b[0]]
    }

    fn evaluate(&self, segment: usize, t: f64) -> CurveSample {
        let [a, b, c, d] = self.segment_points(segment);
        let u = 1.0 - t;
        let (ab, bc, cd) = (b - a, c - b, d - c);
        CurveSample {
            segment,
            t,
            // Match ChBezierCurve::Eval grouping before finite differencing.
            position: a * (u * (u * u))
                + b * (3.0 * t * (u * u))
                + c * (3.0 * (t * t) * u)
                + d * (t * (t * t)),
            derivative: (ab * (u * u) + bc * (2.0 * t * u) + cd * (t * t)) * 3.0,
            second_derivative: ((bc - ab) * u + (cd - bc) * t) * 6.0,
        }
    }

    /// Global parameter clamped to [0, 1]. Each segment has equal parameter span.
    pub fn sample(&self, t: f64) -> Option<CurveSample> {
        if !t.is_finite() {
            return None;
        }
        let s = t.clamp(0.0, 1.0) * self.segment_count() as f64;
        let i = (s as usize).min(self.segment_count() - 1);
        Some(self.evaluate(i, s - i as f64))
    }

    pub fn sample_segment(&self, i: usize, t: f64) -> Option<CurveSample> {
        (i < self.segment_count() && (0.0..=1.0).contains(&t)).then(|| self.evaluate(i, t))
    }

    // ChBezierCurve::CalcClosestPoint brackets a minimum using 20 divisions.
    // Bisect the analytic distance derivative and keep exact endpoints.
    fn project(&self, i: usize, query: Vec3) -> CurveSample {
        let distance = |s: CurveSample| (s.position - query).norm_squared();
        let mut best = self.evaluate(i, 0.0);
        for j in 1..=20 {
            let sample = self.evaluate(i, j as f64 / 20.0);
            if distance(sample) < distance(best) {
                best = sample;
            }
        }
        let mut low = (best.t - 0.05).max(0.0);
        let mut high = (best.t + 0.05).min(1.0);
        while high - low > 1e-11 {
            let t = 0.5 * (low + high);
            let s = self.evaluate(i, t);
            if (s.position - query).dot(s.derivative) < 0.0 {
                low = t;
            } else {
                high = t;
            }
        }
        let refined = self.evaluate(i, 0.5 * (low + high));
        if distance(refined) < distance(best) {
            refined
        } else {
            best
        }
    }

    /// Continue a local projection from a previous segment, or search the
    /// whole path when no prior projection is available.
    pub fn track_from(&self, segment: Option<usize>, query: Vec3) -> Option<CurveSample> {
        if segment.is_some_and(|i| i >= self.segment_count()) {
            return None;
        }
        PathTracker {
            curve: self,
            segment,
        }
        .track(query)
    }

    /// Search every segment for an approximate nearest point.
    pub fn closest_point(&self, query: Vec3) -> Option<CurveSample> {
        if !query.is_finite() {
            return None;
        }
        let distance = |s: &CurveSample| (s.position - query).norm_squared();
        (0..self.segment_count())
            .map(|i| self.project(i, query))
            .min_by(|a, b| distance(a).total_cmp(&distance(b)))
    }
}

/// Local projection for continuous motion. Call [Self::reset] after a jump.
pub struct PathTracker<'a> {
    curve: &'a BezierCurve,
    segment: Option<usize>,
}

impl<'a> PathTracker<'a> {
    pub fn new(curve: &'a BezierCurve) -> Self {
        Self {
            curve,
            segment: None,
        }
    }

    pub fn reset(&mut self, query: Vec3) -> Option<CurveSample> {
        let s = self.curve.closest_point(query)?;
        self.segment = Some(s.segment);
        Some(s)
    }

    /// Initialize with a full search, then check the current interval and
    /// its neighbor when the projection reaches an endpoint.
    pub fn track(&mut self, query: Vec3) -> Option<CurveSample> {
        if !query.is_finite() {
            return None;
        }
        let Some(i) = self.segment else {
            return self.reset(query);
        };
        let mut s = self.curve.project(i, query);
        let n = self.curve.segment_count();
        let neighbor = if s.t < 1e-5 && (i > 0 || self.curve.closed) {
            Some((i + n - 1) % n)
        } else if s.t > 1.0 - 1e-5 && (i + 1 < n || self.curve.closed) {
            Some((i + 1) % n)
        } else {
            None
        };
        if let Some(j) = neighbor {
            let other = self.curve.project(j, query);
            if (other.position - query).norm_squared() < (s.position - query).norm_squared() {
                s = other;
            }
        }
        self.segment = Some(s.segment);
        Some(s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: Vec3, b: Vec3) {
        assert!((a - b).norm() < 1e-9, "{a:?} vs {b:?}");
    }

    #[test]
    fn straight_path_and_vertical_frame() {
        let line = BezierCurve::new(vec![Vec3::ZERO, Vec3::Z * 3.0], false).unwrap();
        let s = line.closest_point(Vec3::new(-2., 1., 1.23)).unwrap();
        near(s.position, Vec3::Z * 1.23);
        let [t, n, b] = s.frame().unwrap();
        near(t, Vec3::Z);
        near(t.cross(n), b);
        assert!((n.norm() - 1.0).abs() < 1e-12);
        assert_eq!(s.curvature(), Some(0.0));
        assert_eq!(line.closest_point(-Vec3::Z).unwrap().t, 0.);
        assert_eq!(line.closest_point(Vec3::Z * 4.).unwrap().t, 1.);
    }

    #[test]
    fn natural_end_conditions_and_continuity() {
        let path =
            BezierCurve::new(vec![Vec3::ZERO, Vec3::X + Vec3::Y, Vec3::X * 2.], false).unwrap();
        near(path.sample(-1.).unwrap().second_derivative, Vec3::ZERO);
        near(path.sample(2.).unwrap().second_derivative, Vec3::ZERO);
        near(
            path.sample(0.25).unwrap().position,
            Vec3::new(0.5, 0.6875, 0.),
        );
        let left = path.sample_segment(0, 1.).unwrap();
        let right = path.sample(0.5).unwrap();
        near(left.position, right.position);
        near(left.derivative, right.derivative);
        near(left.second_derivative, right.second_derivative);
        assert!((left.curvature().unwrap() - 3.).abs() < 1e-12);
    }

    #[test]
    fn periodic_end_conditions_and_tracking_across_seam() {
        let curve =
            BezierCurve::new(vec![Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y, Vec3::X], true).unwrap();
        assert_eq!(curve.segment_count(), 4);
        let a = curve.sample(0.).unwrap();
        let b = curve.sample(1.).unwrap();
        near(a.position, b.position);
        near(a.derivative, b.derivative);
        near(a.second_derivative, b.second_derivative);
        near(a.derivative, Vec3::Y * 1.5);
        let mut tracker = PathTracker::new(&curve);
        for t in [0.98, 0.02, 0.99, 0.95] {
            let s = curve.sample(t).unwrap();
            let tracked = tracker.track(s.position).unwrap();
            assert_eq!(tracked.segment, s.segment);
            near(tracked.position, s.position);
        }
    }

    #[test]
    fn chrono_path_files() {
        let knots =
            BezierCurve::parse(include_str!("../../data/vehicle/paths/straight.txt"), false)
                .unwrap();
        near(
            knots.sample(0.5).unwrap().position,
            Vec3::new(0., -125., 0.02),
        );
        let curve =
            BezierCurve::parse(include_str!("../../data/vehicle/paths/curve.txt"), false).unwrap();
        assert_eq!(curve.segment_count(), 3);
        near(curve.sample(0.).unwrap().derivative, Vec3::X * 150.);
        near(
            curve.sample_segment(0, 1.).unwrap().derivative,
            Vec3::X * 75.,
        );
    }

    #[test]
    fn malformed_or_degenerate_input() {
        assert!(BezierCurve::parse("2 3\n0 0 0", false).is_none());
        assert!(BezierCurve::new(vec![Vec3::ZERO, Vec3::X], true).is_none());
        let point = BezierCurve::new(vec![Vec3::ZERO; 2], false).unwrap();
        assert!(point.sample(0.).unwrap().tangent().is_none());
        assert!(point.sample(f64::NAN).is_none());
        assert!(point.sample_segment(1, 0.).is_none());
    }
}
