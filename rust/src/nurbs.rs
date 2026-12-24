// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Rational spline curves following ChLineNurbs and ChBasisToolsNurbs.

use crate::{bspline::Basis, line_spline::Line, math::Vec3, quadrature::GaussLegendre};

mod elevate;
mod split;

/// A bounded ChLine projection, including the estimated point even if the
/// iteration limit was reached before the requested tolerance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    pub parameter: f64,
    pub converged: bool,
    pub point: Vec3,
    pub distance: f64,
    /// Unsigned inverse radius at the estimated parameter, if defined.
    pub curvature: Option<f64>,
}

/// A 3D NURBS curve with positive weights. Public parameters run from 0 to 1.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs {
    basis: Basis,
    points: Vec<Vec3>,
    weights: Vec<f64>,
    closed: bool,
}

impl Nurbs {
    /// The degree is Chrono's order (1 is linear). Omitted knots use open
    /// uniform spacing and omitted weights use 1 at every control point.
    pub fn new(
        degree: usize,
        points: Vec<Vec3>,
        knots: Option<Vec<f64>>,
        weights: Option<Vec<f64>>,
    ) -> Option<Self> {
        if degree == 0 || !points.iter().all(|p| p.is_finite()) {
            return None;
        }
        let basis = Basis::new(degree, points.len(), knots)?;
        let [start, end] = basis.domain();
        let weights = weights.unwrap_or_else(|| vec![1.; points.len()]);
        if !(end - start).is_finite()
            || weights.len() != points.len()
            || !weights.iter().all(|&w| w.is_finite() && w > 0.)
        {
            return None;
        }
        Some(Self {
            basis,
            points,
            weights,
            closed: false,
        })
    }

    /// ChLineNurbs::SetClosed, inherited from ChLine: the controls and knots
    /// stay as they are. Only the projection wrap and the sampled length use
    /// the flag.
    pub fn set_closed(&mut self, closed: bool) {
        self.closed = closed;
    }

    fn knot(&self, t: f64) -> Option<f64> {
        let [start, end] = self.basis.domain();
        (0.0..=1.0).contains(&t).then(|| {
            if t == 1. {
                end
            } else {
                (start + t * (end - start)).clamp(start, end)
            }
        })
    }

    /// Chrono's order: 1 is linear.
    pub fn degree(&self) -> usize {
        self.basis.degree()
    }

    /// Knot vector in knot coordinates.
    pub fn knots(&self) -> &[f64] {
        self.basis.knots()
    }

    /// Knot coordinates of the normalized parameters 0 and 1.
    pub fn domain(&self) -> [f64; 2] {
        self.basis.domain()
    }

    /// World position at a normalized parameter, including both endpoints.
    pub fn evaluate(&self, t: f64) -> Option<Vec3> {
        Some(self.sample(self.knot(t)?, 0)?[0])
    }

    /// As in ChLineNurbs::GetTangent, return dP/du with respect to the actual
    /// knot coordinate u. This is neither unit length nor scaled by domain width.
    pub fn tangent(&self, t: f64) -> Option<Vec3> {
        Some(self.sample(self.knot(t)?, 1)?[1])
    }

    /// Second derivative in knot coordinates. Like GetTangent, this uses the
    /// right span at an interior knot and the left span at the final endpoint.
    pub fn second_derivative(&self, t: f64) -> Option<Vec3> {
        Some(self.sample(self.knot(t)?, 2)?[2])
    }

    /// Unsigned 3D curvature. At a join this is the one-sided span value.
    /// Returns None for stationary points or unrepresentable derivatives.
    pub fn curvature(&self, t: f64) -> Option<f64> {
        let [_, tangent, second] = self.sample(self.knot(t)?, 2)?;
        let speed = tangent.norm();
        if speed == 0. || !speed.is_finite() {
            return None;
        }
        if self.basis.degree() == 1 {
            return Some(0.);
        }
        // Scale before taking the cross product to avoid cubing the speed.
        let k = (tangent / speed).cross(second / speed).norm() / speed;
        k.is_finite().then_some(k)
    }

    /// Project with the same bounded search as ChLine::FindNearestLinePoint.
    /// This is an estimate, not a guarantee of a global minimum.
    pub fn project(&self, target: Vec3, tolerance: f64) -> Option<Projection> {
        let best = self.nearest(target, tolerance)?;
        let point = self.evaluate(best.parameter)?;
        let distance = (point - target).norm();
        distance.is_finite().then(|| Projection {
            parameter: best.parameter,
            converged: best.converged,
            point,
            distance,
            curvature: self.curvature(best.parameter),
        })
    }

    // Rational derivatives through order two. Compute only the requested
    // rows so a large higher derivative cannot invalidate a lower one.
    fn sample(&self, u: f64, order: usize) -> Option<[Vec3; 3]> {
        let (first, rows) = self.basis.evaluate(u, order)?;
        let end = first + rows[0].len();
        let points = &self.points[first..end];
        let weights = &self.weights[first..end];
        // Common scaling cancels in the quotient. Normalize locally so that
        // very large or small common weights do not overflow or underflow.
        let scale = weights
            .iter()
            .zip(&rows[0])
            .filter(|(_, n)| **n != 0.)
            .map(|(&w, _)| w)
            .fold(0., f64::max);
        let mut sum = 0.;
        let mut numerator = Vec3::ZERO;
        let origin = if order == 0 {
            Vec3::ZERO
        } else {
            // Anchor at an active control, including the final endpoint.
            points[rows[0].iter().position(|&n| n != 0.)?]
        };
        for ((&p, &w), &n) in points.iter().zip(weights).zip(&rows[0]) {
            if n == 0. {
                continue;
            }
            let factor = n * (w / scale);
            sum += factor;
            numerator += (p - origin) * factor;
        }
        if sum <= 0. || !sum.is_finite() {
            return None;
        }
        let delta = numerator / sum;
        let mut result = [origin + delta, Vec3::ZERO, Vec3::ZERO];
        if order > 0 {
            // Differentiate W P = sum_i N_i w_i p_i. Subtract the translated
            // curve point inside each sum to suppress translation error.
            let mut d_weight = 0.;
            for ((&p, &w), &dn) in points.iter().zip(weights).zip(&rows[1]) {
                if dn != 0. {
                    let factor = dn * (w / scale);
                    result[1] += ((p - origin) - delta) * factor;
                    d_weight += factor;
                }
            }
            result[1] /= sum;
            if order == 2 {
                let mut second = Vec3::ZERO;
                for ((&p, &w), &ddn) in points.iter().zip(weights).zip(&rows[2]) {
                    if ddn != 0. {
                        second += ((p - origin) - delta) * (ddn * (w / scale));
                    }
                }
                result[2] = (second - result[1] * (2. * d_weight)) / sum;
            }
        }
        result[order].is_finite().then_some(result)
    }

    /// Arc length summed over nonempty knot spans (jumps are excluded).
    /// Linear spans are exact. Other spans use adaptive 16-point Gaussian
    /// quadrature. Failure to converge within the work budget returns None.
    pub fn arc_length(&self) -> Option<f64> {
        let degree = self.basis.degree();
        let knots = self.basis.knots();
        let rule = GaussLegendre::new(16)?;
        let mut panels = (1_usize << 26) / (16 * (degree + 1).pow(2));
        let mut total = 0.;
        for i in degree..self.points.len() {
            let (a, b) = (knots[i], knots[i + 1]);
            if a == b {
                continue;
            }
            total += if degree == 1 {
                (self.points[i] - self.points[i - 1]).norm()
            } else {
                let panel = |x, y| {
                    rule.integrate(x, y, |u| {
                        self.sample(u, 1).map_or(f64::NAN, |v| v[1].norm())
                    })
                };
                panels = panels.checked_sub(1)?;
                let first = panel(a, b)?;
                refine(&panel, a, b, first, &mut panels, 32)?
            };
        }
        total.is_finite().then_some(total)
    }
}

fn refine(
    panel: &impl Fn(f64, f64) -> Option<f64>,
    a: f64,
    b: f64,
    coarse: f64,
    remaining: &mut usize,
    depth: usize,
) -> Option<f64> {
    let mid = a.midpoint(b);
    if depth == 0 || mid <= a || mid >= b {
        return None;
    }
    *remaining = remaining.checked_sub(2)?;
    let left = panel(a, mid)?;
    let right = panel(mid, b)?;
    let fine = left + right;
    if (coarse - fine).abs() <= 1e-12 * fine {
        return Some(fine);
    }
    Some(
        refine(panel, a, mid, left, remaining, depth - 1)?
            + refine(panel, mid, b, right, remaining, depth - 1)?,
    )
}

impl crate::line_spline::Line for Nurbs {
    fn irrlicht_line(
        &self,
        count: usize,
        color: crate::color::Color,
    ) -> Option<crate::line_spline::DisplayLine> {
        use crate::line_spline::DisplayLine;
        DisplayLine::sample(self, count, color, 1., self.basis.degree())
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

/// ChLineNurbs(): a linear segment from (-1,0,0) to (1,0,0) with unit weights.
impl Default for Nurbs {
    fn default() -> Self {
        Self::new(1, vec![-Vec3::X, Vec3::X], None, None).expect("valid default NURBS")
    }
}
