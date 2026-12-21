// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Rational spline curves following ChLineNurbs and ChBasisToolsNurbs.

use crate::{bspline::Basis, math::Vec3, quadrature::GaussLegendre};

/// A 3D NURBS curve with positive weights. Public parameters run from 0 to 1.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs {
    basis: Basis,
    points: Vec<Vec3>,
    weights: Vec<f64>,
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
        })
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

    /// World position at a normalized parameter, including both endpoints.
    pub fn evaluate(&self, t: f64) -> Option<Vec3> {
        self.sample(self.knot(t)?, false)
    }

    /// As in ChLineNurbs::GetTangent, return dP/du with respect to the actual
    /// knot coordinate u. This is neither unit length nor scaled by domain width.
    pub fn tangent(&self, t: f64) -> Option<Vec3> {
        self.sample(self.knot(t)?, true)
    }

    fn sample(&self, u: f64, derivative: bool) -> Option<Vec3> {
        let (first, rows) = self.basis.evaluate(u, usize::from(derivative))?;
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
        let origin = if derivative { points[0] } else { Vec3::ZERO };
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
        let result = if derivative {
            // Quotient rule, translated to the first active point to avoid
            // injecting the absolute position into the derivative.
            let mut tangent = Vec3::ZERO;
            for ((&p, &w), &dn) in points.iter().zip(weights).zip(&rows[1]) {
                if dn != 0. {
                    tangent += ((p - origin) - delta) * (dn * (w / scale));
                }
            }
            tangent / sum
        } else {
            delta
        };
        result.is_finite().then_some(result)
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
                    rule.integrate(x, y, |u| self.sample(u, true).map_or(f64::NAN, Vec3::norm))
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
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        self.evaluate(t)
    }
    fn complexity(&self) -> usize {
        self.points.len()
    }
    fn is_closed(&self) -> bool {
        false
    }
}
