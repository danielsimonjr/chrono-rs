// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Tensor-product rational patches following Chrono's ChSurfaceNurbs.

use crate::{bspline::Basis, math::Vec3};

/// A rectangular grid of weighted control points, with V varying fastest.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsSurface {
    u: Basis,
    v: Basis,
    columns: usize,
    points: Vec<Vec3>,
    weights: Vec<f64>,
}

/// Partial derivatives with respect to the normalized surface parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceDerivatives {
    pub du: Vec3,
    pub dv: Vec3,
    pub duu: Vec3,
    pub duv: Vec3,
    pub dvv: Vec3,
}

impl NurbsSurface {
    /// Both degrees are in 1..=128. Control points and optional positive weights
    /// are flat U-major arrays. Omitted knots use open uniform spacing per axis.
    pub fn new(
        degrees: [usize; 2],
        size: [usize; 2],
        points: Vec<Vec3>,
        knots: [Option<Vec<f64>>; 2],
        weights: Option<Vec<f64>>,
    ) -> Option<Self> {
        let count = size[0].checked_mul(size[1])?;
        if count > 1_000_000
            || count != points.len()
            || degrees.contains(&0)
            || !points.iter().all(|p| p.is_finite())
        {
            return None;
        }
        let [ku, kv] = knots;
        let u = Basis::new(degrees[0], size[0], ku)?;
        let v = Basis::new(degrees[1], size[1], kv)?;
        let weights = weights.unwrap_or_else(|| vec![1.; count]);
        if weights.len() != count
            || !weights.iter().all(|w| w.is_finite() && *w > 0.)
            || [&u, &v]
                .iter()
                .any(|b| !(b.domain()[1] - b.domain()[0]).is_finite())
        {
            return None;
        }
        Some(Self {
            u,
            v,
            columns: size[1],
            points,
            weights,
        })
    }

    /// Position at U,V in `[0,1]`. At interior knots use the right-hand span.
    pub fn evaluate(&self, u: f64, v: f64) -> Option<Vec3> {
        Some(self.sample(u, v, 0)?[0])
    }

    /// First and second partials, including the mixed derivative.
    pub fn derivatives(&self, u: f64, v: f64) -> Option<SurfaceDerivatives> {
        let [_, du, dv, duu, duv, dvv] = self.sample(u, v, 2)?;
        Some(SurfaceDerivatives {
            du,
            dv,
            duu,
            duv,
            dvv,
        })
    }

    /// Unit normal along du cross dv, undefined when the patch is singular.
    pub fn normal(&self, u: f64, v: f64) -> Option<Vec3> {
        let [_, du, dv, ..] = self.sample(u, v, 1)?;
        let unit = |x: Vec3| {
            let scale = x.x.abs().max(x.y.abs()).max(x.z.abs());
            (scale > 0.).then(|| (x / scale).normalized())
        };
        let n = unit(du)?.cross(unit(dv)?);
        if n.norm() <= 32. * f64::EPSILON {
            return None;
        }
        unit(n)
    }

    // Compute the homogeneous numerator and denominator and differentiate
    // P * W = numerator. Translate derivative calculations to the local grid.
    fn sample(&self, u: f64, v: f64, order: usize) -> Option<[Vec3; 6]> {
        let (i, bu) = axis(&self.u, u, order)?;
        let (j, bv) = axis(&self.v, v, order)?;
        let first = i * self.columns + j;
        let index = |r: usize, c: usize| first + r * self.columns + c;
        let mut scale = 0_f64;
        for (r, &x) in bu[0].iter().enumerate() {
            for (c, &y) in bv[0].iter().enumerate() {
                if x != 0. && y != 0. {
                    scale = scale.max(self.weights[index(r, c)]);
                }
            }
        }
        let origin = if order == 0 {
            Vec3::ZERO
        } else {
            self.points[first]
        };
        let mut w = [0.; 6];
        let mut p = [Vec3::ZERO; 6];
        for (r, &x) in bu[0].iter().enumerate() {
            for (c, &y) in bv[0].iter().enumerate() {
                let k = index(r, c);
                let mut add = |slot: usize, basis: f64| {
                    if basis != 0. {
                        let a = basis * (self.weights[k] / scale);
                        w[slot] += a;
                        p[slot] += (self.points[k] - origin) * a;
                    }
                };
                add(0, x * y);
                if order >= 1 {
                    add(1, bu[1][r] * y);
                    add(2, x * bv[1][c]);
                }
                if order == 2 {
                    add(3, bu[2][r] * y);
                    add(4, bu[1][r] * bv[1][c]);
                    add(5, x * bv[2][c]);
                }
            }
        }
        if w[0] <= 0. || !w[0].is_finite() {
            return None;
        }
        let value = p[0] / w[0];
        let du = (p[1] - value * w[1]) / w[0];
        let dv = (p[2] - value * w[2]) / w[0];
        let mut result = [value + origin, du, dv, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO];
        if order == 2 {
            result[3] = (p[3] - value * w[3] - du * (2. * w[1])) / w[0];
            result[4] = (p[4] - value * w[4] - du * w[2] - dv * w[1]) / w[0];
            result[5] = (p[5] - value * w[5] - dv * (2. * w[2])) / w[0];
        }
        result.iter().all(|p| p.is_finite()).then_some(result)
    }
}

// Convert normalized input to a knot and apply the chain rule to each row.
fn axis(basis: &Basis, t: f64, order: usize) -> Option<(usize, Vec<Vec<f64>>)> {
    if !(0.0..=1.0).contains(&t) {
        return None;
    }
    let [a, b] = basis.domain();
    let width = b - a;
    let knot = if t == 1. {
        b
    } else {
        (a + t * width).clamp(a, b)
    };
    let (start, mut rows) = basis.evaluate(knot, order)?;
    for (k, row) in rows.iter_mut().enumerate().skip(1) {
        for x in row {
            *x *= width;
            if k == 2 {
                *x *= width;
            }
        }
    }
    Some((start, rows))
}
