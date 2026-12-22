// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Tensor-product rational patches following Chrono's ChSurfaceNurbs.

use crate::{bspline::Basis, math::Vec3, nurbs::Nurbs};

mod archive;
mod display;
pub use display::DisplaySurface;
mod trim;
pub use trim::{AdaptiveSurface, SurfaceMesh};

/// Parameter axis of a tensor-product spline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    U,
    V,
}

/// A rectangular grid of weighted control points, with V varying fastest.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsSurface {
    u: Basis,
    v: Basis,
    columns: usize,
    points: Vec<Vec3>,
    weights: Vec<f64>,
    wireframe: bool,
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

impl Default for NurbsSurface {
    /// Chrono's bilinear square centered on the origin, side length 2.
    fn default() -> Self {
        let points = vec![
            Vec3::new(-1., -1., 0.),
            Vec3::new(-1., 1., 0.),
            Vec3::new(1., -1., 0.),
            Vec3::new(1., 1., 0.),
        ];
        Self::new([1, 1], [2, 2], points, [None, None], None).unwrap()
    }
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
            wireframe: false,
        })
    }

    /// The geometry archive flag is independent of the wireframe switch
    /// on the visual shape passed to [Self::irrlicht_surface].
    pub fn is_wireframe(&self) -> bool {
        self.wireframe
    }

    pub fn set_wireframe(&mut self, wireframe: bool) {
        self.wireframe = wireframe;
    }

    /// Convert a normalized coordinate to the selected knot domain.
    /// As in Chrono, the affine map also accepts finite extrapolation.
    pub fn to_knot(&self, axis: Axis, parameter: f64) -> Option<f64> {
        self.basis(axis).curve_parameter(parameter, false)
    }

    /// Inverse of [Self::to_knot]. Surface evaluation itself requires
    /// normalized input in the unit interval.
    pub fn from_knot(&self, axis: Axis, knot: f64) -> Option<f64> {
        let [a, b] = self.basis(axis).domain();
        let t = (knot - a) / (b - a);
        t.is_finite().then_some(t)
    }

    /// Grid dimensions in U,V order.
    pub fn size(&self) -> [usize; 2] {
        [self.points.len() / self.columns, self.columns]
    }

    /// Basis and knot coordinates for one parameter direction.
    pub fn basis(&self, axis: Axis) -> &Basis {
        match axis {
            Axis::U => &self.u,
            Axis::V => &self.v,
        }
    }

    /// Control points with V varying fastest.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// Unscaled weights with V varying fastest.
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// Elevate a clamped direction by one degree. The work budget of
    /// [Nurbs::elevate_degree] applies across the whole control net.
    pub fn elevate_degree(&self, axis: Axis) -> Option<Self> {
        self.edit(axis, |curve, lanes| curve.elevate_for_grid(lanes))
    }

    /// Remove an exact interior knot in original knot coordinates, only
    /// when all affected control polygons pass [Nurbs::remove_knot].
    pub fn remove_knot(&self, axis: Axis, knot: f64) -> Option<Self> {
        self.edit(axis, |curve, _| curve.remove_knot(knot))
    }

    // Edit entire rows or columns of the control net, never sampled
    // isoparametric curves. All lanes must produce the same new knot vector.
    fn edit(&self, axis: Axis, op: impl Fn(&Nurbs, usize) -> Option<Nurbs>) -> Option<Self> {
        let [nu, nv] = self.size();
        let (n, lanes) = match axis {
            Axis::U => (nu, nv),
            Axis::V => (nv, nu),
        };
        let index = |lane: usize, i: usize, len: usize| match axis {
            Axis::U => i * lanes + lane,
            Axis::V => lane * len + i,
        };
        let basis = self.basis(axis);
        let transform = |lane| {
            let source = (0..n).map(|i| index(lane, i, n));
            let curve = Nurbs::new(
                basis.degree(),
                source.clone().map(|i| self.points[i]).collect(),
                Some(basis.knots().to_vec()),
                Some(source.map(|i| self.weights[i]).collect()),
            )?;
            op(&curve, lanes)
        };
        let first = transform(0)?;
        let width = first.points().len();
        let count = width.checked_mul(lanes)?;
        if count > 1_000_000 {
            return None;
        }
        let mut points = vec![Vec3::ZERO; count];
        let mut weights = vec![0.; count];
        let changed = first.basis().clone();
        for (lane, curve) in std::iter::once(Some(first))
            .chain((1..lanes).map(transform))
            .enumerate()
        {
            let curve = curve?;
            if curve.basis() != &changed {
                return None;
            }
            for i in 0..width {
                let k = index(lane, i, width);
                points[k] = curve.points()[i];
                weights[k] = curve.weights()[i];
            }
        }
        let (u, v, columns) = match axis {
            Axis::U => (changed, self.v.clone(), nv),
            Axis::V => (self.u.clone(), changed, width),
        };
        Some(Self {
            u,
            v,
            columns,
            points,
            weights,
            wireframe: self.wireframe,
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
        Self::unit_normal(du, dv)
    }

    fn unit_normal(du: Vec3, dv: Vec3) -> Option<Vec3> {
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
