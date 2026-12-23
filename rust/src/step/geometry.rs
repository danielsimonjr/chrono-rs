//! Edge curves and face surfaces of an ADVANCED_BREP, as OpenCASCADE's
//! StepToGeom builds Geom_Curve and Geom_Surface objects. Parameters are
//! only used for integration and inversion, so each surface uses the
//! convenient form below rather than the OCCT parameterization:
//! revolved surfaces take the periodic angle as U and the meridian
//! parameter as V; B-spline parameters are normalized to the unit square.
use super::{Document, Value, Vec3};
use crate::math::Frame;
use crate::nurbs::Nurbs;
use crate::nurbs_surface::{Axis, NurbsSurface};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Largest knot vector or control net side accepted from a file.
const MAX_CONTROLS: usize = 4096;

#[derive(Clone, Debug)]
pub(super) enum Curve {
    /// Straight segment between the two edge vertices.
    Line(Vec3, Vec3),
    /// Circle (a = b) or ellipse with semi-axes along the frame X and Y.
    Conic(Frame, f64, f64),
    Spline(Nurbs, [f64; 2]),
}

impl Curve {
    /// Position and derivative at a curve parameter.
    pub fn eval(&self, t: f64) -> Option<[Vec3; 2]> {
        Some(match self {
            Self::Line(a, b) => [*a + (*b - *a) * t, *b - *a],
            Self::Conic(f, a, b) => {
                let (s, c) = t.sin_cos();
                let [x, y] = [Vec3::X, Vec3::Y].map(|v| f.rotation.rotate(v));
                [
                    f.position + x * (a * c) + y * (b * s),
                    x * (-a * s) + y * (b * c),
                ]
            }
            Self::Spline(n, [a, b]) => {
                let t = t.clamp(0., 1.);
                [n.evaluate(t)?, n.tangent(t)? * (b - a)]
            }
        })
    }
    /// Natural break points strictly inside (t0, t1), in either order.
    pub fn breaks(&self, t0: f64, t1: f64) -> Vec<f64> {
        let (lo, hi) = (t0.min(t1), t0.max(t1));
        let mut out: Vec<f64> = match self {
            Self::Line(..) => vec![],
            Self::Conic(..) => {
                let n = ((hi - lo) / (PI / 4.)).ceil().clamp(1., 64.) as usize;
                (1..n)
                    .map(|i| lo + (hi - lo) * i as f64 / n as f64)
                    .collect()
            }
            Self::Spline(n, [a, b]) => {
                let mut k: Vec<f64> = n.knots().iter().map(|k| (k - a) / (b - a)).collect();
                k.dedup();
                k.into_iter().filter(|&k| k > lo && k < hi).collect()
            }
        };
        if t1 < t0 {
            out.reverse();
        }
        out
    }
    /// Parameter of a vertex and its distance from the curve.
    pub fn parameter(&self, p: Vec3) -> Option<(f64, f64)> {
        match self {
            Self::Line(a, b) => {
                let d = *b - *a;
                let t = (p - *a).dot(d) / d.norm_squared();
                Some((t, (*a + d * t - p).norm()))
            }
            Self::Conic(f, a, b) => {
                let q = f.inverse_transform_point(p);
                let t = (q.y / b).atan2(q.x / a);
                Some((t, (self.eval(t)?[0] - p).norm()))
            }
            Self::Spline(n, _) => {
                let r = n.project(p, 1e-14)?;
                Some((r.parameter, r.distance))
            }
        }
    }
    fn is_periodic(&self) -> bool {
        matches!(self, Self::Conic(..))
    }
}

/// A surface at a fixed U (see [Surface::column]).
pub(super) enum Column<'a> {
    Surface(&'a Surface, f64),
    /// V basis, index of the first V control point kept, then per V
    /// control point the homogeneous position and weight and their U
    /// derivatives.
    Spline(&'a crate::bspline::Basis, usize, Vec<([Vec3; 2], [f64; 2])>),
}

impl Column<'_> {
    /// Position and the two partial derivatives, as [Surface::eval].
    pub fn eval(&self, v: f64) -> Option<[Vec3; 3]> {
        let (basis, offset, curve) = match self {
            Self::Surface(s, u) => return s.eval(*u, v),
            Self::Spline(basis, offset, curve) => (basis, offset, curve),
        };
        let [a, b] = basis.domain();
        let v = v.clamp(0., 1.);
        let knot = if v == 1. { b } else { a + v * (b - a) };
        let (first, rows) = basis.evaluate(knot, 1)?;
        let (mut p, mut w) = ([Vec3::ZERO; 3], [0.; 3]);
        for (c, (n, dn)) in rows[0].iter().zip(&rows[1]).enumerate() {
            let ([h, hu], [x, xu]) = curve.get((first + c).checked_sub(*offset)?)?;
            let dn = dn * (b - a);
            p[0] += *h * *n;
            p[1] += *hu * *n;
            p[2] += *h * dn;
            w[0] += x * n;
            w[1] += xu * n;
            w[2] += x * dn;
        }
        if w[0] <= 0. || !w[0].is_finite() {
            return None;
        }
        let s = p[0] / w[0];
        let out = [s, (p[1] - s * w[1]) / w[0], (p[2] - s * w[2]) / w[0]];
        out.iter().all(|x| x.is_finite()).then_some(out)
    }
}

#[derive(Clone, Debug)]
pub(super) enum Surface {
    Plane(Frame),
    /// Radius at v = 0 and the tangent of the half angle: ρ = r + v tan(α).
    Cone(Frame, f64, f64),
    Sphere(Frame, f64),
    Torus(Frame, f64, f64),
    /// Swept curve and translation vector per unit of V.
    Extrusion(Curve, Vec3),
    /// Meridian curve, axis origin and unit direction.
    Revolution(Curve, Vec3, Vec3),
    Spline(NurbsSurface),
}

fn cylindrical(f: &Frame, u: f64, rho: f64, drho: f64, z: f64, dz: f64) -> [Vec3; 3] {
    let [x, y, n] = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| f.rotation.rotate(v));
    let (s, c) = u.sin_cos();
    let radial = x * c + y * s;
    [
        f.position + radial * rho + n * z,
        (y * c - x * s) * rho,
        radial * drho + n * dz,
    ]
}

impl Surface {
    /// Position and the two partial derivatives.
    pub fn eval(&self, u: f64, v: f64) -> Option<[Vec3; 3]> {
        Some(match self {
            Self::Plane(f) => {
                let [x, y] = [Vec3::X, Vec3::Y].map(|a| f.rotation.rotate(a));
                [f.position + x * u + y * v, x, y]
            }
            Self::Cone(f, r, k) => cylindrical(f, u, r + v * k, *k, v, 1.),
            Self::Sphere(f, r) => {
                let (s, c) = v.sin_cos();
                cylindrical(f, u, r * c, -r * s, r * s, r * c)
            }
            Self::Torus(f, big, r) => {
                let (s, c) = v.sin_cos();
                cylindrical(f, u, big + r * c, -r * s, r * s, r * c)
            }
            Self::Extrusion(c, d) => {
                let [p, t] = c.eval(u)?;
                [p + *d * v, t, *d]
            }
            Self::Revolution(c, o, n) => {
                let [p, t] = c.eval(v)?;
                let (s, co) = u.sin_cos();
                let rot = |w: Vec3| {
                    let along = *n * w.dot(*n);
                    along + (w - along) * co + n.cross(w) * s
                };
                let w = rot(p - *o);
                [*o + w, n.cross(w), rot(t)]
            }
            Self::Spline(_) => {
                let (u, v) = (u.clamp(0., 1.), v.clamp(0., 1.));
                return self.column(u, [v, v])?.eval(v);
            }
        })
    }
    /// Position only: a spline skips its derivatives.
    pub fn point(&self, u: f64, v: f64) -> Option<Vec3> {
        match self {
            Self::Spline(s) => s.evaluate(u.clamp(0., 1.), v.clamp(0., 1.)),
            _ => Some(self.eval(u, v)?[0]),
        }
    }
    /// The surface along V at a fixed U, for repeated evaluation at that
    /// U and at V between the two given values.
    pub fn column(&self, u: f64, v: [f64; 2]) -> Option<Column<'_>> {
        let Self::Spline(s) = self else {
            return Some(Column::Surface(self, u));
        };
        // Control columns of the V spans from v[0] to v[1].
        let along = s.basis(crate::nurbs_surface::Axis::V);
        let span = |v: f64| {
            let [a, b] = along.domain();
            let v = v.clamp(0., 1.);
            let knot = if v == 1. { b } else { a + v * (b - a) };
            Some(along.evaluate(knot, 0)?.0)
        };
        let (lo, hi) = (span(v[0].min(v[1]))?, span(v[0].max(v[1]))?);
        let range = lo..hi + along.degree() + 1;
        // Homogeneous control points of the V curve and of its U derivative:
        // the U basis row of the tensor product, evaluated once.
        let basis = s.basis(crate::nurbs_surface::Axis::U);
        let [a, b] = basis.domain();
        let knot = if u >= 1. { b } else { a + u.max(0.) * (b - a) };
        let (first, rows) = basis.evaluate(knot, 1)?;
        let [_, columns] = s.size();
        let (points, weights) = (s.points(), s.weights());
        let mut scale = 0f64;
        for r in 0..rows[0].len() {
            for w in weights.get((first + r) * columns..)?.get(range.clone())? {
                scale = scale.max(*w);
            }
        }
        let mut curve = vec![([Vec3::ZERO; 2], [0.; 2]); range.len()];
        for (r, (n, dn)) in rows[0].iter().zip(&rows[1]).enumerate() {
            let k = (first + r) * columns + range.start;
            for (c, (p, w)) in curve.iter_mut().enumerate() {
                let x = weights[k + c] / scale;
                let point = points[k + c] * x;
                p[0] += point * *n;
                p[1] += point * (dn * (b - a));
                w[0] += x * n;
                w[1] += x * dn * (b - a);
            }
        }
        Some(Column::Spline(along, range.start, curve))
    }
    /// Period of U, or of V for a torus.
    pub fn periods(&self) -> [Option<f64>; 2] {
        match self {
            Self::Plane(_) | Self::Spline(_) => [None, None],
            Self::Extrusion(c, _) => [c.is_periodic().then_some(TAU), None],
            Self::Torus(..) => [Some(TAU), Some(TAU)],
            _ => [Some(TAU), None],
        }
    }
    /// V of a degenerate boundary on the +V (`true`) or -V side.
    pub fn pole(&self, upper: bool) -> Option<f64> {
        match self {
            Self::Sphere(..) => Some(if upper { FRAC_PI_2 } else { -FRAC_PI_2 }),
            Self::Cone(_, r, k) => {
                let apex = -r / k;
                (upper == (apex > 0.)).then_some(apex)
            }
            _ => None,
        }
    }
    /// Break points of V strictly between two values, in either order.
    pub fn v_breaks(&self, v0: f64, v1: f64) -> Vec<f64> {
        let (lo, hi) = (v0.min(v1), v0.max(v1));
        let mut out: Vec<f64> = match self {
            Self::Spline(s) => {
                let b = s.basis(crate::nurbs_surface::Axis::V);
                let [a, z] = b.domain();
                let mut k: Vec<f64> = b.knots().iter().map(|k| (k - a) / (z - a)).collect();
                k.dedup();
                k.into_iter().filter(|&k| k > lo && k < hi).collect()
            }
            Self::Revolution(c, ..) => c.breaks(lo, hi),
            Self::Sphere(..) | Self::Torus(..) => {
                let n = ((hi - lo) / (PI / 8.)).ceil().clamp(1., 64.) as usize;
                (1..n)
                    .map(|i| lo + (hi - lo) * i as f64 / n as f64)
                    .collect()
            }
            _ => vec![],
        };
        if v1 < v0 {
            out.reverse();
        }
        out
    }
    /// Polynomial in V of low degree: few inner nodes are exact.
    pub fn is_ruled(&self) -> bool {
        matches!(self, Self::Plane(_) | Self::Cone(..) | Self::Extrusion(..))
    }

    /// Work units of one evaluation: a spline evaluation costs about its
    /// (du + 1)(dv + 1) basis products, a bicubic patch one unit.
    pub fn cost(&self) -> usize {
        match self {
            Self::Spline(s) => {
                let [u, v] = [Axis::U, Axis::V].map(|a| s.basis(a).degree() + 1);
                (u * v).div_ceil(16)
            }
            _ => 1,
        }
    }

    /// Gauss nodes per V span. On a ruled surface and on a polynomial
    /// spline of V degree d (all weights equal) the second-moment
    /// integrand is a polynomial of degree 4 or 5d - 1 in V, so 4 or
    /// ceil(5d / 2) nodes are exact; other surfaces use 16.
    pub fn inner_nodes(&self) -> usize {
        match self {
            _ if self.is_ruled() => 4,
            Self::Spline(s) if s.weights().windows(2).all(|w| w[0] == w[1]) => {
                let d = s.basis(crate::nurbs_surface::Axis::V).degree();
                (5 * d).div_ceil(2).min(16)
            }
            _ => 16,
        }
    }

    /// Closest parameters to p, near `hint` when given. Periodic values
    /// are returned in (-π, π] and unwrapped by the caller.
    /// Each surface evaluation is charged to `work`.
    pub fn invert(&self, p: Vec3, hint: Option<[f64; 2]>, work: &mut usize) -> Option<[f64; 2]> {
        let local = |f: &Frame| f.inverse_transform_point(p);
        let guess = match self {
            Self::Plane(f) => {
                let q = local(f);
                return Some([q.x, q.y]);
            }
            Self::Cone(f, ..) => {
                let q = local(f);
                [q.y.atan2(q.x), q.z]
            }
            Self::Sphere(f, _) => {
                let q = local(f);
                [q.y.atan2(q.x), q.z.atan2(crate::math::hypot(q.x, q.y))]
            }
            Self::Torus(f, big, _) => {
                let q = local(f);
                [
                    q.y.atan2(q.x),
                    q.z.atan2(crate::math::hypot(q.x, q.y) - big),
                ]
            }
            _ => match hint {
                Some(h) => h,
                None => self.coarse(p, work)?,
            },
        };
        let mut uv = self.newton(p, guess, work)?;
        if let (Some(h), [Some(period), _]) = (hint, self.periods()) {
            uv[0] += ((h[0] - uv[0]) / period).round() * period;
        }
        // A hint can lead a spline to a distant local minimum: restart from
        // a grid only when the result is not stationary, since edges of
        // exported files lie off their surfaces by the model tolerance.
        // A spline point clamped to the border of its patch is a minimum
        // over the patch when the residual points outward there.
        let [q, su, sv] = self.eval(uv[0], uv[1])?;
        let r = p - q;
        let spline = matches!(self, Self::Spline(_));
        let floor = 1e-12 * (1. + p.norm());
        let skew = |x: f64, t: Vec3| {
            let g = r.dot(t);
            let outward = (x <= 0. && g < 0.) || (x >= 1. && g > 0.);
            // The residual carries the rounding of S, about 1e-16 |p|.
            !(spline && outward) && g.abs() > (1e-6 * r.norm() + floor) * t.norm()
        };
        if hint.is_some() && r.norm() > floor && (skew(uv[0], su) || skew(uv[1], sv)) {
            if let Some(start) = self.coarse(p, work) {
                let alt = self.newton(p, start, work)?;
                if (self.point(alt[0], alt[1])? - p).norm() < r.norm() {
                    uv = alt;
                }
            }
        }
        Some(uv)
    }

    fn coarse(&self, p: Vec3, work: &mut usize) -> Option<[f64; 2]> {
        let [lo, hi] = match self {
            Self::Spline(_) => [[0., 0.], [1., 1.]],
            Self::Extrusion(c, d) => {
                let t = match c {
                    Curve::Spline(..) => [0., 1.],
                    Curve::Conic(..) => [-PI, PI],
                    Curve::Line(..) => [0., 1.],
                };
                let (s, _) =
                    c.parameter(p - *d * ((p - c.eval(0.)?[0]).dot(*d) / d.norm_squared()))?;
                let v = (p - c.eval(s)?[0]).dot(*d) / d.norm_squared();
                return Some([s.clamp(t[0], t[1]), v]);
            }
            Self::Revolution(..) => [[-PI, 0.], [PI, 1.]],
            _ => return None,
        };
        let n = 24;
        *work = work.checked_sub((n + 1) * (n + 1) * self.cost())?;
        let mut best = (f64::INFINITY, lo);
        for i in 0..=n {
            for j in 0..=n {
                let uv = [
                    lo[0] + (hi[0] - lo[0]) * i as f64 / n as f64,
                    lo[1] + (hi[1] - lo[1]) * j as f64 / n as f64,
                ];
                let d = (self.point(uv[0], uv[1])? - p).norm_squared();
                if d < best.0 {
                    best = (d, uv);
                }
            }
        }
        Some(best.1)
    }

    // Damped Gauss-Newton: a singular direction at a pole keeps its value.
    fn newton(&self, p: Vec3, mut uv: [f64; 2], work: &mut usize) -> Option<[f64; 2]> {
        let clamp = matches!(self, Self::Spline(_));
        for _ in 0..64 {
            *work = work.checked_sub(self.cost())?;
            let [s, su, sv] = self.eval(uv[0], uv[1])?;
            let r = p - s;
            let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
            let scale = a.max(c);
            if scale == 0. || !scale.is_finite() {
                return None;
            }
            let damp = 1e-14 * scale;
            let (a, c) = (a + damp, c + damp);
            let det = a * c - b * b;
            let (ru, rv) = (r.dot(su), r.dot(sv));
            let du = (c * ru - b * rv) / det;
            let dv = (a * rv - b * ru) / det;
            if !(du.is_finite() && dv.is_finite()) {
                return None;
            }
            let old = uv;
            uv = [uv[0] + du, uv[1] + dv];
            if clamp {
                uv = uv.map(|x| x.clamp(0., 1.));
            }
            if (uv[0] - old[0]).abs() <= 1e-15 * (1. + uv[0].abs())
                && (uv[1] - old[1]).abs() <= 1e-15 * (1. + uv[1].abs())
            {
                break;
            }
        }
        Some(uv)
    }
}

impl Document<'_> {
    fn numbers(&self, v: &Value, limit: usize) -> Option<Vec<f64>> {
        let Value::List(items) = v else {
            return None;
        };
        if items.len() > limit {
            return None;
        }
        items.iter().map(Value::number).collect()
    }
    fn points(&self, v: &Value) -> Option<Vec<Vec3>> {
        let Value::List(items) = v else {
            return None;
        };
        if items.len() > MAX_CONTROLS {
            return None;
        }
        items.iter().map(|p| self.point(p)).collect()
    }
    // Expand STEP knot multiplicities.
    fn knots(&self, multiplicities: &Value, knots: &Value) -> Option<Vec<f64>> {
        let m = self.numbers(multiplicities, MAX_CONTROLS)?;
        let k = self.numbers(knots, MAX_CONTROLS)?;
        if m.len() != k.len() {
            return None;
        }
        let mut out = vec![];
        for (m, k) in m.into_iter().zip(k) {
            if !(1. ..=129.).contains(&m)
                || m.fract() != 0.
                || out.len() + m as usize > 2 * MAX_CONTROLS
            {
                return None;
            }
            out.extend(std::iter::repeat_n(k, m as usize));
        }
        Some(out)
    }

    /// Curve of an EDGE_CURVE between its two vertex points.
    pub(super) fn curve(&self, id: u32, a: Vec3, b: Vec3) -> Option<Curve> {
        let calls = self.0.get(&id)?;
        if let [c] = calls.as_slice() {
            return match (c.name, c.args.as_slice()) {
                ("LINE", [Value::Text(_), ..]) => Some(Curve::Line(a, b)),
                ("CIRCLE", [Value::Text(_), placement, r]) => {
                    let r = r.number()?;
                    (r > 0.).then_some(Curve::Conic(self.frame(placement)?, r, r))
                }
                ("ELLIPSE", [Value::Text(_), placement, x, y]) => {
                    let (x, y) = (x.number()?, y.number()?);
                    (x > 0. && y > 0.).then_some(Curve::Conic(self.frame(placement)?, x, y))
                }
                ("B_SPLINE_CURVE_WITH_KNOTS", [Value::Text(_), d, p, _, _, _, m, k, _]) => {
                    self.spline_curve(d, p, m, k, None)
                }
                _ => None,
            };
        }
        let [d, p, _, _, _] = self.component(id, "B_SPLINE_CURVE")? else {
            return None;
        };
        let [m, k, _] = self.component(id, "B_SPLINE_CURVE_WITH_KNOTS")? else {
            return None;
        };
        let w = match self.component(id, "RATIONAL_B_SPLINE_CURVE") {
            Some([w]) => Some(self.numbers(w, MAX_CONTROLS)?),
            None => None,
            _ => return None,
        };
        self.spline_curve(d, p, m, k, w)
    }
    fn spline_curve(
        &self,
        d: &Value,
        p: &Value,
        m: &Value,
        k: &Value,
        w: Option<Vec<f64>>,
    ) -> Option<Curve> {
        let degree = d.number()?;
        if !(1. ..=25.).contains(&degree) || degree.fract() != 0. {
            return None;
        }
        let knots = self.knots(m, k)?;
        let n = Nurbs::new(degree as usize, self.points(p)?, Some(knots), w)?;
        let domain = n.domain();
        Some(Curve::Spline(n, domain))
    }

    /// Surface of an ADVANCED_FACE, with its placement frame when analytic.
    pub(super) fn surface(&self, id: u32, depth: usize) -> Option<Surface> {
        if depth > 2 {
            return None;
        }
        let calls = self.0.get(&id)?;
        if let [c] = calls.as_slice() {
            return Some(match (c.name, c.args.as_slice()) {
                ("PLANE", [Value::Text(_), f]) => Surface::Plane(self.frame(f)?),
                ("CYLINDRICAL_SURFACE", [Value::Text(_), f, r]) => {
                    let r = r.number()?;
                    (r > 0.).then_some(Surface::Cone(self.frame(f)?, r, 0.))?
                }
                ("CONICAL_SURFACE", [Value::Text(_), f, r, a]) => {
                    let (r, a) = (r.number()?, a.number()?);
                    (r >= 0. && a > 0. && a < FRAC_PI_2).then_some(Surface::Cone(
                        self.frame(f)?,
                        r,
                        a.tan(),
                    ))?
                }
                ("SPHERICAL_SURFACE", [Value::Text(_), f, r]) => {
                    let r = r.number()?;
                    (r > 0.).then_some(Surface::Sphere(self.frame(f)?, r))?
                }
                ("TOROIDAL_SURFACE", [Value::Text(_), f, big, r]) => {
                    let (big, r) = (big.number()?, r.number()?);
                    // Spindle and lemon tori self-intersect.
                    (r > 0. && big > r).then_some(Surface::Torus(self.frame(f)?, big, r))?
                }
                ("SURFACE_OF_LINEAR_EXTRUSION", [Value::Text(_), c, v]) => {
                    let [Value::Text(_), d, length] = self.entity(v.id()?, "VECTOR")? else {
                        return None;
                    };
                    let d = self.direction(d)? * length.number()?;
                    let curve = self.free_curve(c.id()?)?;
                    (d.norm() > 0.).then_some(Surface::Extrusion(curve, d))?
                }
                ("SURFACE_OF_REVOLUTION", [Value::Text(_), c, axis]) => {
                    let [Value::Text(_), o, n] = self.entity(axis.id()?, "AXIS1_PLACEMENT")? else {
                        return None;
                    };
                    let n = if matches!(n, Value::Token("$")) {
                        Vec3::Z
                    } else {
                        self.direction(n)?
                    };
                    Surface::Revolution(self.free_curve(c.id()?)?, self.point(o)?, n)
                }
                (
                    "B_SPLINE_SURFACE_WITH_KNOTS",
                    [Value::Text(_), du, dv, p, _, _, _, _, mu, mv, ku, kv, _],
                ) => self.spline_surface([du, dv], p, [mu, mv], [ku, kv], None)?,
                _ => return None,
            });
        }
        let [du, dv, p, _, _, _, _] = self.component(id, "B_SPLINE_SURFACE")? else {
            return None;
        };
        let [mu, mv, ku, kv, _] = self.component(id, "B_SPLINE_SURFACE_WITH_KNOTS")? else {
            return None;
        };
        let w = match self.component(id, "RATIONAL_B_SPLINE_SURFACE") {
            Some([Value::List(rows)]) => Some(
                rows.iter()
                    .map(|r| self.numbers(r, MAX_CONTROLS))
                    .collect::<Option<Vec<_>>>()?,
            ),
            None => None,
            _ => return None,
        };
        self.spline_surface([du, dv], p, [mu, mv], [ku, kv], w)
    }

    // A basis curve without vertices: conics keep the angle parameter.
    fn free_curve(&self, id: u32) -> Option<Curve> {
        let c = self.call(id).map(|c| c.name);
        if c == Some("LINE") {
            let [Value::Text(_), p, v] = self.entity(id, "LINE")? else {
                return None;
            };
            let [Value::Text(_), d, length] = self.entity(v.id()?, "VECTOR")? else {
                return None;
            };
            let a = self.point(p)?;
            return Some(Curve::Line(a, a + self.direction(d)? * length.number()?));
        }
        self.curve(id, Vec3::ZERO, Vec3::ZERO)
    }

    fn spline_surface(
        &self,
        degrees: [&Value; 2],
        points: &Value,
        multiplicities: [&Value; 2],
        knots: [&Value; 2],
        weights: Option<Vec<Vec<f64>>>,
    ) -> Option<Surface> {
        let degrees = degrees.map(|d| {
            d.number()
                .filter(|d| (1. ..=25.).contains(d) && d.fract() == 0.)
        });
        let [Some(du), Some(dv)] = degrees else {
            return None;
        };
        let Value::List(rows) = points else {
            return None;
        };
        let rows: Vec<Vec<Vec3>> = rows.iter().map(|r| self.points(r)).collect::<Option<_>>()?;
        let size = [rows.len(), rows.first()?.len()];
        if rows.iter().any(|r| r.len() != size[1]) || size[0].checked_mul(size[1])? > 65_536 {
            return None;
        }
        let weights = match weights {
            Some(w) => {
                if w.len() != size[0] || w.iter().any(|r| r.len() != size[1]) {
                    return None;
                }
                Some(w.concat())
            }
            None => None,
        };
        let [mu, mv] = multiplicities;
        let [ku, kv] = knots;
        let knots = [Some(self.knots(mu, ku)?), Some(self.knots(mv, kv)?)];
        NurbsSurface::new(
            [du as usize, dv as usize],
            size,
            rows.concat(),
            knots,
            weights,
        )
        .map(Surface::Spline)
    }
}
