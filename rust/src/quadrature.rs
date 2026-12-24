//! Gauss integration following chrono/core/ChQuadrature.
//! Intervals are oriented. Integrals over simplices include the reference
//! area or volume. The public simplex tables give normalized weights.
//!
//! Callbacks may return a scalar, vector or matrix. Evaluate all components
//! in one pass to share work such as evaluating the shape functions.
//!
//! ```
//! use chrono_rs::quadrature::GaussLegendre;
//! let rule = GaussLegendre::new(2).unwrap();
//! let mass = rule.integrate(0., 1., |x| {
//!     let n = [1. - x, x];
//!     n.map(|u| n.map(|v| u * v))
//! }).unwrap();
//! assert!((mass[0][1] - 1. / 6.).abs() < 1e-14);
//! ```

use crate::math::Vec3;

/// A weighted sum of samples, as in Chrono's templated integrands.
/// Fixed-size arrays compose, e.g. `[[f64; 3]; 2]` for two rows of three.
pub trait QuadratureValue: Sized {
    /// Additive identity, independent of the integrand.
    fn zero() -> Self;
    /// Add one sample multiplied by its (possibly negative) weight.
    fn add_weighted(&mut self, sample: Self, weight: f64);
    /// Multiply the result by the interval scale, rejecting nonfinite values.
    fn scaled(self, scale: f64) -> Option<Self>;
}

impl QuadratureValue for f64 {
    fn zero() -> Self {
        0.
    }
    fn add_weighted(&mut self, sample: Self, weight: f64) {
        *self += sample * weight;
    }
    fn scaled(self, scale: f64) -> Option<Self> {
        let value = self * scale;
        value.is_finite().then_some(value)
    }
}

impl QuadratureValue for Vec3 {
    fn zero() -> Self {
        Self::ZERO
    }
    fn add_weighted(&mut self, sample: Self, weight: f64) {
        *self += sample * weight;
    }
    fn scaled(self, scale: f64) -> Option<Self> {
        let value = self * scale;
        value.is_finite().then_some(value)
    }
}

impl<T: QuadratureValue, const N: usize> QuadratureValue for [T; N] {
    fn zero() -> Self {
        std::array::from_fn(|_| T::zero())
    }
    fn add_weighted(&mut self, sample: Self, weight: f64) {
        for (sum, value) in self.iter_mut().zip(sample) {
            sum.add_weighted(value, weight);
        }
    }
    fn scaled(self, scale: f64) -> Option<Self> {
        if N == 0 {
            return None;
        }
        let mut result = Self::zero();
        for (component, value) in result.iter_mut().zip(self) {
            *component = value.scaled(scale)?;
        }
        Some(result)
    }
}

/// Gauss–Legendre nodes and weights reusable across intervals.
#[derive(Clone, Debug)]
pub struct GaussLegendre {
    points: Vec<[f64; 2]>,
}

// Evaluate P_n and its derivative by recurrence instead of expanding the
// polynomial in monomials, which loses accuracy near ±1 at larger orders.
fn legendre(n: usize, x: f64) -> (f64, f64) {
    let (mut prev, mut p) = (1., x);
    for k in 2..=n {
        let k = k as f64;
        (prev, p) = (p, ((2. * k - 1.) * x * p - (k - 1.) * prev) / k);
    }
    (p, n as f64 * (prev - x * p) / (1. - x * x))
}

impl GaussLegendre {
    /// Build a rule with 1 to 64 points. A rule of order n integrates
    /// polynomials through degree 2n − 1 exactly up to roundoff.
    pub fn new(order: usize) -> Option<Self> {
        if !(1..=64).contains(&order) {
            return None;
        }
        let mut points = vec![[0.; 2]; order];
        for i in 0..order.div_ceil(2) {
            let j = order - 1 - i;
            let mut x = (std::f64::consts::PI * (i as f64 + 0.75) / (order as f64 + 0.5)).cos();
            for _ in 0..25 {
                let (p, derivative) = legendre(order, x);
                let step = p / derivative;
                x -= step;
                if step.abs() <= f64::EPSILON {
                    break;
                }
            }
            if i == j {
                x = 0.;
            }
            let (p, derivative) = legendre(order, x);
            let weight = 2. / ((1. - x * x) * derivative * derivative);
            if !(weight > 0. && weight.is_finite() && (p / derivative).abs() <= 4. * f64::EPSILON) {
                return None;
            }
            points[j] = [-x, weight];
            points[i] = [x, weight];
        }
        Some(Self { points })
    }

    /// Construct an inclusive range of tables, e.g. `tables(1, 10)` for the
    /// orders in Chrono's static tables. Each rule uses the stable Legendre
    /// recurrence even above order 10.
    pub fn tables(first: usize, last: usize) -> Option<Vec<Self>> {
        if first == 0 || first > last || last > 64 {
            return None;
        }
        (first..=last).map(Self::new).collect()
    }

    /// Return the classic-locale text of ChQuadratureTables::PrintTables
    /// for an inclusive range. The table index restarts at zero. As with
    /// integration, use the stable Legendre recurrence for all orders.
    pub fn print_tables(first: usize, last: usize) -> Option<String> {
        use std::fmt::Write;
        let mut out = String::from("PrintTables: \n");
        for (index, rule) in Self::tables(first, last)?.iter().enumerate() {
            writeln!(
                out,
                "\nOrder: {}  at table n.{index} with roots&weights:",
                rule.points.len()
            )
            .ok()?;
            for column in 0..2 {
                if column == 1 {
                    out.push('\n');
                }
                for point in &rule.points {
                    out.push_str("  ");
                    crate::math::stream::write_number(&mut out, point[column], 6).ok()?;
                }
            }
        }
        Some(out)
    }

    /// Pairs of abscissa and weight on `[-1, 1]`, in descending order.
    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }

    /// Integrate from a to b, sampling each point exactly once.
    pub fn integrate<T: QuadratureValue>(
        &self,
        a: f64,
        b: f64,
        mut f: impl FnMut(f64) -> T,
    ) -> Option<T> {
        self.interval([a, b], |x| Some(f(x)))
    }

    /// Tensor product rule on an axis-aligned rectangle.
    pub fn integrate_2d<T: QuadratureValue>(
        &self,
        x: [f64; 2],
        y: [f64; 2],
        mut f: impl FnMut(f64, f64) -> T,
    ) -> Option<T> {
        self.interval(x, |u| self.integrate(y[0], y[1], |v| f(u, v)))
    }

    /// Tensor product rule on an axis-aligned box.
    pub fn integrate_3d<T: QuadratureValue>(
        &self,
        x: [f64; 2],
        y: [f64; 2],
        z: [f64; 2],
        mut f: impl FnMut(f64, f64, f64) -> T,
    ) -> Option<T> {
        self.interval(x, |u| self.integrate_2d(y, z, |v, w| f(u, v, w)))
    }

    fn interval<T: QuadratureValue>(
        &self,
        [a, b]: [f64; 2],
        mut f: impl FnMut(f64) -> Option<T>,
    ) -> Option<T> {
        if !a.is_finite() || !b.is_finite() {
            return None;
        }
        let half = b * 0.5 - a * 0.5;
        let mid = a.midpoint(b);
        let mut sum = T::zero();
        for &[x, w] in &self.points {
            sum.add_weighted(f(mid + half * x)?, w);
        }
        sum.scaled(half)
    }
}

/// Integrate over u,v ≥ 0, u+v ≤ 1, using Chrono order 1 through 5.
pub fn triangle<T: QuadratureValue>(order: usize, mut f: impl FnMut(f64, f64) -> T) -> Option<T> {
    let mut sum = T::zero();
    for &[u, v, weight] in triangle_rule(order)? {
        sum.add_weighted(f(u, v), weight * 0.5);
    }
    sum.scaled(1.)
}

/// Integrate over u,v,w ≥ 0, u+v+w ≤ 1, using Chrono order 1 through 5.
pub fn tetrahedron<T: QuadratureValue>(
    order: usize,
    mut f: impl FnMut(f64, f64, f64) -> T,
) -> Option<T> {
    let mut sum = T::zero();
    for &[u, v, w, weight] in tetrahedron_rule(order)? {
        sum.add_weighted(f(u, v, w), weight / 6.);
    }
    sum.scaled(1.)
}

/// Chrono orders 1–5 in callback order, as `[u, v, weight]`. The weights sum
/// to one (negative at the order-3 centroid). Multiply by ½ for the area
/// of the unit right triangle.
pub fn triangle_rule(order: usize) -> Option<&'static [[f64; 3]]> {
    Some(match order {
        1 => &[[0.3333333333333333, 0.3333333333333333, 1.0]],
        2 => &[
            [0.16666666666667, 0.16666666666667, 0.33333333333333],
            [0.16666666666667, 0.66666666666667, 0.33333333333333],
            [0.66666666666667, 0.16666666666667, 0.33333333333333],
        ],
        3 => &[
            [0.33333333333333, 0.33333333333333, -0.5625],
            [0.2, 0.2, 0.52083333333333],
            [0.2, 0.6, 0.52083333333333],
            [0.6, 0.2, 0.52083333333333],
        ],
        4 => &[
            [0.44594849091597, 0.44594849091597, 0.22338158967801],
            [0.44594849091597, 0.10810301816807, 0.22338158967801],
            [0.10810301816807, 0.44594849091597, 0.22338158967801],
            [0.09157621350977, 0.09157621350977, 0.10995174365532],
            [0.09157621350977, 0.81684757298046, 0.10995174365532],
            [0.81684757298046, 0.09157621350977, 0.10995174365532],
        ],
        5 => &[
            [0.33333333333333, 0.33333333333333, 0.225],
            [0.47014206410511, 0.47014206410511, 0.13239415278851],
            [0.47014206410511, 0.05971587178977, 0.13239415278851],
            [0.05971587178977, 0.47014206410511, 0.13239415278851],
            [0.10128650732346, 0.10128650732346, 0.12593918054483],
            [0.10128650732346, 0.79742698535309, 0.12593918054483],
            [0.79742698535309, 0.10128650732346, 0.12593918054483],
        ],
        _ => return None,
    })
}

/// Chrono orders 1–5 in callback order, as `[u, v, w, weight]`. The weights
/// sum to one (negative at the order-3 and 4 centroids). Multiply by ⅙ for
/// the volume of the unit tetrahedron.
pub fn tetrahedron_rule(order: usize) -> Option<&'static [[f64; 4]]> {
    Some(match order {
        1 => &[[0.25, 0.25, 0.25, 1.0]],
        2 => &[
            [
                0.5854101966249685,
                0.1381966011250105,
                0.1381966011250105,
                0.25,
            ],
            [
                0.1381966011250105,
                0.1381966011250105,
                0.1381966011250105,
                0.25,
            ],
            [
                0.1381966011250105,
                0.1381966011250105,
                0.5854101966249685,
                0.25,
            ],
            [
                0.1381966011250105,
                0.5854101966249685,
                0.1381966011250105,
                0.25,
            ],
        ],
        3 => &[
            [0.25, 0.25, 0.25, -0.8],
            [0.5, 0.1666666666666667, 0.1666666666666667, 0.45],
            [
                0.1666666666666667,
                0.1666666666666667,
                0.1666666666666667,
                0.45,
            ],
            [0.1666666666666667, 0.1666666666666667, 0.5, 0.45],
            [0.1666666666666667, 0.5, 0.1666666666666667, 0.45],
        ],
        4 => &[
            [0.25, 0.25, 0.25, -0.0789333333333333],
            [
                0.7857142857142857,
                0.0714285714285714,
                0.0714285714285714,
                0.0457333333333333,
            ],
            [
                0.0714285714285714,
                0.0714285714285714,
                0.0714285714285714,
                0.0457333333333333,
            ],
            [
                0.0714285714285714,
                0.0714285714285714,
                0.7857142857142857,
                0.0457333333333333,
            ],
            [
                0.0714285714285714,
                0.7857142857142857,
                0.0714285714285714,
                0.0457333333333333,
            ],
            [
                0.1005964238332008,
                0.3994035761667992,
                0.3994035761667992,
                0.1493333333333333,
            ],
            [
                0.3994035761667992,
                0.1005964238332008,
                0.3994035761667992,
                0.1493333333333333,
            ],
            [
                0.3994035761667992,
                0.3994035761667992,
                0.1005964238332008,
                0.1493333333333333,
            ],
            [
                0.3994035761667992,
                0.1005964238332008,
                0.1005964238332008,
                0.1493333333333333,
            ],
            [
                0.1005964238332008,
                0.3994035761667992,
                0.1005964238332008,
                0.1493333333333333,
            ],
            [
                0.1005964238332008,
                0.1005964238332008,
                0.3994035761667992,
                0.1493333333333333,
            ],
        ],
        5 => &[
            [0.25, 0.25, 0.25, 0.1817020685825351],
            [
                0.0,
                0.3333333333333333,
                0.3333333333333333,
                0.0361607142857143,
            ],
            [
                0.3333333333333333,
                0.3333333333333333,
                0.3333333333333333,
                0.0361607142857143,
            ],
            [
                0.3333333333333333,
                0.3333333333333333,
                0.0,
                0.0361607142857143,
            ],
            [
                0.3333333333333333,
                0.0,
                0.3333333333333333,
                0.0361607142857143,
            ],
            [
                0.7272727272727273,
                0.0909090909090909,
                0.0909090909090909,
                0.0698714945161738,
            ],
            [
                0.0909090909090909,
                0.0909090909090909,
                0.0909090909090909,
                0.0698714945161738,
            ],
            [
                0.0909090909090909,
                0.0909090909090909,
                0.7272727272727273,
                0.0698714945161738,
            ],
            [
                0.0909090909090909,
                0.7272727272727273,
                0.0909090909090909,
                0.0698714945161738,
            ],
            [
                0.4334498464263357,
                0.0665501535736643,
                0.0665501535736643,
                0.0656948493683187,
            ],
            [
                0.0665501535736643,
                0.4334498464263357,
                0.0665501535736643,
                0.0656948493683187,
            ],
            [
                0.0665501535736643,
                0.0665501535736643,
                0.4334498464263357,
                0.0656948493683187,
            ],
            [
                0.0665501535736643,
                0.4334498464263357,
                0.4334498464263357,
                0.0656948493683187,
            ],
            [
                0.4334498464263357,
                0.0665501535736643,
                0.4334498464263357,
                0.0656948493683187,
            ],
            [
                0.4334498464263357,
                0.4334498464263357,
                0.0665501535736643,
                0.0656948493683187,
            ],
        ],
        _ => return None,
    })
}
