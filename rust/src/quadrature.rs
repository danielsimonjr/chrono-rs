//! Scalar Gauss integration following chrono/core/ChQuadrature.
//! Intervals are oriented. Simplex rules include the reference area or volume.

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

    /// Pairs of abscissa and weight on [-1, 1], in descending order.
    pub fn points(&self) -> &[[f64; 2]] {
        &self.points
    }

    /// Integrate a finite scalar function from a to b.
    pub fn integrate(&self, a: f64, b: f64, mut f: impl FnMut(f64) -> f64) -> Option<f64> {
        self.interval([a, b], |x| Some(f(x)))
    }

    /// Tensor product rule on an axis-aligned rectangle.
    pub fn integrate_2d(
        &self,
        x: [f64; 2],
        y: [f64; 2],
        mut f: impl FnMut(f64, f64) -> f64,
    ) -> Option<f64> {
        self.interval(x, |u| self.integrate(y[0], y[1], |v| f(u, v)))
    }

    /// Tensor product rule on an axis-aligned box.
    pub fn integrate_3d(
        &self,
        x: [f64; 2],
        y: [f64; 2],
        z: [f64; 2],
        mut f: impl FnMut(f64, f64, f64) -> f64,
    ) -> Option<f64> {
        self.interval(x, |u| self.integrate_2d(y, z, |v, w| f(u, v, w)))
    }

    fn interval(&self, [a, b]: [f64; 2], mut f: impl FnMut(f64) -> Option<f64>) -> Option<f64> {
        if !a.is_finite() || !b.is_finite() {
            return None;
        }
        let half = b * 0.5 - a * 0.5;
        let mid = a.midpoint(b);
        let mut sum = 0.;
        for &[x, w] in &self.points {
            sum += w * f(mid + half * x)?;
        }
        let value = half * sum;
        value.is_finite().then_some(value)
    }
}

/// Integrate over u,v ≥ 0, u+v ≤ 1, using Chrono order 1 through 5.
pub fn triangle(order: usize, mut f: impl FnMut(f64, f64) -> f64) -> Option<f64> {
    let value: f64 = triangle_rule(order)?
        .iter()
        .map(|&[u, v, w]| f(u, v) * (w * 0.5))
        .sum();
    value.is_finite().then_some(value)
}

/// Integrate over u,v,w ≥ 0, u+v+w ≤ 1, using Chrono order 1 through 5.
pub fn tetrahedron(order: usize, mut f: impl FnMut(f64, f64, f64) -> f64) -> Option<f64> {
    let value: f64 = tetrahedron_rule(order)?
        .iter()
        .map(|&[u, v, w, t]| f(u, v, w) * (t / 6.))
        .sum();
    value.is_finite().then_some(value)
}

// ChQuadrature.cpp simplex tables, in callback order. The last column
// contains normalized weights, including the negative centroid weights.
pub(crate) fn triangle_rule(order: usize) -> Option<&'static [[f64; 3]]> {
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
pub(crate) fn tetrahedron_rule(order: usize) -> Option<&'static [[f64; 4]]> {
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
