// Copyright (c) 2014, 2024 projectchrono.org. BSD license, see LICENSE.
//! Scalar motion laws from `src/chrono/functions/ChFunction*.cpp`.
//! Each sample contains the value and its first three derivatives with respect to x.
//! Non-finite inputs, empty polynomials and invalid intervals return four NaNs.

use std::f64::consts::TAU;

pub type Sample = [f64; 4];
const INVALID: Sample = [f64::NAN; 4];

/// Second-order forward difference used by ChFunctionBase. A signal need only
/// be defined at and after the evaluation point.
pub fn forward_derivative(f: impl Fn(f64) -> f64, x: f64) -> f64 {
    let step = (4e-6_f64).max(1e-12 * x.abs());
    let h = (x + step) - x;
    let y = f(x);
    (4.0 * (f(x + h) - y) - (f(x + 2.0 * h) - y)) / (2.0 * h)
}

/// Dimensionless acceleration and speed factors for motion profiles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionCoefficients {
    pub positive_acceleration: f64,
    pub negative_acceleration: f64,
    pub velocity: f64,
}

impl MotionCoefficients {
    pub const POLY23: Self = Self {
        positive_acceleration: 6.,
        negative_acceleration: 6.,
        velocity: 1.5,
    };
    pub const POLY345: Self = Self {
        positive_acceleration: 5.8,
        negative_acceleration: 5.8,
        velocity: 1.9,
    };

    /// Both acceleration ramps must have nonzero duration for finite coefficients.
    pub fn const_acc(accel_end: f64, decel_start: f64, duration: f64) -> Option<Self> {
        if !(0. < accel_end && accel_end <= decel_start && decel_start < 1. && duration > 0.) {
            return None;
        }
        let a = accel_end * duration;
        let b = decel_start * duration;
        let span = duration - a + b;
        let scale = 2. * (duration * duration);
        let positive_acceleration = scale / (a * span);
        let negative_acceleration = scale / ((duration - b) * span);
        let velocity = 2. * duration / span;
        [positive_acceleration, negative_acceleration, velocity]
            .into_iter()
            .all(f64::is_finite)
            .then_some(Self {
                positive_acceleration,
                negative_acceleration,
                velocity,
            })
    }
}

/// ChFunction's common callback interface. Override any known derivatives.
/// Each missing derivative differences the preceding one, including overrides.
pub trait ScalarFunction {
    fn value(&self, x: f64) -> f64;

    fn first(&self, x: f64) -> f64 {
        forward_derivative(|t| self.value(t), x)
    }

    fn second(&self, x: f64) -> f64 {
        forward_derivative(|t| self.first(t), x)
    }

    fn third(&self, x: f64) -> f64 {
        forward_derivative(|t| self.second(t), x)
    }

    /// GetDerN selects the value for orders outside `1..=3`.
    fn derivative(&self, x: f64, order: i32) -> f64 {
        if !x.is_finite() {
            return f64::NAN;
        }
        match order {
            1 => self.first(x),
            2 => self.second(x),
            3 => self.third(x),
            _ => self.value(x),
        }
    }

    fn sample(&self, x: f64) -> Sample {
        if !x.is_finite() {
            return INVALID;
        }
        [self.value(x), self.first(x), self.second(x), self.third(x)]
    }

    fn weight(&self, _x: f64) -> f64 {
        1.
    }
    fn update(&mut self, _x: f64) {}
    fn coefficients(&self) -> MotionCoefficients {
        MotionCoefficients::default()
    }
}

impl<F: Fn(f64) -> f64 + ?Sized> ScalarFunction for F {
    fn value(&self, x: f64) -> f64 {
        self(x)
    }
}

/// Sample a scalar closure as a ChFunctionLambda. The first three derivatives
/// are nested forward differences. Prefer analytic derivatives when available.
pub fn sample(f: impl Fn(f64) -> f64, x: f64) -> Sample {
    f.sample(x)
}

pub(crate) fn difference(f: &dyn Fn(f64) -> f64, x: f64, order: usize) -> f64 {
    f.derivative(x, order as i32)
}

pub fn constant(value: f64) -> Sample {
    if value.is_finite() {
        [value, 0.0, 0.0, 0.0]
    } else {
        INVALID
    }
}

pub fn ramp(x: f64, intercept: f64, slope: f64) -> Sample {
    if ![x, intercept, slope].into_iter().all(f64::is_finite) {
        return INVALID;
    }
    [intercept + slope * x, slope, 0.0, 0.0]
}

/// Sinusoid with frequency in cycles per unit of x and phase in radians.
pub fn sine(x: f64, amplitude: f64, frequency_hz: f64, phase_rad: f64, shift: f64) -> Sample {
    if ![x, amplitude, frequency_hz, phase_rad, shift]
        .into_iter()
        .all(f64::is_finite)
    {
        return INVALID;
    }
    sine_rate(x, amplitude, TAU * frequency_hz, phase_rad, shift)
}

/// Sinusoid with angular rate in rad per unit of x, as ChFunctionSine stores it.
pub fn sine_rate(x: f64, amplitude: f64, rate: f64, phase_rad: f64, shift: f64) -> Sample {
    sine_rate_with(x, amplitude, rate, phase_rad, shift, f64::sin_cos)
}

pub(crate) fn sine_rate_with(
    x: f64,
    amplitude: f64,
    rate: f64,
    phase_rad: f64,
    shift: f64,
    sin_cos: impl FnOnce(f64) -> (f64, f64),
) -> Sample {
    if ![x, amplitude, rate, phase_rad, shift]
        .into_iter()
        .all(f64::is_finite)
    {
        return INVALID;
    }
    let w = rate;
    let (s, c) = sin_cos(w * x + phase_rad);
    let y = amplitude * s;
    let dy = amplitude * w * c;
    [y + shift, dy, -w * w * y, -w * w * dy]
}

/// Coefficients in ascending powers, starting with the constant term.
pub fn polynomial(x: f64, coefficients: &[f64]) -> Sample {
    if !x.is_finite() || coefficients.is_empty() {
        return INVALID;
    }
    // Horner's method differentiated through each multiply-add.
    let mut p = [0.0; 4];
    for &c in coefficients.iter().rev() {
        if !c.is_finite() {
            return INVALID;
        }
        p[3] = x * p[3] + 3.0 * p[2];
        p[2] = x * p[2] + 2.0 * p[1];
        p[1] = x * p[1] + p[0];
        p[0] = x * p[0] + c;
    }
    p
}

/// ChFunctionPoly compatibility mode sums ascending powers and computes
/// jerk by forward differencing the second derivative. Use [polynomial]
/// for analytic jerk without subtractive cancellation.
pub fn chrono_polynomial(x: f64, coefficients: &[f64]) -> Sample {
    if !x.is_finite() || coefficients.is_empty() || !coefficients.iter().all(|x| x.is_finite()) {
        return INVALID;
    }
    let derivative = |t: f64, order: usize| {
        let mut sum = 0.;
        for (i, &c) in coefficients.iter().enumerate().skip(order) {
            let degree = i as f64;
            let factor = match order {
                0 => 1.,
                1 => degree,
                _ => degree * (degree - 1.),
            };
            sum += factor * c * t.powf((i - order) as f64);
        }
        sum
    };
    [
        derivative(x, 0),
        derivative(x, 1),
        derivative(x, 2),
        forward_derivative(|t| derivative(t, 2), x),
    ]
}

/// Cubic rise. As in ChFunctionPoly23, the endpoints use the interior derivatives.
pub fn poly23(x: f64, amplitude: f64, start: f64, end: f64) -> Sample {
    let width = end - start;
    if ![x, amplitude, width].into_iter().all(f64::is_finite) || width <= 0.0 {
        return INVALID;
    }
    if x < start {
        return constant(0.0);
    }
    if x > end {
        return constant(amplitude);
    }
    let t = (x - start) / width;
    [
        amplitude * t * t * (3.0 - 2.0 * t),
        amplitude / width * 6.0 * t * (1.0 - t),
        amplitude / width.powi(2) * (6.0 - 12.0 * t),
        -12.0 * amplitude / width.powi(3),
    ]
}

/// Quintic rise with zero velocity and acceleration at both ends.
pub fn poly345(x: f64, height: f64, width: f64) -> Sample {
    if ![x, height, width].into_iter().all(f64::is_finite) || width <= 0.0 {
        return INVALID;
    }
    if x <= 0.0 {
        return constant(0.0);
    }
    if x >= width {
        return constant(height);
    }
    let t = x / width;
    let q = t * (1.0 - t);
    [
        height * t.powi(3) * (10.0 + t * (-15.0 + 6.0 * t)),
        height / width * 30.0 * q * q,
        height / width.powi(2) * 60.0 * q * (1.0 - 2.0 * t),
        height / width.powi(3) * (60.0 - 360.0 * q),
    ]
}

pub fn cycloidal(x: f64, height: f64, width: f64) -> Sample {
    sine_step(x, 0.0, 0.0, width, height)
}

/// Cycloidal transition from (x1, y1) to (x2, y2).
pub fn sine_step(x: f64, x1: f64, y1: f64, x2: f64, y2: f64) -> Sample {
    let width = x2 - x1;
    let height = y2 - y1;
    if ![x, width, height].into_iter().all(f64::is_finite) || width <= 0.0 {
        return INVALID;
    }
    if x <= x1 {
        return constant(y1);
    }
    if x >= x2 {
        return constant(y2);
    }
    let t = (x - x1) / width;
    let (s, c) = (TAU * t).sin_cos();
    [
        y1 + height * (t - s / TAU),
        height / width * (1.0 - c),
        TAU * height / width.powi(2) * s,
        TAU * TAU * height / width.powi(3) * c,
    ]
}

/// Largest point count of an [Interpolator].
pub const MAX_TABLE_POINTS: usize = 1_000_000;

/// ChFunctionInterp: piecewise linear table with clamped ends or linear
/// extrapolation. Like the C++ class it keeps a cursor at the point after
/// the last interior lookup, which decides the segment at an interior knot
/// (the left one for a value when the cursor is valid). A copy and
/// [Self::reset] clear the cursor, as C++ sets it to `end()`.
#[derive(Debug)]
pub struct Interpolator {
    points: Vec<(f64, f64)>,
    extrapolate: bool,
    // Index of the C++ m_last_greater; points.len() stands for end().
    // An atomic, so that a table behind an Arc can move to another thread. One thread reads a
    // table at a time: the cursor decides the side of a derivative at a point of the table.
    cursor: std::sync::atomic::AtomicUsize,
}

impl Clone for Interpolator {
    fn clone(&self) -> Self {
        Self {
            points: self.points.clone(),
            extrapolate: self.extrapolate,
            cursor: std::sync::atomic::AtomicUsize::new(self.points.len()),
        }
    }
}

impl Default for Interpolator {
    /// An empty table without extrapolation, as ChFunctionInterp().
    fn default() -> Self {
        Self {
            points: Vec::new(),
            extrapolate: false,
            cursor: std::sync::atomic::AtomicUsize::new(0),
        }
    }
}

impl Interpolator {
    /// Accept unordered input. Reject duplicate abscissas, non-finite data
    /// and more than [MAX_TABLE_POINTS] points.
    pub fn new(mut points: Vec<(f64, f64)>, extrapolate: bool) -> Option<Self> {
        if points.len() > MAX_TABLE_POINTS
            || points.iter().any(|(x, y)| !x.is_finite() || !y.is_finite())
        {
            return None;
        }
        points.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        if points.windows(2).any(|p| p[0].0 == p[1].0) {
            return None;
        }
        let end = points.len();
        Some(Self {
            points,
            extrapolate,
            cursor: std::sync::atomic::AtomicUsize::new(end),
        })
    }

    pub fn function_type(&self) -> crate::function_law::FunctionType {
        crate::function_law::FunctionType::Interp
    }

    /// AddPoint. A repeated abscissa replaces its value only with
    /// `overwrite`; otherwise, and for non-finite input or a full table, the
    /// call returns None and the table is unchanged. The cursor keeps its
    /// point, as a C++ map iterator does.
    pub fn add_point(&mut self, x: f64, y: f64, overwrite: bool) -> Option<()> {
        if !x.is_finite() || !y.is_finite() {
            return None;
        }
        let i = self.points.partition_point(|&(u, _)| u < x);
        if self.points.get(i).is_some_and(|&(u, _)| u == x) {
            if !overwrite {
                return None;
            }
            self.points[i].1 = y;
            return Some(());
        }
        if self.points.len() >= MAX_TABLE_POINTS {
            return None;
        }
        self.points.insert(i, (x, y));
        if i <= self.cursor.load(std::sync::atomic::Ordering::Relaxed) {
            self.cursor.store(
                self.cursor.load(std::sync::atomic::Ordering::Relaxed) + 1,
                std::sync::atomic::Ordering::Relaxed,
            );
        }
        Some(())
    }

    /// Reset: remove every point and clear the cursor.
    pub fn reset(&mut self) {
        self.points.clear();
        self.cursor.store(0, std::sync::atomic::Ordering::Relaxed);
    }

    /// GetTable: the points in increasing abscissa.
    pub fn table(&self) -> &[(f64, f64)] {
        &self.points
    }

    /// The cursor: the index of the point after the last interior lookup,
    /// or the point count when it is cleared.
    pub fn cursor(&self) -> usize {
        self.cursor.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// GetStart; None for an empty table, where C++ reads past the end.
    pub fn start(&self) -> Option<f64> {
        self.points.first().map(|p| p.0)
    }

    /// GetEnd; None for an empty table.
    pub fn end(&self) -> Option<f64> {
        self.points.last().map(|p| p.0)
    }

    /// GetMax: the first largest value; None for an empty table.
    pub fn max(&self) -> Option<f64> {
        self.points
            .iter()
            .map(|p| p.1)
            .reduce(|a, b| if a < b { b } else { a })
    }

    /// GetMin: the first smallest value; None for an empty table.
    pub fn min(&self) -> Option<f64> {
        self.points
            .iter()
            .map(|p| p.1)
            .reduce(|a, b| if b < a { b } else { a })
    }

    pub fn set_extrapolate(&mut self, extrapolate: bool) {
        self.extrapolate = extrapolate;
    }

    pub fn extrapolate(&self) -> bool {
        self.extrapolate
    }

    // Move the cursor as C++ does before an interior lookup. `left` selects
    // the GetVal test, which keeps a cursor whose segment ends at x.
    fn segment(&self, x: f64, left: bool) -> usize {
        let p = &self.points;
        let mut c = self.cursor.load(std::sync::atomic::Ordering::Relaxed);
        if c >= p.len() {
            c = 1;
        }
        let valid = if left {
            x > p[c - 1].0 && x <= p[c].0
        } else {
            x >= p[c - 1].0 && x < p[c].0
        };
        if !valid {
            c = p.partition_point(|&(u, _)| u <= x);
        }
        self.cursor.store(c, std::sync::atomic::Ordering::Relaxed);
        c
    }

    fn slope(&self, x: f64) -> f64 {
        let p = &self.points;
        let n = p.len();
        if n == 0 {
            return 0.;
        }
        let edge = |i: usize| (p[i + 1].1 - p[i].1) / (p[i + 1].0 - p[i].0);
        if x <= p[0].0 {
            return if self.extrapolate && n > 1 {
                edge(0)
            } else {
                0.
            };
        }
        if x >= p[n - 1].0 {
            return if self.extrapolate && n > 1 {
                edge(n - 2)
            } else {
                0.
            };
        }
        if x.is_nan() {
            return f64::NAN;
        }
        let c = self.segment(x, false);
        edge(c - 1)
    }

    fn value(&self, x: f64) -> f64 {
        let p = &self.points;
        let n = p.len();
        if n == 0 {
            return 0.;
        }
        if x <= p[0].0 {
            return p[0].1 - self.slope(x) * (p[0].0 - x);
        }
        if x >= p[n - 1].0 {
            return p[n - 1].1 + self.slope(x) * (x - p[n - 1].0);
        }
        if x.is_nan() {
            return f64::NAN;
        }
        let c = self.segment(x, true);
        let (x0, y0) = p[c - 1];
        y0 + (p[c].1 - y0) * (x - x0) / (p[c].0 - x0)
    }

    /// ChFunctionInterp::GetVal alone, moving the lookup cursor as C++
    /// does: 0 for an empty table.
    pub fn get_val(&self, x: f64) -> f64 {
        self.value(x)
    }

    /// GetVal and GetDer, in this order.
    pub(crate) fn value_slope(&self, x: f64) -> (f64, f64) {
        let y = self.value(x);
        (y, self.slope(x))
    }

    /// Higher derivatives follow ChFunctionInterp's forward differences of
    /// the slope. They can be large when the stencil crosses a knot.
    pub fn sample(&self, x: f64) -> Sample {
        if !x.is_finite() {
            return INVALID;
        }
        let (y, dy) = self.value_slope(x);
        let d2 = |t| forward_derivative(|s| self.slope(s), t);
        [y, dy, d2(x), forward_derivative(d2, x)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(actual: f64, expected: f64) {
        assert!((actual - expected).abs() < 1e-11, "{actual} vs {expected}");
    }

    #[test]
    fn basic_laws() {
        assert_eq!(constant(2.0), [2.0, 0.0, 0.0, 0.0]);
        assert_eq!(ramp(3.0, 2.0, -1.0), [-1.0, -1.0, 0.0, 0.0]);
        assert_eq!(
            sine(0.25, 2.0, 2.0, -TAU / 2.0, 3.0),
            [3.0, 4.0 * TAU, 0.0, -16.0 * TAU.powi(3)]
        );
        assert_eq!(
            polynomial(2.0, &[0., 0., 0., 0., 0., 1.]),
            [32., 80., 160., 240.]
        );
    }

    #[test]
    fn motion_law_endpoints() {
        assert_eq!(poly23(1., 2., 1., 3.), [0., 0., 3., -3.]);
        assert_eq!(poly23(3., 2., 1., 3.), [2., 0., -3., -3.]);
        assert_eq!(poly23(3.1, 2., 1., 3.), constant(2.));
        for law in [poly345, cycloidal] {
            assert_eq!(law(0., 2., 2.), constant(0.));
            assert_eq!(law(2., 2., 2.), constant(2.));
            assert!(law(1., 2., 0.).iter().all(|y| y.is_nan()));
        }
        assert_eq!(poly345(1., 2., 2.), [1., 1.875, 0., -7.5]);
        let [y, dy, d2, d3] = sine_step(2., 1., 3., 3., 1.);
        near(y, 2.);
        near(dy, -2.);
        near(d2, 0.);
        near(d3, TAU * TAU / 4.);
    }

    // Cases from src/tests/unit_tests/core/utest_CH_ChFunctions.cpp
    #[test]
    fn default_derivatives() {
        for (w, tol1, tol2) in [(1.0, 1e-9, 1e-3), (100.0, 1e-6, 1e-4)] {
            let d = |x| forward_derivative(|t| (w * t).sin(), x);
            for i in 0..=1000 {
                let x = 0.01 * i as f64;
                assert!((d(x) / w - (w * x).cos()).abs() < tol1);
                assert!((forward_derivative(d, x) / (w * w) + (w * x).sin()).abs() < tol2);
            }
        }
        near(forward_derivative(|t| 2.0 * t, 1e11), 2.0);
    }

    #[test]
    fn linear_interpolation() {
        let points = vec![
            (0., 2.7),
            (0.1, 0.3),
            (9.8, 13.5),
            (-1.7, -11.7),
            (-1., -15.),
            (11.3, -2.4),
        ];
        let clamp = Interpolator::new(points.clone(), false).unwrap();
        let extrapolate = Interpolator::new(points, true).unwrap();
        for (x, y) in [
            (-1.7, -11.7),
            (0., 2.7),
            (0.05, 1.5),
            (-1.5, -177. / 14.),
            (-0.7, -9.69),
            (3.7, 5043. / 970.), // exact result, C++ test rounds to 2012/387
            (11.3, -2.4),
        ] {
            near(clamp.sample(x)[0], y);
            near(extrapolate.sample(x)[0], y);
        }
        near(clamp.sample(0.)[1], -24.);
        assert_eq!(clamp.sample(-5.), constant(-11.7));
        assert_eq!(clamp.sample(18.3), constant(-2.4));
        near(extrapolate.sample(-5.)[0], 27. / 7.);
        near(extrapolate.sample(18.3)[0], -76.6);
    }

    #[test]
    fn degenerate_tables() {
        assert!(Interpolator::new(vec![(-0., 1.), (0., 2.)], false).is_none());
        assert!(Interpolator::new(vec![(f64::NAN, 0.)], true).is_none());
        assert_eq!(
            Interpolator::new(vec![], true).unwrap().sample(1.),
            constant(0.)
        );
        assert_eq!(
            Interpolator::new(vec![(1., 3.)], true).unwrap().sample(2.),
            constant(3.)
        );
    }
}
