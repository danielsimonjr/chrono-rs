//! One-dimensional cubic interpolation following Chrono's ChCubicSpline.

/// Boundary conditions at a knot. A default endpoint has the same second
/// derivative as its neighboring knot, making that interval quadratic.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Boundary {
    #[default]
    Default,
    /// Prescribed first derivative.
    First(f64),
    /// Prescribed second derivative. See [CubicSpline::with_boundaries]
    /// for the right endpoint convention.
    Second(f64),
}

impl Boundary {
    fn value(self) -> f64 {
        match self {
            Self::Default => 0.,
            Self::First(v) | Self::Second(v) => v,
        }
    }
}

/// Piecewise interpolant with a tridiagonal setup solve and binary-search evaluation.
#[derive(Clone, Debug)]
pub struct CubicSpline {
    knots: Vec<f64>,
    samples: Vec<f64>,
    left: Boundary,
    right: Boundary,
    // Chrono retains this argument even if the left endpoint is default.
    left_parameter: f64,
    independent: bool,
    // Coefficients in the interval coordinate tau in [0, 1].
    coefficients: Vec<[f64; 4]>,
}

impl CubicSpline {
    /// Default conditions at both ends. Two points give a straight line.
    pub fn new(t: &[f64], y: &[f64]) -> Option<Self> {
        Self::with_boundaries(t, y, Boundary::Default, Boundary::Default)
    }

    /// Match ChCubicSpline::Process in this checkout. A right-hand
    /// SECOND_BC takes its value from the **left** boundary parameter,
    /// zero for the default constructor. Both input parameters must be finite.
    /// Use [Self::with_independent_boundaries] to prescribe distinct curvatures.
    pub fn with_boundaries(t: &[f64], y: &[f64], left: Boundary, right: Boundary) -> Option<Self> {
        Self::build(t, y, left, right, false)
    }

    /// Honor the supplied derivative at each end independently. Requires at
    /// least two finite samples at strictly increasing finite knots. Returns
    /// None for a degenerate interval or nonrepresentable spline coefficients.
    pub fn with_independent_boundaries(
        t: &[f64],
        y: &[f64],
        left: Boundary,
        right: Boundary,
    ) -> Option<Self> {
        Self::build(t, y, left, right, true)
    }

    fn build(
        t: &[f64],
        y: &[f64],
        left: Boundary,
        right: Boundary,
        independent: bool,
    ) -> Option<Self> {
        let left_parameter = left.value();
        let coefficients = Self::solve(t, y, left, left_parameter, right, independent)?;
        Some(Self {
            knots: t.to_vec(),
            samples: y.to_vec(),
            left,
            right,
            left_parameter,
            independent,
            coefficients,
        })
    }

    /// Change one endpoint and recompute the spline from its original samples.
    /// Invalid or nonrepresentable updates leave the previous curve unchanged.
    pub fn set_left_bc(&mut self, left: Boundary) -> Option<()> {
        self.update(left, left.value(), self.right)
    }

    /// Reproduce `SetLeftBC(DEFAULT_BC, value)`. In Chrono compatibility mode
    /// only, this seemingly unused value supplies a right SECOND_BC, including
    /// one set later. `set_left_bc(Boundary::Default)` uses zero.
    pub fn set_left_default(&mut self, value: f64) -> Option<()> {
        self.update(Boundary::Default, value, self.right)
    }

    /// Change the right boundary without replacing knots or samples.
    /// The endpoint convention selected at construction is retained.
    pub fn set_right_bc(&mut self, right: Boundary) -> Option<()> {
        self.update(self.left, self.left_parameter, right)
    }

    fn update(&mut self, left: Boundary, left_parameter: f64, right: Boundary) -> Option<()> {
        let coefficients = Self::solve(
            &self.knots,
            &self.samples,
            left,
            left_parameter,
            right,
            self.independent,
        )?;
        self.left = left;
        self.left_parameter = left_parameter;
        self.right = right;
        self.coefficients = coefficients;
        Some(())
    }

    fn solve(
        t: &[f64],
        y: &[f64],
        left: Boundary,
        left_parameter: f64,
        right: Boundary,
        independent: bool,
    ) -> Option<Vec<[f64; 4]>> {
        let n = t.len();
        if n < 2
            || y.len() != n
            || !left_parameter.is_finite()
            || !right.value().is_finite()
            || !t.iter().chain(y).all(|v| v.is_finite())
        {
            return None;
        }
        let right = match right {
            Boundary::Second(_) if !independent => Boundary::Second(left_parameter),
            _ => right,
        };
        let h = |i: usize| t[i + 1] - t[i];
        let slope = |i: usize| (y[i + 1] - y[i]) / h(i);
        for i in 0..n - 1 {
            if h(i) <= 0. || !(h(i) * h(i)).is_normal() || !slope(i).is_finite() {
                return None;
            }
        }

        // Thomas elimination. Store the diagonal and superdiagonal along
        // with the evolving right-hand side (second derivatives).
        let mut second = vec![0.; n];
        if !(n == 2 && left == Boundary::Default && right == Boundary::Default) {
            let mut diag = vec![0.; n];
            let mut upper = vec![0.; n];
            const THIRD: f64 = 1. / 3.;
            (diag[0], upper[0], second[0]) = match left {
                Boundary::Default => (1., -1., 0.),
                Boundary::First(v) => (h(0) * THIRD, h(0) / 6., slope(0) - v),
                Boundary::Second(v) => (1., 0., v),
            };
            for i in 1..n {
                let prev = h(i - 1);
                let (lower, diagonal, next, rhs) = if i == n - 1 {
                    match right {
                        Boundary::Default => (-1., 1., 0., 0.),
                        Boundary::First(v) => (prev / 6., prev * THIRD, 0., v - slope(i - 1)),
                        Boundary::Second(v) => (0., 1., 0., v),
                    }
                } else {
                    (
                        prev / 6.,
                        (h(i) + prev) * THIRD,
                        h(i) / 6.,
                        slope(i) - slope(i - 1),
                    )
                };
                let mult = lower / diag[i - 1];
                diag[i] = diagonal - mult * upper[i - 1];
                upper[i] = next;
                second[i] = rhs - mult * second[i - 1];
                if !diag[i].is_normal() || !second[i].is_finite() {
                    return None;
                }
            }
            second[n - 1] /= diag[n - 1];
            for i in (0..n - 1).rev() {
                second[i] = (second[i] - upper[i] * second[i + 1]) / diag[i];
            }
        }
        let mut coefficients = Vec::with_capacity(n - 1);
        for i in 0..n - 1 {
            let h2 = h(i) * h(i);
            let a = h2 * (second[i + 1] - second[i]) / 6.;
            let b = h2 * second[i] / 2.;
            let c = (y[i + 1] - y[i]) - a - b;
            if ![a, b, c].iter().all(|v| v.is_finite()) {
                return None;
            }
            coefficients.push([a, b, c, y[i]]);
        }
        Some(coefficients)
    }

    /// Return `[value, first derivative, second derivative]` on the closed
    /// knot range, using the interval to the left of each interior knot.
    pub fn evaluate(&self, t: f64) -> Option<[f64; 3]> {
        let knots = &self.knots;
        if !(knots[0]..=knots[knots.len() - 1]).contains(&t) {
            return None;
        }
        let i = knots[1..].partition_point(|&k| k < t);
        let dt = knots[i + 1] - knots[i];
        let tau = (t - knots[i]) / dt;
        let [a, b, c, d] = self.coefficients[i];
        let result = [
            a * tau * tau * tau + b * tau * tau + c * tau + d,
            (3. * a * tau * tau + 2. * b * tau + c) / dt,
            (6. * a * tau + 2. * b) / (dt * dt),
        ];
        result.iter().all(|v| v.is_finite()).then_some(result)
    }
}
