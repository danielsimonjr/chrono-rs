//! Translational motion from ChFunctionPosition, ChFunctionPositionXYZFunctions
//! and ChFunctionPositionLine. All derivatives use the position coordinate frame.

use crate::{
    functions::Sample,
    line_path::{LinePath, Piece},
    line_spline::{Line, LineBSpline},
    math::Vec3,
    nurbs::Nurbs,
};

const H: f64 = 1e-4;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionSample {
    pub position: Vec3,
    pub velocity: Vec3,
    pub acceleration: Vec3,
}

impl PositionSample {
    fn checked(position: Vec3, velocity: Vec3, acceleration: Vec3) -> Option<Self> {
        (position.is_finite() && velocity.is_finite() && acceleration.is_finite()).then_some(Self {
            position,
            velocity,
            acceleration,
        })
    }

    pub(crate) fn forward(p: Vec3, next: Vec3, last: Vec3) -> Option<Self> {
        let v = (next - p) / H;
        let next_v = (last - next) / H;
        Self::checked(p, v, (next_v - v) / H)
    }

    pub(crate) fn xyz(x: Sample, y: Sample, z: Sample) -> Option<Self> {
        let at = |i: usize| Vec3::new(x[i], y[i], z[i]);
        Self::checked(at(0), at(1), at(2))
    }

    /// Position, velocity and acceleration along a line: `p` and `tangent` at the mapped parameter `u`, `speed` its
    /// rate `u'`, and three line points 1e-4 apart for the second difference. With `parameter_acceleration` (`u''`) the
    /// points are taken around `u` and the acceleration is `p''(u) u'² + p'(u) u''`; without, the second difference is
    /// the acceleration, as ChFunctionPositionLine::GetLinAcc computes it around the time.
    pub(crate) fn along(
        p: Vec3,
        tangent: Vec3,
        speed: f64,
        parameter_acceleration: Option<f64>,
        [before, center, after]: [Vec3; 3],
    ) -> Option<Self> {
        let second = (before + after - center * 2.) * (H * H).recip();
        let acceleration = match parameter_acceleration {
            Some(u2) => second * (speed * speed) + tangent * u2,
            None => second,
        };
        Self::checked(p, tangent * speed, acceleration)
    }
}

/// Custom position curve with Chrono's default nested forward differences.
#[derive(Clone, Copy, Debug)]
pub struct PositionFunction<F>(F);

impl<F: Fn(f64) -> Vec3> PositionFunction<F> {
    pub fn new(position: F) -> Self {
        Self(position)
    }

    pub fn position(&self, t: f64) -> Option<Vec3> {
        let p = t.is_finite().then(|| (self.0)(t))?;
        p.is_finite().then_some(p)
    }

    /// Evaluates the curve at t and two successive steps of 1e-4.
    pub fn evaluate(&self, t: f64) -> Option<PositionSample> {
        PositionSample::forward(
            self.position(t)?,
            self.position(t + H)?,
            self.position(t + H + H)?,
        )
    }
}

/// Independent scalar laws for the three axes. The third derivative is unused.
#[derive(Clone, Copy, Debug)]
pub struct PositionXYZ<X, Y, Z> {
    x: X,
    y: Y,
    z: Z,
}

impl Default for PositionXYZ<fn(f64) -> Sample, fn(f64) -> Sample, fn(f64) -> Sample> {
    fn default() -> Self {
        Self::new(|_| [0.; 4], |_| [0.; 4], |_| [0.; 4])
    }
}

impl<X, Y, Z> PositionXYZ<X, Y, Z>
where
    X: Fn(f64) -> Sample,
    Y: Fn(f64) -> Sample,
    Z: Fn(f64) -> Sample,
{
    pub fn new(x: X, y: Y, z: Z) -> Self {
        Self { x, y, z }
    }

    pub fn position(&self, t: f64) -> Option<Vec3> {
        if !t.is_finite() {
            return None;
        }
        let p = Vec3::new((self.x)(t)[0], (self.y)(t)[0], (self.z)(t)[0]);
        p.is_finite().then_some(p)
    }

    pub fn evaluate(&self, t: f64) -> Option<PositionSample> {
        if !t.is_finite() {
            return None;
        }
        PositionSample::xyz((self.x)(t), (self.y)(t), (self.z)(t))
    }
}

/// A line exposing its own Chrono GetTangent implementation.
pub trait TangentLine: Line {
    fn tangent(&self, t: f64) -> Option<Vec3>;
}

impl TangentLine for LineBSpline {
    fn tangent(&self, t: f64) -> Option<Vec3> {
        LineBSpline::tangent(self, t)
    }
}

impl TangentLine for Nurbs {
    fn tangent(&self, t: f64) -> Option<Vec3> {
        Nurbs::tangent(self, t)
    }
}

impl TangentLine for LinePath {
    fn tangent(&self, t: f64) -> Option<Vec3> {
        LinePath::tangent(self, t)
    }
}

impl TangentLine for Piece {
    /// ChLineSegment and ChLineArc have the difference of ChLine::GetTangent.
    fn tangent(&self, t: f64) -> Option<Vec3> {
        self.finite_tangent(t)
    }
}

/// A trajectory with a scalar law mapping time to the line parameter (`ChFunctionPositionLine`).
#[derive(Clone, Copy)]
pub struct PositionLine<'a, F> {
    line: &'a dyn TangentLine,
    space: F,
    compiled_quirks: bool,
}

impl<'a> PositionLine<'a, fn(f64) -> Sample> {
    pub fn unit_ramp(line: &'a dyn TangentLine) -> Self {
        Self::new(line, |t| [t, 1., 0., 0.])
    }
}

impl<'a, F: Fn(f64) -> Sample> PositionLine<'a, F> {
    pub fn new(line: &'a dyn TangentLine, space: F) -> Self {
        Self {
            line,
            space,
            compiled_quirks: false,
        }
    }

    /// Reproduce the acceleration of the compiled ChFunctionPositionLine::GetLinAcc (ChFunctionPositionLine.cpp:62-73):
    /// the second difference of the line around the time, without the space function. The class documents the
    /// derivative of the motion, which [`PositionLine::evaluate`] gives by default.
    pub fn with_compiled_quirks(mut self, compiled_quirks: bool) -> Self {
        self.compiled_quirks = compiled_quirks;
        self
    }

    fn parameter(&self, t: f64) -> Option<Sample> {
        let s = t.is_finite().then(|| (self.space)(t))?;
        s[0].is_finite().then_some(s)
    }

    pub fn position(&self, t: f64) -> Option<Vec3> {
        self.line
            .evaluate(self.parameter(t)?[0])
            .filter(|p| p.is_finite())
    }

    /// Position, velocity `p'(u) u'` and acceleration `p''(u) u'² + p'(u) u''` at the parameter `u` of the space
    /// function, with `p''` the second difference of the line 1e-4 around `u`, as Chrono differences it. With
    /// [`PositionLine::with_compiled_quirks`] the acceleration is the second difference around the time `t`, as
    /// compiled. The three parameters of the difference must be in the domain of the line.
    pub fn evaluate(&self, t: f64) -> Option<PositionSample> {
        let [u, speed, u2, _] = self.parameter(t)?;
        let at = if self.compiled_quirks { t } else { u };
        PositionSample::along(
            self.line.evaluate(u)?,
            self.line.tangent(u)?,
            speed,
            (!self.compiled_quirks).then_some(u2),
            [
                self.line.evaluate(at - H)?,
                self.line.evaluate(at)?,
                self.line.evaluate(at + H)?,
            ],
        )
    }
}
