//! Scalar callback composition following ChFunctionOperator, ChFunctionMirror,
//! ChFunctionRepeat and ChFunctionDerivative.
use crate::functions::{forward_derivative, Sample, ScalarFunction};

/// Binary operands are evaluated at the same x except for [Self::Compose].
/// Mirror, Repeat and Abs use the first operand alone. Derivative accepts
/// an optional second callback supplying the first operand's analytic slope.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Operator {
    Add,
    Sub,
    Mul,
    Div,
    Pow,
    Max,
    Min,
    Modulo,
    Abs,
    /// First function applied to the value of the second.
    Compose,
    /// Reflect arguments to the right of the axis.
    Mirror {
        axis: f64,
    },
    /// Use signed remainder, including for negative shifted arguments.
    Repeat {
        start: f64,
        width: f64,
        shift: f64,
    },
    /// Chrono calls GetDer regardless of the stored SetOrder value.
    Derivative,
}

impl Operator {
    pub(crate) fn argument(self, x: f64, second: f64) -> f64 {
        match self {
            Self::Compose => second,
            Self::Mirror { axis } if axis.is_finite() => {
                if x <= axis {
                    x
                } else {
                    2. * axis - x
                }
            }
            Self::Repeat {
                start,
                width,
                shift,
            } if width.is_finite() && width > 0. => start + (x + shift) % width,
            Self::Mirror { .. } | Self::Repeat { .. } => f64::NAN,
            _ => x,
        }
    }

    pub(crate) fn combine(self, a: f64, b: f64) -> f64 {
        if !a.is_finite() || !b.is_finite() {
            return f64::NAN;
        }
        let value = match self {
            Self::Add => a + b,
            Self::Sub => a - b,
            Self::Mul => a * b,
            Self::Div => a / b,
            Self::Pow if b == 2. => a * a,
            Self::Pow => a.powf(b),
            Self::Max => {
                if b > a {
                    b
                } else {
                    a
                }
            }
            Self::Min => {
                if b < a {
                    b
                } else {
                    a
                }
            }
            Self::Modulo => a % b,
            Self::Abs => a.abs(),
            Self::Compose | Self::Mirror { .. } | Self::Repeat { .. } | Self::Derivative => a,
        };
        if value.is_finite() {
            value
        } else {
            f64::NAN
        }
    }

    /// Evaluate a scalar expression. Missing operands, invalid parameters
    /// and nonfinite results give NaN. Repeat requires positive width.
    pub fn value(
        self,
        x: f64,
        first: &dyn Fn(f64) -> f64,
        second: Option<&dyn Fn(f64) -> f64>,
    ) -> f64 {
        if !x.is_finite() {
            return f64::NAN;
        }
        let b = match self {
            Self::Derivative => {
                return self.combine(
                    second.map_or_else(|| forward_derivative(first, x), |slope| slope(x)),
                    0.,
                )
            }
            Self::Abs | Self::Mirror { .. } | Self::Repeat { .. } => 0.,
            _ => match second {
                Some(f) => f(x),
                None => return f64::NAN,
            },
        };
        let input = self.argument(x, b);
        if !input.is_finite() || !b.is_finite() {
            return f64::NAN;
        }
        self.combine(first(input), b)
    }

    /// Value and three nested forward differences, as in ChFunctionBase.
    /// Higher derivatives can amplify rounding error, especially near jumps.
    pub fn sample(
        self,
        x: f64,
        first: &dyn Fn(f64) -> f64,
        second: Option<&dyn Fn(f64) -> f64>,
    ) -> Sample {
        crate::functions::sample(|t| self.value(t, first, second), x)
    }
}

/// Linked ChFunctionDerivative. GetVal always calls the operand's first
/// derivative, even after changing the stored order. Higher derivatives
/// of this wrapper use ChFunction's numerical stencils.
#[derive(Clone, Debug, PartialEq)]
pub struct Derivative<F> {
    operand: F,
    order: i32,
}

impl<F: ScalarFunction> Derivative<F> {
    pub fn new(operand: F) -> Self {
        Self { operand, order: 1 }
    }

    pub fn operand(&self) -> &F {
        &self.operand
    }

    pub fn operand_mut(&mut self) -> &mut F {
        &mut self.operand
    }

    pub fn set_operand(&mut self, operand: F) {
        self.operand = operand;
    }

    pub fn order(&self) -> i32 {
        self.order
    }

    pub fn set_order(&mut self, order: i32) {
        self.order = order;
    }
}

impl<F: ScalarFunction> ScalarFunction for Derivative<F> {
    fn value(&self, x: f64) -> f64 {
        self.operand.derivative(x, 1)
    }
}
