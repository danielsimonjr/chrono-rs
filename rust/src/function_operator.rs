//! Scalar callback composition following ChFunctionOperator, ChFunctionMirror,
//! ChFunctionRepeat and ChFunctionDerivative.
use crate::function_law::FunctionType;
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

impl Operator {
    /// ChFunctionOperator::OpType values ADD to FUNCT, in their C++ order.
    pub const OPERATION_TYPES: [Self; 10] = [
        Self::Add,
        Self::Sub,
        Self::Mul,
        Self::Div,
        Self::Pow,
        Self::Max,
        Self::Min,
        Self::Modulo,
        Self::Abs,
        Self::Compose,
    ];

    /// GetType of the C++ class that this operator stands for.
    pub fn function_type(self) -> FunctionType {
        match self {
            Self::Mirror { .. } => FunctionType::Mirror,
            Self::Repeat { .. } => FunctionType::Repeat,
            Self::Derivative => FunctionType::Derivative,
            _ => FunctionType::Operator,
        }
    }

    /// GetOperationType: the C++ OpType value, None for the operators of
    /// the other classes.
    pub fn operation_type(self) -> Option<u32> {
        Self::OPERATION_TYPES
            .iter()
            .position(|&o| o == self)
            .map(|i| i as u32)
    }

    /// The operator of a C++ OpType value, None above FUNCT (9).
    pub fn from_operation_type(value: u32) -> Option<Self> {
        Self::OPERATION_TYPES.get(value as usize).copied()
    }

    /// ChFunctionMirror() has its axis at 0.
    pub const MIRROR_DEFAULT: Self = Self::Mirror { axis: 0. };
    /// ChFunctionRepeat() slices `[0, 1)` without shift.
    pub const REPEAT_DEFAULT: Self = Self::Repeat {
        start: 0.,
        width: 1.,
        shift: 0.,
    };

    /// GetMirrorAxis of a mirror.
    pub fn mirror_axis(self) -> Option<f64> {
        match self {
            Self::Mirror { axis } => Some(axis),
            _ => None,
        }
    }
    /// GetSliceStart of a repeat.
    pub fn slice_start(self) -> Option<f64> {
        match self {
            Self::Repeat { start, .. } => Some(start),
            _ => None,
        }
    }
    /// GetSliceWidth of a repeat.
    pub fn slice_width(self) -> Option<f64> {
        match self {
            Self::Repeat { width, .. } => Some(width),
            _ => None,
        }
    }
    /// GetSliceShift of a repeat.
    pub fn slice_shift(self) -> Option<f64> {
        match self {
            Self::Repeat { shift, .. } => Some(shift),
            _ => None,
        }
    }
}

/// ChFunctionOperator, ChFunctionMirror and ChFunctionRepeat with owned
/// operands. Mirror, Repeat and Abs use the first operand alone; the C++
/// default operand of a mirror or repeat is a zero constant.
#[derive(Clone, Debug, PartialEq)]
pub struct OperatorFunction<F> {
    operator: Operator,
    first: F,
    second: Option<F>,
}

impl<F: ScalarFunction> OperatorFunction<F> {
    pub fn new(operator: Operator, first: F, second: Option<F>) -> Self {
        Self {
            operator,
            first,
            second,
        }
    }
    pub fn function_type(&self) -> FunctionType {
        self.operator.function_type()
    }
    pub fn operator(&self) -> Operator {
        self.operator
    }
    /// SetOperationType, SetMirrorAxis and the slice setters in one call.
    pub fn set_operator(&mut self, operator: Operator) {
        self.operator = operator;
    }
    /// GetFirstOperandFunction, GetOperandFunction and GetRepeatedFunction.
    pub fn first_operand(&self) -> &F {
        &self.first
    }
    pub fn set_first_operand(&mut self, first: F) {
        self.first = first;
    }
    /// GetSecondOperandFunction.
    pub fn second_operand(&self) -> Option<&F> {
        self.second.as_ref()
    }
    pub fn set_second_operand(&mut self, second: Option<F>) {
        self.second = second;
    }
    /// Change one field of a mirror or a repeat; None for another operator
    /// and for a non-finite value, with the state unchanged.
    pub fn set_mirror_axis(&mut self, value: f64) -> Option<()> {
        match &mut self.operator {
            Operator::Mirror { axis } if value.is_finite() => *axis = value,
            _ => return None,
        }
        Some(())
    }
    pub fn set_slice_start(&mut self, value: f64) -> Option<()> {
        match &mut self.operator {
            Operator::Repeat { start, .. } if value.is_finite() => *start = value,
            _ => return None,
        }
        Some(())
    }
    pub fn set_slice_width(&mut self, value: f64) -> Option<()> {
        match &mut self.operator {
            Operator::Repeat { width, .. } if value.is_finite() => *width = value,
            _ => return None,
        }
        Some(())
    }
    pub fn set_slice_shift(&mut self, value: f64) -> Option<()> {
        match &mut self.operator {
            Operator::Repeat { shift, .. } if value.is_finite() => *shift = value,
            _ => return None,
        }
        Some(())
    }
}

impl<F: ScalarFunction> ScalarFunction for OperatorFunction<F> {
    fn value(&self, x: f64) -> f64 {
        let first = |t: f64| self.first.value(t);
        let second = self.second.as_ref().map(|g| move |t: f64| g.value(t));
        match &second {
            Some(g) => self.operator.value(x, &first, Some(g)),
            None => self.operator.value(x, &first, None),
        }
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

    pub fn function_type(&self) -> FunctionType {
        FunctionType::Derivative
    }
}

impl<F: ScalarFunction> ScalarFunction for Derivative<F> {
    fn value(&self, x: f64) -> f64 {
        self.operand.derivative(x, 1)
    }
}
