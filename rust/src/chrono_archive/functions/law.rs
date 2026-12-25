//! The laws of chrono/functions as archived objects: the typed evaluators of this crate
//! with shared operands, and the members that each class archives.
use super::class_table::{function_class, Family, FunctionClass};
use crate::{
    constant_jerk::ConstantJerk,
    function_law::{
        ConstAccFunction, ConstFunction, CycloidalFunction, Fillet3Function, Poly23Function,
        Poly345Function, PolyFunction, RampFunction, SineFunction, SineStepFunction,
    },
    function_operator::{Derivative, Operator, OperatorFunction},
    functions::{self, Interpolator, Sample, ScalarFunction},
    integral::LinkedIntegral,
    line_path::Piece,
    line_spline::Line,
    math::{Quat, Vec3},
    position_law::{PositionLine, PositionSample, PositionXYZ, TangentLine},
    rotation::AngleSequence,
    rotation_law::{RotationAngles, RotationAxis, RotationSample},
    rotation_spline::RotationSpline,
    setpoint::{PositionSetpoint, RotationSetpoint, Setpoint, SetpointMode},
    spline_function::BSpline,
    squad::Squad,
};
use std::sync::Arc;

/// Most evaluations of laws and polynomial terms that one [SharedLaw::sample] makes. A
/// law without a derivative of its own differences its operands, so that the work grows
/// with each level of a graph.
pub const MAX_WORK: u64 = 1 << 20;
/// Most evaluations that the tables of all integrals of one archive make.
pub const MAX_TABLE_WORK: u64 = 1 << 24;
/// Most arguments of one [FunctionLaw::samples].
pub const MAX_SAMPLES: usize = 100_000;
/// Most evaluations of one [FunctionLaw::samples].
pub const MAX_SAMPLE_WORK: u64 = 1 << 26;
/// Deepest graph of operands.
pub const MAX_LAW_DEPTH: usize = 48;

/// The value of an archived member; [super::class_table::Kind] is its type.
#[derive(Clone, Debug)]
pub(super) enum Field {
    Real(f64),
    Int(i32),
    Unsigned(u32),
    Bool(bool),
    Reals(Vec<f64>),
    Table(Vec<(f64, f64)>),
    Vector2([f64; 2]),
    Vector3(Vec3),
    Quaternion(Quat),
    Quaternions(Vec<Quat>),
    Choice(usize),
    Function(SharedLaw),
    Line(SegmentLine),
}

/// The members of one object, taken in the order of its class.
pub(super) struct Fields {
    class: &'static FunctionClass,
    fields: std::vec::IntoIter<Field>,
}

macro_rules! take {
    ($($name:ident: $kind:ident -> $type:ty),*) => {$(
        fn $name(&mut self) -> Result<$type, String> {
            match self.fields.next() {
                Some(Field::$kind(v)) => Ok(v),
                _ => Err(self.refused()),
            }
        }
    )*};
}

impl Fields {
    pub(super) fn new(class: &'static FunctionClass, fields: Vec<Field>) -> Self {
        Self {
            class,
            fields: fields.into_iter(),
        }
    }

    fn refused(&self) -> String {
        format!("a {} cannot have these values", self.class.name)
    }

    take!(
        real: Real -> f64, int: Int -> i32, unsigned: Unsigned -> u32, flag: Bool -> bool,
        list: Reals -> Vec<f64>, table: Table -> Vec<(f64, f64)>, vector2: Vector2 -> [f64; 2],
        vector3: Vector3 -> Vec3, quaternion: Quaternion -> Quat,
        quaternions: Quaternions -> Vec<Quat>, choice: Choice -> usize,
        function: Function -> SharedLaw, line: Line -> SegmentLine
    );

    /// The values in the table of an integral and the evaluations that it takes, else
    /// zeros.
    pub(super) fn table_cost(&self) -> (u64, u64) {
        match (self.class.name, self.fields.as_slice()) {
            ("ChFunctionIntegral", [Field::Function(integrand), .., Field::Unsigned(n)]) => {
                let values = u64::from(*n);
                (values, 2 * values * integrand.0.value)
            }
            _ => (0, 0),
        }
    }

    fn reals<const N: usize>(&mut self) -> Result<[f64; N], String> {
        let mut out = [0.; N];
        for x in &mut out {
            *x = self.real()?;
        }
        Ok(out)
    }
}

/// A `ChLineSegment` with the two members of `ChLine` that it archives.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentLine {
    /// First end point (`pA`).
    pub start: Vec3,
    /// Second end point (`pB`).
    pub end: Vec3,
    /// `IsClosed()` of ChLine (default false).
    pub closed: bool,
    /// `complexityU` of ChLine (default 2); ChLineSegment::GetComplexity returns 2.
    pub complexity: i32,
}

impl SegmentLine {
    /// An open segment, as `ChLineSegment(start, end)`.
    pub fn new(start: Vec3, end: Vec3) -> Self {
        Self {
            start,
            end,
            closed: false,
            complexity: 2,
        }
    }

    fn piece(&self) -> Piece {
        Piece::Segment {
            start: self.start,
            end: self.end,
        }
    }
}

impl Line for SegmentLine {
    fn evaluate(&self, t: f64) -> Option<Vec3> {
        self.piece().evaluate(t)
    }
    fn complexity(&self) -> usize {
        self.piece().complexity()
    }
    fn is_closed(&self) -> bool {
        self.closed
    }
    fn sampled_length(&self, sampling: usize) -> Option<f64> {
        self.piece().sampled_length(sampling)
    }
}

impl TangentLine for SegmentLine {
    fn tangent(&self, t: f64) -> Option<Vec3> {
        self.piece().tangent(t)
    }
}

/// A `ChFunction` of the class factory: the evaluator of its class. Operands are shared.
#[derive(Clone, Debug)]
pub enum ScalarLaw {
    /// ChFunctionConst.
    Const(ConstFunction),
    /// ChFunctionRamp.
    Ramp(RampFunction),
    /// ChFunctionSine.
    Sine(SineFunction),
    /// ChFunctionPoly.
    Poly(PolyFunction),
    /// ChFunctionPoly23.
    Poly23(Poly23Function),
    /// ChFunctionPoly345.
    Poly345(Poly345Function),
    /// ChFunctionCycloidal.
    Cycloidal(CycloidalFunction),
    /// ChFunctionConstAcc.
    ConstAcc(ConstAccFunction),
    /// ChFunctionConstJerk.
    ConstJerk(ConstantJerk),
    /// ChFunctionFillet3.
    Fillet3(Fillet3Function),
    /// ChFunctionSineStep.
    SineStep(SineStepFunction),
    /// ChFunctionBSpline.
    BSpline(BSpline),
    /// ChFunctionInterp.
    Interp(Interpolator),
    /// ChFunctionSetpoint.
    Setpoint(Setpoint),
    /// ChFunctionOperator, ChFunctionMirror or ChFunctionRepeat.
    Operator(OperatorFunction<SharedLaw>),
    /// ChFunctionDerivative.
    Derivative(Derivative<SharedLaw>),
    /// ChFunctionIntegral.
    Integral(LinkedIntegral<SharedLaw>),
}

impl ScalarLaw {
    /// The name of the class in the class factory.
    pub fn class(&self) -> &'static FunctionClass {
        let name = match self {
            Self::Const(_) => "ChFunctionConst",
            Self::Ramp(_) => "ChFunctionRamp",
            Self::Sine(_) => "ChFunctionSine",
            Self::Poly(_) => "ChFunctionPoly",
            Self::Poly23(_) => "ChFunctionPoly23",
            Self::Poly345(_) => "ChFunctionPoly345",
            Self::Cycloidal(_) => "ChFunctionCycloidal",
            Self::ConstAcc(_) => "ChFunctionConstAcc",
            Self::ConstJerk(_) => "ChFunctionConstJerk",
            Self::Fillet3(_) => "ChFunctionFillet3",
            Self::SineStep(_) => "ChFunctionSineStep",
            Self::BSpline(_) => "ChFunctionBSpline",
            Self::Interp(_) => "ChFunctionInterp",
            Self::Setpoint(_) => "ChFunctionSetpoint",
            Self::Operator(f) => match f.operator() {
                Operator::Mirror { .. } => "ChFunctionMirror",
                Operator::Repeat { .. } => "ChFunctionRepeat",
                _ => "ChFunctionOperator",
            },
            Self::Derivative(_) => "ChFunctionDerivative",
            Self::Integral(_) => "ChFunctionIntegral",
        };
        function_class(name).expect("every scalar law is in the class table")
    }

    /// `ArchiveOut`: the members in the order of [FunctionClass::members].
    pub(super) fn fields(&self) -> Result<Vec<Field>, String> {
        let reals = |v: &[f64]| v.iter().map(|x| Field::Real(*x)).collect::<Vec<_>>();
        Ok(match self {
            Self::Const(f) => reals(&[f.constant()]),
            Self::Ramp(f) => reals(&[f.start_val(), f.angular_coeff()]),
            Self::Sine(f) => reals(&[f.amplitude(), f.phase(), f.shift(), f.angular_rate()]),
            Self::Poly(f) => vec![Field::Reals(f.coefficients().to_vec())],
            Self::Poly23(f) => reals(&[f.amplitude(), f.start(), f.end()]),
            Self::Poly345(f) => reals(&[f.height(), f.width()]),
            Self::Cycloidal(f) => reals(&[f.height(), f.width()]),
            Self::ConstAcc(f) => reals(&[
                f.displacement(),
                f.duration(),
                f.second_acceleration_start(),
                f.first_acceleration_end(),
            ]),
            Self::ConstJerk(f) => {
                let [t, ta, tv, td, j1, j2] = f.times();
                let [speed, acceleration, deceleration] = f.reached();
                let mut out = reals(&f.boundary_conditions());
                out.extend(reals(&f.limits()));
                out.extend(reals(&[
                    ta,
                    tv,
                    td,
                    j1,
                    j2,
                    t,
                    acceleration,
                    deceleration,
                    speed,
                ]));
                out.push(Field::Int(f.sign()));
                out
            }
            Self::Fillet3(f) => reals(&[
                f.width(),
                f.start_val(),
                f.end_val(),
                f.start_der(),
                f.end_der(),
            ]),
            Self::SineStep(f) => {
                let (a, b) = (f.first_point(), f.second_point());
                vec![
                    Field::Vector2(a),
                    Field::Vector2(b),
                    Field::Vector2([b[0] - a[0], b[1] - a[1]]),
                ]
            }
            Self::BSpline(f) => {
                let last = i32::try_from(f.knots().len() - 1).map_err(|e| e.to_string())?;
                vec![
                    Field::Int(f.degree() as i32),
                    Field::Reals(f.control_points().to_vec()),
                    Field::Reals(f.knots().to_vec()),
                    Field::Int(last),
                ]
            }
            Self::Interp(f) => vec![
                Field::Table(f.table().to_vec()),
                Field::Bool(f.extrapolate()),
            ],
            Self::Setpoint(f) => reals(&f.held()),
            Self::Operator(f) => {
                let first = Field::Function(f.first_operand().clone());
                match f.operator() {
                    Operator::Mirror { axis } => vec![first, Field::Real(axis)],
                    Operator::Repeat {
                        start,
                        width,
                        shift,
                    } => vec![
                        first,
                        Field::Real(start),
                        Field::Real(width),
                        Field::Real(shift),
                    ],
                    op => vec![
                        first,
                        Field::Function(
                            f.second_operand()
                                .ok_or("a ChFunctionOperator has no second operand")?
                                .clone(),
                        ),
                        Field::Choice(
                            op.operation_type()
                                .ok_or("not an operation of ChFunctionOperator")?
                                as usize,
                        ),
                    ],
                }
            }
            Self::Derivative(f) => {
                vec![Field::Function(f.operand().clone()), Field::Int(f.order())]
            }
            Self::Integral(f) => {
                let t = f.table();
                vec![
                    Field::Function(f.integrand().clone()),
                    Field::Int(t.order()),
                    Field::Real(t.offset()),
                    Field::Real(t.start()),
                    Field::Real(t.end()),
                    Field::Unsigned(t.sample_count() as u32),
                ]
            }
        })
    }

    /// `ArchiveIn` with the `Setup` that follows it: the law of the class of `f` with the
    /// members of `f`. The checks are those of the setters of each evaluator.
    pub(super) fn from_fields(mut f: Fields) -> Result<Self, String> {
        let f = &mut f;
        let law = match f.class.name {
            "ChFunctionConst" => ConstFunction::new(f.real()?).map(Self::Const),
            "ChFunctionRamp" => {
                let [start, slope] = f.reals()?;
                RampFunction::new(start, slope).map(Self::Ramp)
            }
            "ChFunctionSine" => {
                let [amplitude, phase, shift, rate] = f.reals()?;
                let mut law = SineFunction::default();
                law.set_amplitude(amplitude)
                    .and_then(|()| law.set_phase(phase))
                    .and_then(|()| law.set_shift(shift))
                    .and_then(|()| law.set_angular_rate(rate))
                    .map(|()| Self::Sine(law))
            }
            "ChFunctionPoly" => PolyFunction::new(&f.list()?).map(Self::Poly),
            "ChFunctionPoly23" => {
                let [amplitude, start, end] = f.reals()?;
                Poly23Function::new(amplitude, start, end).map(Self::Poly23)
            }
            "ChFunctionPoly345" => {
                let [height, width] = f.reals()?;
                Poly345Function::new(height, width).map(Self::Poly345)
            }
            "ChFunctionCycloidal" => {
                let [height, width] = f.reals()?;
                CycloidalFunction::new(height, width).map(Self::Cycloidal)
            }
            "ChFunctionConstAcc" => {
                let [displacement, duration, second, first] = f.reals()?;
                ConstAccFunction::new(displacement, first, second, duration).map(Self::ConstAcc)
            }
            "ChFunctionConstJerk" => {
                let boundary = f.reals()?;
                let limits = f.reals()?;
                let [ta, tv, td, j1, j2, t, acceleration, deceleration, speed] = f.reals()?;
                ConstantJerk::from_stored(
                    f.int()?,
                    boundary,
                    limits,
                    [t, ta, tv, td, j1, j2],
                    [speed, acceleration, deceleration],
                )
                .map(Self::ConstJerk)
            }
            "ChFunctionFillet3" => {
                let [width, start, end, start_der, end_der] = f.reals()?;
                let mut law = Fillet3Function::default();
                law.set_width(width)
                    .and_then(|()| law.set_start_val(start))
                    .and_then(|()| law.set_end_val(end))
                    .and_then(|()| law.set_start_der(start_der))
                    .and_then(|()| law.set_end_der(end_der))
                    .map(|()| {
                        law.setup();
                        Self::Fillet3(law)
                    })
            }
            "ChFunctionSineStep" => {
                // m_dp is the difference of the points: computed, not taken.
                let (first, second) = (f.vector2()?, f.vector2()?);
                SineStepFunction::new(first, second).map(Self::SineStep)
            }
            "ChFunctionBSpline" => {
                let degree = f.int()?;
                let (controls, knots, last) = (f.list()?, f.list()?, f.int()?);
                usize::try_from(degree)
                    .ok()
                    .filter(|_| last as i64 == knots.len() as i64 - 1)
                    .and_then(|p| BSpline::new(p, controls, Some(knots)))
                    .map(Self::BSpline)
            }
            "ChFunctionInterp" => Interpolator::new(f.table()?, f.flag()?).map(Self::Interp),
            "ChFunctionSetpoint" => {
                let [value, velocity, acceleration] = f.reals()?;
                let mut law = Setpoint::default();
                law.set_with_derivatives(value, velocity, acceleration)
                    .then_some(Self::Setpoint(law))
            }
            "ChFunctionMirror" => {
                let (operand, axis) = (f.function()?, f.real()?);
                axis.is_finite().then(|| {
                    Self::Operator(OperatorFunction::new(
                        Operator::Mirror { axis },
                        operand,
                        None,
                    ))
                })
            }
            "ChFunctionRepeat" => {
                let operand = f.function()?;
                let [start, width, shift] = f.reals()?;
                [start, width, shift]
                    .iter()
                    .all(|x| x.is_finite())
                    .then(|| {
                        Self::Operator(OperatorFunction::new(
                            Operator::Repeat {
                                start,
                                width,
                                shift,
                            },
                            operand,
                            None,
                        ))
                    })
            }
            "ChFunctionOperator" => {
                let (first, second) = (f.function()?, f.function()?);
                Operator::from_operation_type(f.choice()? as u32)
                    .map(|op| Self::Operator(OperatorFunction::new(op, first, Some(second))))
            }
            "ChFunctionDerivative" => {
                let mut law = Derivative::new(f.function()?);
                law.set_order(f.int()?);
                Some(Self::Derivative(law))
            }
            "ChFunctionIntegral" => {
                let (integrand, order) = (f.function()?, f.int()?);
                let [offset, start, end] = f.reals()?;
                let samples = f.unsigned()?;
                LinkedIntegral::new(start, end, samples as usize, offset, integrand).map(|mut i| {
                    i.table_mut().set_order(order);
                    Self::Integral(i)
                })
            }
            _ => None,
        };
        law.ok_or_else(|| f.refused())
    }

    /// Value and three derivatives as the C++ class returns them.
    fn evaluate(&self, x: f64) -> Sample {
        match self {
            Self::Const(f) => f.sample(x),
            Self::Ramp(f) => f.sample(x),
            Self::Sine(f) => f.sample(x),
            Self::Poly(f) => f.sample(x),
            Self::Poly23(f) => f.sample(x),
            Self::Poly345(f) => f.sample(x),
            Self::Cycloidal(f) => f.sample(x),
            Self::ConstAcc(f) => f.sample(x),
            Self::ConstJerk(f) => f.sample(x),
            Self::Fillet3(f) => f.sample(x),
            Self::SineStep(f) => f.sample(x),
            Self::BSpline(f) => {
                std::array::from_fn(|order| f.evaluate(x, order).unwrap_or(f64::NAN))
            }
            Self::Interp(f) => f.sample(x),
            Self::Setpoint(f) => match f.sample(x) {
                Some([y, v, a]) => [y, v, a, 0.],
                None => [f64::NAN; 4],
            },
            Self::Operator(f) => f.sample(x),
            Self::Derivative(f) => f.sample(x),
            Self::Integral(f) => f.sample(x),
        }
    }

    /// Whether the class has its own derivatives: the others difference their value.
    fn analytic(&self) -> bool {
        !matches!(
            self,
            Self::Operator(_) | Self::Derivative(_) | Self::Integral(_)
        )
    }

    fn at(&self, x: f64, order: usize) -> f64 {
        match self {
            // Only the value is asked for: no derivative is differenced.
            Self::Interp(f) if order == 0 => f.get_val(x),
            Self::BSpline(f) => f.evaluate(x, order).unwrap_or(f64::NAN),
            Self::Operator(f) => f.derivative(x, order as i32),
            Self::Derivative(f) => f.derivative(x, order as i32),
            Self::Integral(f) => f.derivative(x, order as i32),
            f => f.evaluate(x)[order],
        }
    }
}

#[derive(Debug)]
struct Node {
    law: ScalarLaw,
    depth: usize,
    // Evaluations in one value and in one first derivative.
    value: u64,
    first: u64,
}

/// `std::shared_ptr<ChFunction>`: a law that several laws can hold. Copies share it.
#[derive(Clone, Debug)]
pub struct SharedLaw(Arc<Node>);

impl SharedLaw {
    /// Share a law. Refuses a graph deeper than [MAX_LAW_DEPTH] or with more than
    /// [MAX_WORK] evaluations in one sample.
    pub fn new(law: ScalarLaw) -> Result<Self, String> {
        let (value, depth) = match &law {
            ScalarLaw::Poly(f) => (f.order() as u64, 1),
            ScalarLaw::BSpline(f) => ((f.degree() as u64 + 1).pow(2), 1),
            ScalarLaw::Operator(f) => {
                let first = &f.first_operand().0;
                let second = f.second_operand().map(|s| &s.0);
                (
                    1 + first.value + second.map_or(0, |s| s.value),
                    1 + first.depth.max(second.map_or(0, |s| s.depth)),
                )
            }
            ScalarLaw::Derivative(f) => (1 + f.operand().0.first, 1 + f.operand().0.depth),
            ScalarLaw::Integral(f) => (1, 1 + f.integrand().0.depth),
            _ => (1, 1),
        };
        // A sample of a differenced law takes 1 + 2 + 4 + 8 values.
        let (first, sample) = if law.analytic() {
            (value, value)
        } else {
            (2 * value, 15 * value)
        };
        if depth > MAX_LAW_DEPTH {
            return Err(format!(
                "a graph of functions deeper than {MAX_LAW_DEPTH} levels"
            ));
        }
        if sample > MAX_WORK {
            return Err(format!(
                "a graph of functions with more than {MAX_WORK} evaluations in a sample"
            ));
        }
        Ok(Self(Arc::new(Node {
            law,
            depth,
            value,
            first,
        })))
    }

    /// The law.
    pub fn law(&self) -> &ScalarLaw {
        &self.0.law
    }

    /// Whether both share one object.
    pub fn shares(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    pub(super) fn address(&self) -> usize {
        Arc::as_ptr(&self.0) as usize
    }

    /// `GetVal`, `GetDer`, `GetDer2` and `GetDer3`; NaN where the law has no value.
    pub fn sample(&self, x: f64) -> Sample {
        self.0.law.evaluate(x)
    }

    /// Evaluations in one [SharedLaw::sample].
    pub(super) fn work(&self) -> u64 {
        if self.0.law.analytic() {
            self.0.value
        } else {
            15 * self.0.value
        }
    }
}

impl ScalarFunction for SharedLaw {
    fn value(&self, x: f64) -> f64 {
        self.0.law.at(x, 0)
    }
    fn first(&self, x: f64) -> f64 {
        self.0.law.at(x, 1)
    }
    fn second(&self, x: f64) -> f64 {
        self.0.law.at(x, 2)
    }
    fn third(&self, x: f64) -> f64 {
        self.0.law.at(x, 3)
    }
}

/// A `ChFunctionPosition` of the class factory.
#[derive(Clone, Debug)]
pub enum PositionLaw {
    /// ChFunctionPositionXYZFunctions: the laws of x, y and z.
    Xyz([SharedLaw; 3]),
    /// ChFunctionPositionLine on a ChLineSegment.
    Line {
        /// `GetLine()`.
        line: SegmentLine,
        /// `GetSpaceFunction()`: the line parameter over time.
        space: SharedLaw,
    },
    /// ChFunctionPositionSetpoint.
    Setpoint(PositionSetpoint),
}

const POSITION_MODES: [SetpointMode; 4] = [
    SetpointMode::ZeroOrderHold,
    SetpointMode::FirstOrderHold,
    SetpointMode::SecondOrderHold,
    SetpointMode::Override,
];
const ROTATION_MODES: [SetpointMode; 3] = [
    SetpointMode::ZeroOrderHold,
    SetpointMode::FirstOrderHold,
    SetpointMode::Override,
];

fn mode_index(modes: &[SetpointMode], mode: SetpointMode) -> Result<Field, String> {
    modes
        .iter()
        .position(|m| *m == mode)
        .map(Field::Choice)
        .ok_or_else(|| "the class has no such setpoint mode".into())
}

impl PositionLaw {
    /// The class of the law.
    pub fn class(&self) -> &'static FunctionClass {
        let name = match self {
            Self::Xyz(_) => "ChFunctionPositionXYZFunctions",
            Self::Line { .. } => "ChFunctionPositionLine",
            Self::Setpoint(_) => "ChFunctionPositionSetpoint",
        };
        function_class(name).expect("every position law is in the class table")
    }

    /// `ChFunctionPositionLine::GetLine()`; None for the other classes.
    pub fn line(&self) -> Option<&SegmentLine> {
        match self {
            Self::Line { line, .. } => Some(line),
            _ => None,
        }
    }

    /// `ChFunctionPositionLine::GetSpaceFunction()`; None for the other classes.
    pub fn space_function(&self) -> Option<&SharedLaw> {
        match self {
            Self::Line { space, .. } => Some(space),
            _ => None,
        }
    }

    /// `ChFunctionPosition::Update(t)`: empty in the base class, and none of the archived
    /// classes overrides it. A setpoint that follows a callback is
    /// [crate::setpoint::PositionSetpoint::set].
    pub fn update(&mut self, _t: f64) {}

    pub(super) fn fields(&self) -> Result<Vec<Field>, String> {
        Ok(match self {
            Self::Xyz(axes) => axes.iter().cloned().map(Field::Function).collect(),
            Self::Line { line, space } => vec![Field::Line(*line), Field::Function(space.clone())],
            Self::Setpoint(f) => {
                let (value, velocity, acceleration) = f.stored();
                vec![
                    mode_index(&POSITION_MODES, f.mode())?,
                    Field::Vector3(value),
                    Field::Vector3(velocity),
                    Field::Vector3(acceleration),
                ]
            }
        })
    }

    pub(super) fn from_fields(mut f: Fields) -> Result<Self, String> {
        match f.class.name {
            "ChFunctionPositionXYZFunctions" => {
                Ok(Self::Xyz([f.function()?, f.function()?, f.function()?]))
            }
            "ChFunctionPositionLine" => {
                let line = f.line()?;
                if !line.start.is_finite() || !line.end.is_finite() {
                    return Err(f.refused());
                }
                Ok(Self::Line {
                    line,
                    space: f.function()?,
                })
            }
            "ChFunctionPositionSetpoint" => {
                let mode = *POSITION_MODES.get(f.choice()?).ok_or_else(|| f.refused())?;
                let mut law = PositionSetpoint::default();
                (law.set_with_derivatives(f.vector3()?, f.vector3()?, f.vector3()?)
                    && law.set_mode(mode))
                .then_some(Self::Setpoint(law))
                .ok_or_else(|| f.refused())
            }
            _ => Err(f.refused()),
        }
    }

    pub(super) fn work(&self) -> u64 {
        match self {
            Self::Xyz(axes) => axes.iter().map(SharedLaw::work).sum(),
            Self::Line { space, .. } => space.work(),
            Self::Setpoint(_) => 1,
        }
    }

    /// `GetPos`, `GetLinVel` and `GetLinAcc`; None where the law has no value. With
    /// `compiled_quirks` a line and a setpoint give the compiled result
    /// ([PositionLine::with_compiled_quirks], [crate::setpoint::MotionSetpoint]).
    pub fn evaluate(&self, t: f64, compiled_quirks: bool) -> Option<PositionSample> {
        match self {
            Self::Xyz([x, y, z]) => {
                PositionXYZ::new(|t| x.sample(t), |t| y.sample(t), |t| z.sample(t)).evaluate(t)
            }
            Self::Line { line, space } => PositionLine::new(line, |t| space.sample(t))
                .with_compiled_quirks(compiled_quirks)
                .evaluate(t),
            Self::Setpoint(f) => {
                let mut f = *f;
                f.compiled_quirks = compiled_quirks;
                let (position, velocity, acceleration) = f.sample(t)?;
                Some(PositionSample {
                    position,
                    velocity,
                    acceleration,
                })
            }
        }
    }
}

/// A `ChFunctionRotation` of the class factory. The base class is abstract: a law is one
/// of its concrete classes.
#[derive(Clone, Debug)]
pub enum RotationLaw {
    /// ChFunctionRotationABCFunctions.
    Angles {
        /// `GetRotationRepresentation()`.
        representation: AngleSequence,
        /// The laws of the angles A, B and C, rad.
        angles: [SharedLaw; 3],
    },
    /// ChFunctionRotationAxis: a unit axis and the law of the angle, rad.
    Axis {
        /// `GetAxis()`.
        axis: Vec3,
        /// `GetFunctionAngle()`.
        angle: SharedLaw,
    },
    /// ChFunctionRotationBSpline.
    BSpline {
        /// The rotations, degree and knots.
        spline: RotationSpline,
        /// `GetSpaceFunction()`: the curve parameter over time.
        space: SharedLaw,
    },
    /// ChFunctionRotationSQUAD.
    Squad {
        /// The rotations and knots.
        squad: Squad,
        /// `GetSpaceFunction()`: the curve parameter over time.
        space: SharedLaw,
    },
    /// ChFunctionRotationSetpoint.
    Setpoint(RotationSetpoint),
}

// The entries of RotRepresentation that are angle sets, from its value 2.
const SEQUENCES: [AngleSequence; 4] = [
    AngleSequence::EulerZxz,
    AngleSequence::CardanZxy,
    AngleSequence::CardanZyx,
    AngleSequence::CardanXyz,
];

/// The rotations before SetClosed(true) appended the first `wrapped` ones.
fn unwrapped(mut rotations: Vec<Quat>, wrapped: usize, closed: bool) -> Option<Vec<Quat>> {
    if closed {
        let n = rotations.len().checked_sub(wrapped)?;
        if n < wrapped || rotations[..wrapped] != rotations[n..] {
            return None;
        }
        rotations.truncate(n);
    }
    Some(rotations)
}

impl RotationLaw {
    /// The class of the law.
    pub fn class(&self) -> &'static FunctionClass {
        let name = match self {
            Self::Angles { .. } => "ChFunctionRotationABCFunctions",
            Self::Axis { .. } => "ChFunctionRotationAxis",
            Self::BSpline { .. } => "ChFunctionRotationBSpline",
            Self::Squad { .. } => "ChFunctionRotationSQUAD",
            Self::Setpoint(_) => "ChFunctionRotationSetpoint",
        };
        function_class(name).expect("every rotation law is in the class table")
    }

    fn angle(&self, k: usize) -> Option<&SharedLaw> {
        match self {
            Self::Angles { angles, .. } => angles.get(k),
            _ => None,
        }
    }

    /// `ChFunctionRotationABCFunctions::GetFunctionAngleA()`; None for the other classes.
    pub fn function_angle_a(&self) -> Option<&SharedLaw> {
        self.angle(0)
    }

    /// `ChFunctionRotationABCFunctions::GetFunctionAngleB()`; None for the other classes.
    pub fn function_angle_b(&self) -> Option<&SharedLaw> {
        self.angle(1)
    }

    /// `ChFunctionRotationABCFunctions::GetFunctionAngleC()`; None for the other classes.
    pub fn function_angle_c(&self) -> Option<&SharedLaw> {
        self.angle(2)
    }

    /// `ChFunctionRotationABCFunctions::GetRotationRepresentation()`; None for the other
    /// classes.
    pub fn rotation_representation(&self) -> Option<AngleSequence> {
        match self {
            Self::Angles { representation, .. } => Some(*representation),
            _ => None,
        }
    }

    /// `ChFunctionRotationAxis::GetFunctionAngle()`; None for the other classes.
    pub fn function_angle(&self) -> Option<&SharedLaw> {
        match self {
            Self::Axis { angle, .. } => Some(angle),
            _ => None,
        }
    }

    /// `GetSpaceFunction()` of ChFunctionRotationBSpline and ChFunctionRotationSQUAD; None
    /// for the other classes.
    pub fn space_function(&self) -> Option<&SharedLaw> {
        match self {
            Self::BSpline { space, .. } | Self::Squad { space, .. } => Some(space),
            _ => None,
        }
    }

    /// `ChFunctionRotation::Update(t)`: empty in the base class, and none of the archived
    /// classes overrides it.
    pub fn update(&mut self, _t: f64) {}

    /// Whether the archive holds the whole law: it has no knots, so that only the uniform
    /// knots of the constructor come back.
    pub(super) fn uniform_knots(&self) -> bool {
        let rebuilt = |rotations: &[Quat], wrapped, closed, knots: &[f64], degree| {
            let plain = unwrapped(rotations.to_vec(), wrapped, closed)?;
            Some(match degree {
                Some(p) => RotationSpline::new(p, plain, None, closed)?.knots() == knots,
                None => Squad::new(plain, None, closed)?.knots() == knots,
            })
        };
        match self {
            Self::BSpline { spline: s, .. } => rebuilt(
                s.rotations(),
                s.order(),
                s.closed(),
                s.knots(),
                Some(s.order()),
            ),
            Self::Squad { squad: s, .. } => rebuilt(s.rotations(), 1, s.closed(), s.knots(), None),
            _ => Some(true),
        }
        .unwrap_or(false)
    }

    pub(super) fn fields(&self) -> Result<Vec<Field>, String> {
        let spline = |rotations: &[Quat], order: usize, space: &SharedLaw, closed| {
            vec![
                Field::Quaternions(rotations.to_vec()),
                Field::Int(order as i32),
                Field::Function(space.clone()),
                Field::Bool(closed),
            ]
        };
        Ok(match self {
            Self::Angles {
                representation,
                angles,
            } => {
                let set = SEQUENCES.iter().position(|s| s == representation);
                let mut out: Vec<_> = angles.iter().cloned().map(Field::Function).collect();
                out.push(Field::Choice(set.ok_or("not an angle set")? + 2));
                out
            }
            Self::Axis { axis, angle } => {
                vec![Field::Function(angle.clone()), Field::Vector3(*axis)]
            }
            Self::BSpline { spline: s, space } => {
                spline(s.rotations(), s.order(), space, s.closed())
            }
            Self::Squad { squad: s, space } => spline(s.rotations(), s.order(), space, s.closed()),
            Self::Setpoint(f) => {
                let (value, velocity, acceleration) = f.stored();
                vec![
                    mode_index(&ROTATION_MODES, f.mode())?,
                    Field::Quaternion(value),
                    Field::Vector3(velocity),
                    Field::Vector3(acceleration),
                ]
            }
        })
    }

    pub(super) fn from_fields(mut f: Fields) -> Result<Self, String> {
        match f.class.name {
            "ChFunctionRotationABCFunctions" => {
                let angles = [f.function()?, f.function()?, f.function()?];
                // ANGLE_AXIS, ROTATION_VECTOR and RODRIGUES are no angle sets.
                let set = f.choice()?.checked_sub(2).and_then(|k| SEQUENCES.get(k));
                Ok(Self::Angles {
                    representation: *set.ok_or_else(|| f.refused())?,
                    angles,
                })
            }
            "ChFunctionRotationAxis" => {
                let (angle, axis) = (f.function()?, f.vector3()?);
                RotationAxis::new(axis, functions::constant)
                    .map(|_| Self::Axis { axis, angle })
                    .ok_or_else(|| f.refused())
            }
            "ChFunctionRotationBSpline" | "ChFunctionRotationSQUAD" => {
                let (rotations, order) = (f.quaternions()?, f.int()?);
                let (space, closed) = (f.function()?, f.flag()?);
                if f.class.name == "ChFunctionRotationSQUAD" {
                    // The archived p is a number that no constructor sets.
                    unwrapped(rotations, 1, closed)
                        .and_then(|q| Squad::new(q, None, closed))
                        .map(|squad| Self::Squad { squad, space })
                } else {
                    usize::try_from(order)
                        .ok()
                        .and_then(|p| Some((p, unwrapped(rotations, p, closed)?)))
                        .and_then(|(p, q)| RotationSpline::new(p, q, None, closed))
                        .map(|spline| Self::BSpline { spline, space })
                }
                .ok_or_else(|| f.refused())
            }
            "ChFunctionRotationSetpoint" => {
                let mode = *ROTATION_MODES.get(f.choice()?).ok_or_else(|| f.refused())?;
                let mut law = RotationSetpoint::default();
                (law.set_with_derivatives(f.quaternion()?, f.vector3()?, f.vector3()?)
                    && law.set_mode(mode))
                .then_some(Self::Setpoint(law))
                .ok_or_else(|| f.refused())
            }
            _ => Err(f.refused()),
        }
    }

    pub(super) fn work(&self) -> u64 {
        match self {
            Self::Angles { angles, .. } => 3 * angles.iter().map(SharedLaw::work).sum::<u64>(),
            Self::Axis { angle, .. } => angle.work(),
            Self::BSpline { spline, space } => 3 * (space.work() + (spline.order() as u64).pow(2)),
            Self::Squad { space, .. } => 3 * space.work(),
            Self::Setpoint(_) => 1,
        }
    }

    /// `GetQuat`, `GetAngVel` and `GetAngAcc` (local); None where the law has no value.
    pub fn evaluate(&self, t: f64) -> Option<RotationSample> {
        match self {
            Self::Angles {
                representation,
                angles: [a, b, c],
            } => RotationAngles::new(
                *representation,
                |t| a.value(t),
                |t| b.value(t),
                |t| c.value(t),
            )
            .evaluate(t),
            Self::Axis { axis, angle } => {
                RotationAxis::new(*axis, |t| angle.sample(t))?.evaluate(t)
            }
            Self::BSpline { spline, space } => spline.evaluate_with(t, |t| space.value(t)),
            Self::Squad { squad, space } => squad.evaluate_with(t, |t| space.value(t)),
            Self::Setpoint(f) => {
                let (rotation, angular_velocity, angular_acceleration) = f.sample(t)?;
                Some(RotationSample {
                    rotation,
                    angular_velocity,
                    angular_acceleration,
                })
            }
        }
    }
}

/// A law of one of the three base classes.
#[derive(Clone, Debug)]
pub enum FunctionLaw {
    /// A `ChFunction`.
    Scalar(SharedLaw),
    /// A `ChFunctionPosition`.
    Position(PositionLaw),
    /// A `ChFunctionRotation`.
    Rotation(RotationLaw),
}

impl FunctionLaw {
    /// The class of the law.
    pub fn class(&self) -> &'static FunctionClass {
        match self {
            Self::Scalar(f) => f.law().class(),
            Self::Position(f) => f.class(),
            Self::Rotation(f) => f.class(),
        }
    }

    /// The base class of the law.
    pub fn family(&self) -> Family {
        self.class().family
    }

    /// The law that the member `name` of the archive holds, such as `m_space_fun` or
    /// `angleA`; None where the class has no such pointer.
    pub fn function(&self, name: &str) -> Option<SharedLaw> {
        let k = self.class().members().position(|m| m == name)?;
        match self.fields().ok()?.into_iter().nth(k)? {
            Field::Function(f) => Some(f),
            _ => None,
        }
    }

    /// The samples at `xs`, one after the other. Refuses more than [MAX_SAMPLES] of them,
    /// and more than [MAX_SAMPLE_WORK] evaluations.
    pub fn samples(&self, xs: &[f64], compiled_quirks: bool) -> Result<Vec<f64>, String> {
        if xs.len() > MAX_SAMPLES {
            return Err(format!("more than {MAX_SAMPLES} samples"));
        }
        if self.work().saturating_mul(xs.len() as u64) > MAX_SAMPLE_WORK {
            return Err(format!(
                "the samples take more than {MAX_SAMPLE_WORK} evaluations"
            ));
        }
        Ok(xs
            .iter()
            .flat_map(|x| self.sample(*x, compiled_quirks))
            .collect())
    }

    pub(super) fn fields(&self) -> Result<Vec<Field>, String> {
        match self {
            Self::Scalar(f) => f.law().fields(),
            Self::Position(f) => f.fields(),
            Self::Rotation(f) => f.fields(),
        }
    }

    /// Evaluations of laws in one [FunctionLaw::sample].
    pub fn work(&self) -> u64 {
        match self {
            Self::Scalar(f) => f.work(),
            Self::Position(f) => f.work(),
            Self::Rotation(f) => f.work(),
        }
    }

    /// The law at `x`: value and three derivatives of a ChFunction, position, velocity and
    /// acceleration (x, y, z each) of a ChFunctionPosition, quaternion, angular velocity
    /// and angular acceleration of a ChFunctionRotation. NaN where it has no value. See
    /// [PositionLaw::evaluate] for `compiled_quirks`.
    pub fn sample(&self, x: f64, compiled_quirks: bool) -> Vec<f64> {
        let flat = |v: [Vec3; 3]| v.iter().flat_map(|v| [v.x, v.y, v.z]).collect();
        match self {
            Self::Scalar(f) => f.sample(x).to_vec(),
            Self::Position(f) => match f.evaluate(x, compiled_quirks) {
                Some(s) => flat([s.position, s.velocity, s.acceleration]),
                None => vec![f64::NAN; 9],
            },
            Self::Rotation(f) => match f.evaluate(x) {
                Some(s) => {
                    let (q, w, a) = (s.rotation, s.angular_velocity, s.angular_acceleration);
                    vec![q.w, q.x, q.y, q.z, w.x, w.y, w.z, a.x, a.y, a.z]
                }
                None => vec![f64::NAN; 10],
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::class_table::OPERATIONS;
    use super::*;

    #[test]
    fn the_operations_of_the_table_are_those_of_the_operator() {
        let tags = super::super::OPERATORS;
        assert_eq!(OPERATIONS.len(), tags.len());
        for (name, k) in OPERATIONS {
            let op = Operator::from_operation_type(*k as u32).unwrap();
            assert_eq!(tags.iter().find(|t| t.1 == op).unwrap().0, *name);
        }
    }
}
