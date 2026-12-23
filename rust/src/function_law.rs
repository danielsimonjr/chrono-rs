// Copyright (c) 2014, 2024 projectchrono.org. BSD license, see LICENSE.
//! Parameter-holding scalar functions with the getters, setters and defaults
//! of the C++ classes in `src/chrono/functions`. Each type keeps the values
//! that its C++ class stores and samples through the one formula of
//! [crate::functions] or [crate::motion_profile]. Setters that the C++ class
//! guards with an exception return `None` and leave the value unchanged.

use crate::functions::{self, Sample};
use crate::motion_profile;
use std::f64::consts::TAU;

/// ChFunction::Type: the runtime type of every scalar function class.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FunctionType {
    BSpline,
    Constant,
    ConstAcc,
    ConstJerk,
    Custom,
    Cycloidal,
    Derivative,
    Fillet3,
    Integral,
    Interp,
    Lambda,
    Mirror,
    Operator,
    Poly,
    Poly23,
    Poly345,
    Ramp,
    Repeat,
    Sequence,
    Sine,
    SineStep,
}

impl FunctionType {
    /// The values in the order of the C++ declaration, so that `ALL[i]` has
    /// the C++ integer value `i`.
    pub const ALL: [Self; 21] = [
        Self::BSpline,
        Self::Constant,
        Self::ConstAcc,
        Self::ConstJerk,
        Self::Custom,
        Self::Cycloidal,
        Self::Derivative,
        Self::Fillet3,
        Self::Integral,
        Self::Interp,
        Self::Lambda,
        Self::Mirror,
        Self::Operator,
        Self::Poly,
        Self::Poly23,
        Self::Poly345,
        Self::Ramp,
        Self::Repeat,
        Self::Sequence,
        Self::Sine,
        Self::SineStep,
    ];

    /// The C++ integer value of the enumerator.
    pub fn index(self) -> u32 {
        Self::ALL.iter().position(|&t| t == self).unwrap_or(0) as u32
    }

    /// The enumerator with the C++ integer value, or None above 20.
    pub fn from_index(index: u32) -> Option<Self> {
        Self::ALL.get(index as usize).copied()
    }

    /// The C++ enumerator name, such as `SINE_STEP`.
    pub fn name(self) -> &'static str {
        match self {
            Self::BSpline => "BSPLINE",
            Self::Constant => "CONSTANT",
            Self::ConstAcc => "CONSTACC",
            Self::ConstJerk => "CONSTJERK",
            Self::Custom => "CUSTOM",
            Self::Cycloidal => "CYCLOIDAL",
            Self::Derivative => "DERIVATIVE",
            Self::Fillet3 => "FILLET3",
            Self::Integral => "INTEGRAL",
            Self::Interp => "INTERP",
            Self::Lambda => "LAMBDA",
            Self::Mirror => "MIRROR",
            Self::Operator => "OPERATOR",
            Self::Poly => "POLY",
            Self::Poly23 => "POLY23",
            Self::Poly345 => "POLY345",
            Self::Ramp => "RAMP",
            Self::Repeat => "REPEAT",
            Self::Sequence => "SEQUENCE",
            Self::Sine => "SINE",
            Self::SineStep => "SINE_STEP",
        }
    }
}

fn finite(values: &[f64]) -> bool {
    values.iter().all(|v| v.is_finite())
}

/// ChFunctionConst: `y = constant`. The default constant is 0.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConstFunction {
    constant: f64,
}

impl ConstFunction {
    pub fn new(constant: f64) -> Option<Self> {
        finite(&[constant]).then_some(Self { constant })
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Constant
    }
    pub fn constant(&self) -> f64 {
        self.constant
    }
    pub fn set_constant(&mut self, constant: f64) -> Option<()> {
        finite(&[constant]).then(|| self.constant = constant)
    }
    pub fn sample(&self, x: f64) -> Sample {
        if !x.is_finite() {
            return [f64::NAN; 4];
        }
        functions::constant(self.constant)
    }
}

/// ChFunctionRamp: `y = start_val + angular_coeff * x`. Defaults 0 and 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RampFunction {
    start_val: f64,
    angular_coeff: f64,
}

impl Default for RampFunction {
    fn default() -> Self {
        Self {
            start_val: 0.,
            angular_coeff: 1.,
        }
    }
}

impl RampFunction {
    pub fn new(start_val: f64, angular_coeff: f64) -> Option<Self> {
        finite(&[start_val, angular_coeff]).then_some(Self {
            start_val,
            angular_coeff,
        })
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Ramp
    }
    pub fn start_val(&self) -> f64 {
        self.start_val
    }
    pub fn set_start_val(&mut self, y0: f64) -> Option<()> {
        finite(&[y0]).then(|| self.start_val = y0)
    }
    pub fn angular_coeff(&self) -> f64 {
        self.angular_coeff
    }
    pub fn set_angular_coeff(&mut self, slope: f64) -> Option<()> {
        finite(&[slope]).then(|| self.angular_coeff = slope)
    }
    pub fn sample(&self, x: f64) -> Sample {
        functions::ramp(x, self.start_val, self.angular_coeff)
    }
}

/// ChFunctionSine: `y = amplitude sin(angular_rate x + phase) + shift`.
/// The rate is in rad per unit of x; the frequency is `rate / 2 pi` in Hz.
/// The default has amplitude 1 and rate, phase and shift 0, as in C++.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SineFunction {
    amplitude: f64,
    angular_rate: f64,
    phase: f64,
    shift: f64,
}

impl Default for SineFunction {
    fn default() -> Self {
        Self {
            amplitude: 1.,
            angular_rate: 0.,
            phase: 0.,
            shift: 0.,
        }
    }
}

impl SineFunction {
    /// Amplitude, frequency in Hz, phase in rad and shift.
    pub fn new(amplitude: f64, frequency: f64, phase: f64, shift: f64) -> Option<Self> {
        let rate = TAU * frequency;
        finite(&[amplitude, rate, phase, shift]).then_some(Self {
            amplitude,
            angular_rate: rate,
            phase,
            shift,
        })
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Sine
    }
    pub fn amplitude(&self) -> f64 {
        self.amplitude
    }
    pub fn set_amplitude(&mut self, amplitude: f64) -> Option<()> {
        finite(&[amplitude]).then(|| self.amplitude = amplitude)
    }
    /// Frequency in Hz.
    pub fn frequency(&self) -> f64 {
        self.angular_rate / TAU
    }
    /// Store `2 pi frequency` as the angular rate, as C++ does.
    pub fn set_frequency(&mut self, frequency: f64) -> Option<()> {
        let rate = TAU * frequency;
        finite(&[rate]).then(|| self.angular_rate = rate)
    }
    /// Angular rate in rad per unit of x.
    pub fn angular_rate(&self) -> f64 {
        self.angular_rate
    }
    pub fn set_angular_rate(&mut self, rate: f64) -> Option<()> {
        finite(&[rate]).then(|| self.angular_rate = rate)
    }
    /// Phase in rad.
    pub fn phase(&self) -> f64 {
        self.phase
    }
    pub fn set_phase(&mut self, phase: f64) -> Option<()> {
        finite(&[phase]).then(|| self.phase = phase)
    }
    pub fn shift(&self) -> f64 {
        self.shift
    }
    pub fn set_shift(&mut self, shift: f64) -> Option<()> {
        finite(&[shift]).then(|| self.shift = shift)
    }
    pub fn sample(&self, x: f64) -> Sample {
        functions::sine_rate(x, self.amplitude, self.angular_rate, self.phase, self.shift)
    }
}

/// Largest coefficient count of a [PolyFunction].
pub const MAX_POLY_COEFFICIENTS: usize = 1_000_000;

/// ChFunctionPoly: coefficients in ascending powers. The default is `{0}`.
/// Samples follow the C++ power sums, with jerk as a forward difference.
#[derive(Clone, Debug, PartialEq)]
pub struct PolyFunction {
    coefficients: Vec<f64>,
}

impl Default for PolyFunction {
    fn default() -> Self {
        Self {
            coefficients: vec![0.],
        }
    }
}

impl PolyFunction {
    pub fn new(coefficients: &[f64]) -> Option<Self> {
        let mut poly = Self::default();
        poly.set_coefficients(coefficients)?;
        Some(poly)
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Poly
    }
    /// Reject an empty list, as C++ throws, and non-finite values.
    pub fn set_coefficients(&mut self, coefficients: &[f64]) -> Option<()> {
        (!coefficients.is_empty()
            && coefficients.len() <= MAX_POLY_COEFFICIENTS
            && finite(coefficients))
        .then(|| self.coefficients = coefficients.to_vec())
    }
    pub fn coefficients(&self) -> &[f64] {
        &self.coefficients
    }
    /// The number of coefficients.
    pub fn order(&self) -> usize {
        self.coefficients.len()
    }
    /// The order minus one.
    pub fn degree(&self) -> usize {
        self.coefficients.len() - 1
    }
    pub fn sample(&self, x: f64) -> Sample {
        functions::chrono_polynomial(x, &self.coefficients)
    }
}

/// ChFunctionPoly23: cubic rise of `amplitude` from `start` to `end`.
/// Defaults: amplitude 1, start 0, end 1. C++ accepts any order of the
/// arguments; a sample with `end <= start` is four NaNs here, where the C++
/// class divides by a zero or negative width.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Poly23Function {
    amplitude: f64,
    start: f64,
    end: f64,
}

impl Default for Poly23Function {
    fn default() -> Self {
        Self {
            amplitude: 1.,
            start: 0.,
            end: 1.,
        }
    }
}

impl Poly23Function {
    pub fn new(amplitude: f64, start: f64, end: f64) -> Option<Self> {
        finite(&[amplitude, start, end]).then_some(Self {
            amplitude,
            start,
            end,
        })
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Poly23
    }
    pub fn start(&self) -> f64 {
        self.start
    }
    pub fn set_start_arg(&mut self, start: f64) -> Option<()> {
        finite(&[start]).then(|| self.start = start)
    }
    pub fn end(&self) -> f64 {
        self.end
    }
    pub fn set_end_arg(&mut self, end: f64) -> Option<()> {
        finite(&[end]).then(|| self.end = end)
    }
    pub fn amplitude(&self) -> f64 {
        self.amplitude
    }
    pub fn set_amplitude(&mut self, amplitude: f64) -> Option<()> {
        finite(&[amplitude]).then(|| self.amplitude = amplitude)
    }
    pub fn coefficients(&self) -> functions::MotionCoefficients {
        functions::MotionCoefficients::POLY23
    }
    pub fn sample(&self, x: f64) -> Sample {
        functions::poly23(x, self.amplitude, self.start, self.end)
    }
}

macro_rules! height_width {
    ($(#[$doc:meta])* $name:ident, $kind:ident, $law:path) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub struct $name {
            height: f64,
            width: f64,
        }

        impl Default for $name {
            fn default() -> Self {
                Self { height: 1., width: 1. }
            }
        }

        impl $name {
            /// Reject a width that is not positive, as C++ throws.
            pub fn new(height: f64, width: f64) -> Option<Self> {
                (finite(&[height, width]) && width > 0.).then_some(Self { height, width })
            }
            pub fn function_type(&self) -> FunctionType {
                FunctionType::$kind
            }
            pub fn width(&self) -> f64 {
                self.width
            }
            pub fn set_width(&mut self, width: f64) -> Option<()> {
                (width.is_finite() && width > 0.).then(|| self.width = width)
            }
            pub fn height(&self) -> f64 {
                self.height
            }
            pub fn set_height(&mut self, height: f64) -> Option<()> {
                finite(&[height]).then(|| self.height = height)
            }
            pub fn sample(&self, x: f64) -> Sample {
                $law(x, self.height, self.width)
            }
        }
    };
}

height_width!(
    /// ChFunctionPoly345: quintic rise of `height` over `width`. Defaults 1, 1.
    Poly345Function,
    Poly345,
    functions::poly345
);
height_width!(
    /// ChFunctionCycloidal: cycloidal rise of `height` over `width`. Defaults 1, 1.
    CycloidalFunction,
    Cycloidal,
    functions::cycloidal
);

impl Poly345Function {
    pub fn coefficients(&self) -> functions::MotionCoefficients {
        functions::MotionCoefficients::POLY345
    }
}

/// ChFunctionConstAcc: two constant-acceleration ramps. The ends of the
/// ramps are fractions of the duration. Defaults: displacement 1, both
/// fractions 0.5, duration 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConstAccFunction {
    displacement: f64,
    accel1_end: f64,
    accel2_start: f64,
    duration: f64,
}

impl Default for ConstAccFunction {
    fn default() -> Self {
        Self {
            displacement: 1.,
            accel1_end: 0.5,
            accel2_start: 0.5,
            duration: 1.,
        }
    }
}

impl ConstAccFunction {
    /// Validate as the C++ constructor: duration, then both fractions.
    pub fn new(
        displacement: f64,
        accel1_end: f64,
        accel2_start: f64,
        duration: f64,
    ) -> Option<Self> {
        let mut f = Self::default();
        f.set_displacement(displacement)?;
        f.set_duration(duration)?;
        f.set_acceleration_points(accel1_end, accel2_start)?;
        Some(f)
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::ConstAcc
    }
    /// Reject a duration that is not positive. The C++ message asks for a
    /// positive duration but only a negative one throws.
    pub fn set_duration(&mut self, duration: f64) -> Option<()> {
        (duration.is_finite() && duration > 0.).then(|| self.duration = duration)
    }
    /// SetDuration as compiled (ChFunctionConstAcc.cpp:108): only a
    /// negative duration throws, so zero is accepted against the message
    /// "Duration should be greater than 0". A sample then gives four NaNs.
    pub fn set_duration_compiled(&mut self, duration: f64) -> Option<()> {
        (duration.is_finite() && duration >= 0.).then(|| self.duration = duration)
    }
    /// A fraction in `[0, 1]`; a value after the second ramp start is
    /// clamped to it, as in C++.
    pub fn set_first_acceleration_end(&mut self, fraction: f64) -> Option<()> {
        (0.0..=1.0)
            .contains(&fraction)
            .then(|| self.accel1_end = fraction.min(self.accel2_start))
    }
    /// A fraction in `[0, 1]`; a value before the first ramp end is clamped
    /// to it, as in C++.
    pub fn set_second_acceleration_start(&mut self, fraction: f64) -> Option<()> {
        (0.0..=1.0)
            .contains(&fraction)
            .then(|| self.accel2_start = fraction.max(self.accel1_end))
    }
    pub fn set_displacement(&mut self, displacement: f64) -> Option<()> {
        finite(&[displacement]).then(|| self.displacement = displacement)
    }
    /// Both fractions in `[0, 1]` with `accel1_end <= accel2_start`.
    pub fn set_acceleration_points(&mut self, accel1_end: f64, accel2_start: f64) -> Option<()> {
        if !(accel1_end <= accel2_start
            && (0.0..=1.0).contains(&accel1_end)
            && (0.0..=1.0).contains(&accel2_start))
        {
            return None;
        }
        self.accel1_end = accel1_end;
        self.accel2_start = accel2_start;
        Some(())
    }
    pub fn duration(&self) -> f64 {
        self.duration
    }
    pub fn first_acceleration_end(&self) -> f64 {
        self.accel1_end
    }
    pub fn second_acceleration_start(&self) -> f64 {
        self.accel2_start
    }
    pub fn displacement(&self) -> f64 {
        self.displacement
    }
    /// The acceleration and speed factors; None when a ramp has zero length.
    pub fn coefficients(&self) -> Option<functions::MotionCoefficients> {
        functions::MotionCoefficients::const_acc(self.accel1_end, self.accel2_start, self.duration)
    }
    /// Four NaNs when the first ramp has zero length, where C++ multiplies
    /// an infinite acceleration by zero.
    pub fn sample(&self, x: f64) -> Sample {
        motion_profile::const_acc(
            x,
            self.displacement,
            self.accel1_end,
            self.accel2_start,
            self.duration,
        )
    }
}

/// ChFunctionFillet3: cubic between two values and slopes over `width`.
/// As in C++, the setters change the stored ends but the cubic changes only
/// at [Fillet3Function::setup]. Defaults: width 1, all ends and the cubic 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fillet3Function {
    width: f64,
    start_val: f64,
    end_val: f64,
    start_der: f64,
    end_der: f64,
    coefficients: [f64; 4],
}

impl Default for Fillet3Function {
    fn default() -> Self {
        Self {
            width: 1.,
            start_val: 0.,
            end_val: 0.,
            start_der: 0.,
            end_der: 0.,
            coefficients: [0.; 4],
        }
    }
}

impl Fillet3Function {
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Fillet3
    }
    /// Reject a width that is not positive. C++ rejects only a negative
    /// width; a zero width makes its Setup solve a singular system.
    pub fn set_width(&mut self, width: f64) -> Option<()> {
        (width.is_finite() && width > 0.).then(|| self.width = width)
    }
    /// SetWidth as compiled (ChFunctionFillet3.cpp:74): only a negative
    /// width throws. With a zero width a sample is the start value at and
    /// below zero and the end value above it; the cubic is not finite.
    pub fn set_width_compiled(&mut self, width: f64) -> Option<()> {
        (width.is_finite() && width >= 0.).then(|| self.width = width)
    }
    pub fn width(&self) -> f64 {
        self.width
    }
    /// Solve the cubic for the current ends.
    pub fn setup(&mut self) {
        self.coefficients = motion_profile::fillet3_coefficients(
            self.width,
            self.start_val,
            self.end_val,
            self.start_der,
            self.end_der,
        );
    }
    pub fn set_start_val(&mut self, value: f64) -> Option<()> {
        finite(&[value]).then(|| self.start_val = value)
    }
    pub fn set_end_val(&mut self, value: f64) -> Option<()> {
        finite(&[value]).then(|| self.end_val = value)
    }
    pub fn set_start_der(&mut self, slope: f64) -> Option<()> {
        finite(&[slope]).then(|| self.start_der = slope)
    }
    pub fn set_end_der(&mut self, slope: f64) -> Option<()> {
        finite(&[slope]).then(|| self.end_der = slope)
    }
    pub fn start_val(&self) -> f64 {
        self.start_val
    }
    pub fn end_val(&self) -> f64 {
        self.end_val
    }
    pub fn start_der(&self) -> f64 {
        self.start_der
    }
    pub fn end_der(&self) -> f64 {
        self.end_der
    }
    /// The cubic `[c1, c2, c3, c4]` of the last setup.
    pub fn cubic(&self) -> [f64; 4] {
        self.coefficients
    }
    pub fn sample(&self, x: f64) -> Sample {
        if !x.is_finite() {
            return [f64::NAN; 4];
        }
        motion_profile::fillet3_eval(
            x,
            self.width,
            self.start_val,
            self.end_val,
            self.coefficients,
        )
    }
}

/// ChFunctionSineStep: cycloidal step from point `p1` to point `p2`. The
/// abscissas must differ; C++ checks this only with an assert. A second
/// point before the first gives four NaNs in a sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SineStepFunction {
    p1: [f64; 2],
    p2: [f64; 2],
}

impl SineStepFunction {
    pub fn new(p1: [f64; 2], p2: [f64; 2]) -> Option<Self> {
        (finite(&[p1[0], p1[1], p2[0], p2[1]]) && p1[0] != p2[0]).then_some(Self { p1, p2 })
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::SineStep
    }
    pub fn set_first_point(&mut self, p1: [f64; 2]) -> Option<()> {
        *self = Self::new(p1, self.p2)?;
        Some(())
    }
    pub fn set_second_point(&mut self, p2: [f64; 2]) -> Option<()> {
        *self = Self::new(self.p1, p2)?;
        Some(())
    }
    pub fn first_point(&self) -> [f64; 2] {
        self.p1
    }
    pub fn second_point(&self) -> [f64; 2] {
        self.p2
    }
    pub fn sample(&self, x: f64) -> Sample {
        functions::sine_step(x, self.p1[0], self.p1[1], self.p2[0], self.p2[1])
    }
}

/// ChFunctionLambda: a scalar closure. Derivatives are the nested forward
/// differences of ChFunction. The default holds no closure: its samples are
/// four NaNs, where the C++ class calls an empty `std::function` and throws.
#[derive(Clone, Debug)]
pub struct LambdaFunction<F> {
    function: Option<F>,
}

impl<F> Default for LambdaFunction<F> {
    fn default() -> Self {
        Self { function: None }
    }
}

impl<F: Fn(f64) -> f64> LambdaFunction<F> {
    pub fn new(function: F) -> Self {
        Self {
            function: Some(function),
        }
    }
    pub fn function_type(&self) -> FunctionType {
        FunctionType::Lambda
    }
    pub fn set_function(&mut self, function: F) {
        self.function = Some(function);
    }
    pub fn function(&self) -> Option<&F> {
        self.function.as_ref()
    }
    pub fn sample(&self, x: f64) -> Sample {
        match &self.function {
            Some(f) => functions::sample(f, x),
            None => [f64::NAN; 4],
        }
    }
}

// The laws as ChFunction operands: analytic derivatives where C++ has them.
macro_rules! scalar_function {
    ($($name:ident),*) => {$(
        impl functions::ScalarFunction for $name {
            fn value(&self, x: f64) -> f64 {
                self.sample(x)[0]
            }
            fn first(&self, x: f64) -> f64 {
                self.sample(x)[1]
            }
            fn second(&self, x: f64) -> f64 {
                self.sample(x)[2]
            }
            fn third(&self, x: f64) -> f64 {
                self.sample(x)[3]
            }
        }
    )*};
}

scalar_function!(
    ConstFunction,
    RampFunction,
    SineFunction,
    PolyFunction,
    Poly23Function,
    Poly345Function,
    CycloidalFunction,
    ConstAccFunction,
    Fillet3Function,
    SineStepFunction
);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn type_values_follow_the_declaration() {
        for (i, t) in FunctionType::ALL.iter().enumerate() {
            assert_eq!(t.index(), i as u32);
            assert_eq!(FunctionType::from_index(i as u32), Some(*t));
        }
        assert_eq!(FunctionType::from_index(21), None);
        assert_eq!(FunctionType::SineStep.name(), "SINE_STEP");
    }

    #[test]
    fn rejected_setters_keep_the_state() {
        let mut f = ConstAccFunction::default();
        assert!(f.set_acceleration_points(0.7, 0.3).is_none());
        assert!(f.set_duration(0.).is_none());
        assert!(f.set_first_acceleration_end(1.5).is_none());
        assert_eq!(f, ConstAccFunction::default());
        f.set_first_acceleration_end(0.8).unwrap();
        assert_eq!(f.first_acceleration_end(), 0.5);
        let mut s = SineStepFunction::new([0., 0.], [1., 1.]).unwrap();
        assert!(s.set_second_point([0., 2.]).is_none());
        assert_eq!(s.second_point(), [1., 1.]);
        let mut p = PolyFunction::default();
        assert!(p.set_coefficients(&[]).is_none());
        assert_eq!(p.coefficients(), &[0.]);
        let mut c = CycloidalFunction::default();
        assert!(c.set_width(0.).is_none());
        assert_eq!(c.width(), 1.);
    }

    #[test]
    fn fillet_keeps_the_cubic_until_setup() {
        let mut f = Fillet3Function::default();
        f.set_end_val(2.).unwrap();
        assert_eq!(f.sample(0.5), [0.; 4]);
        f.setup();
        assert_eq!(f.sample(0.5)[0], 1.);
    }
}
