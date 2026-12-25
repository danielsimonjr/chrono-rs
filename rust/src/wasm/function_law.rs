//! ChFunction classes with their getters and setters. Laws live in a small
//! registry; operators refer to other laws of the registry by handle and
//! read them at each sample, like the shared operands of C++.
use super::geometry::DATA;
use crate::{
    constant_jerk::ConstantJerk,
    function_law::{
        ConstAccFunction, ConstFunction, CycloidalFunction, Fillet3Function, FunctionType,
        Poly23Function, Poly345Function, PolyFunction, RampFunction, SineFunction,
        SineStepFunction,
    },
    function_operator::Operator,
    functions::{self, Interpolator, Sample},
};
use std::cell::{Cell, RefCell};

/// Most laws in one instance.
const MAX_LAWS: usize = 256;
/// Most coefficients and table points of all laws together (16 MiB).
const MAX_VALUES: usize = 1_000_000;
/// Deepest chain of operands that a sample follows.
const MAX_DEPTH: usize = 32;
/// Most operand reads in one sample. An operator that reads the same law
/// as both operands doubles the work at each level, so the depth limit
/// alone allows 2^32 reads; past this budget a read gives NaN.
const MAX_EVALUATIONS: usize = 1_000_000;

#[derive(Clone)]
enum Law {
    Const(ConstFunction),
    Ramp(RampFunction),
    Sine(SineFunction),
    Poly(PolyFunction),
    Poly23(Poly23Function),
    Poly345(Poly345Function),
    Cycloidal(CycloidalFunction),
    ConstAcc(ConstAccFunction),
    Fillet3(Fillet3Function),
    SineStep(SineStepFunction),
    Interp(Interpolator),
    ConstJerk(ConstantJerk),
    // Operands are handles; None is the zero constant of the C++ default.
    Operator {
        operator: Operator,
        first: Option<usize>,
        second: Option<usize>,
    },
}

impl Law {
    fn size(&self) -> usize {
        match self {
            Law::Poly(p) => p.order(),
            Law::Interp(t) => 2 * t.table().len(),
            _ => 0,
        }
    }

    fn function_type(&self) -> FunctionType {
        match self {
            Law::Const(f) => f.function_type(),
            Law::Ramp(f) => f.function_type(),
            Law::Sine(f) => f.function_type(),
            Law::Poly(f) => f.function_type(),
            Law::Poly23(f) => f.function_type(),
            Law::Poly345(f) => f.function_type(),
            Law::Cycloidal(f) => f.function_type(),
            Law::ConstAcc(f) => f.function_type(),
            Law::Fillet3(f) => f.function_type(),
            Law::SineStep(f) => f.function_type(),
            Law::Interp(f) => f.function_type(),
            Law::ConstJerk(f) => f.function_type(),
            Law::Operator { operator, .. } => operator.function_type(),
        }
    }
}

thread_local! {
    static LAWS: RefCell<Vec<Law>> = const { RefCell::new(Vec::new()) };
    static EVALUATIONS: Cell<usize> = const { Cell::new(0) };
}

fn used(laws: &[Law]) -> usize {
    laws.iter().map(Law::size).sum()
}

fn with_law<T>(handle: u32, f: impl FnOnce(&mut Law) -> Option<T>) -> Option<T> {
    LAWS.with_borrow_mut(|laws| laws.get_mut((handle as usize).checked_sub(1)?).and_then(f))
}

/// Create a law with the defaults of the C++ class whose ChFunction::Type
/// value is `kind`: CONSTANT, RAMP, SINE, POLY, POLY23, POLY345, CYCLOIDAL,
/// CONSTACC, FILLET3, INTERP, CONSTJERK, MIRROR, REPEAT or OPERATOR. Returns
/// the handle, or 0 for another kind or a full registry.
#[no_mangle]
pub extern "C" fn function_law_create(kind: u32) -> u32 {
    let law = match FunctionType::from_index(kind) {
        Some(FunctionType::Constant) => Law::Const(ConstFunction::default()),
        Some(FunctionType::Ramp) => Law::Ramp(RampFunction::default()),
        Some(FunctionType::Sine) => Law::Sine(SineFunction::default()),
        Some(FunctionType::Poly) => Law::Poly(PolyFunction::default()),
        Some(FunctionType::Poly23) => Law::Poly23(Poly23Function::default()),
        Some(FunctionType::Poly345) => Law::Poly345(Poly345Function::default()),
        Some(FunctionType::Cycloidal) => Law::Cycloidal(CycloidalFunction::default()),
        Some(FunctionType::ConstAcc) => Law::ConstAcc(ConstAccFunction::default()),
        Some(FunctionType::Fillet3) => Law::Fillet3(Fillet3Function::default()),
        Some(FunctionType::Interp) => Law::Interp(Interpolator::default()),
        Some(FunctionType::ConstJerk) => Law::ConstJerk(ConstantJerk::default()),
        Some(t @ (FunctionType::Mirror | FunctionType::Repeat | FunctionType::Operator)) => {
            Law::Operator {
                operator: match t {
                    FunctionType::Mirror => Operator::MIRROR_DEFAULT,
                    FunctionType::Repeat => Operator::REPEAT_DEFAULT,
                    _ => Operator::Add,
                },
                first: None,
                second: None,
            }
        }
        _ => return 0,
    };
    push(law)
}

fn push(law: Law) -> u32 {
    LAWS.with_borrow_mut(|laws| {
        if laws.len() >= MAX_LAWS {
            return 0;
        }
        laws.push(law);
        laws.len() as u32
    })
}

/// ChFunctionSineStep from two points with different abscissas.
#[no_mangle]
pub extern "C" fn function_law_sine_step(x1: f64, y1: f64, x2: f64, y2: f64) -> u32 {
    match SineStepFunction::new([x1, y1], [x2, y2]) {
        Some(f) => push(Law::SineStep(f)),
        None => 0,
    }
}

/// Remove every law.
#[no_mangle]
pub extern "C" fn function_law_clear() {
    LAWS.with_borrow_mut(Vec::clear);
}

/// GetType as the C++ integer value, or u32::MAX for an unknown handle.
#[no_mangle]
pub extern "C" fn function_law_type(handle: u32) -> u32 {
    with_law(handle, |law| Some(law.function_type().index())).unwrap_or(u32::MAX)
}

/// One getter; NaN for an unknown handle or field. The fields of each class
/// are listed beside `functionLawFields` in rust/web/chrono.mjs.
#[no_mangle]
pub extern "C" fn function_law_get(handle: u32, field: u32) -> f64 {
    with_law(handle, |law| {
        Some(match (law, field) {
            (Law::Const(f), 0) => f.constant(),
            (Law::Ramp(f), 0) => f.start_val(),
            (Law::Ramp(f), 1) => f.angular_coeff(),
            (Law::Sine(f), 0) => f.amplitude(),
            (Law::Sine(f), 1) => f.frequency(),
            (Law::Sine(f), 2) => f.angular_rate(),
            (Law::Sine(f), 3) => f.phase(),
            (Law::Sine(f), 4) => f.shift(),
            (Law::Poly(f), 0) => f.order() as f64,
            (Law::Poly(f), 1) => f.degree() as f64,
            (Law::Poly23(f), 0) => f.start(),
            (Law::Poly23(f), 1) => f.end(),
            (Law::Poly23(f), 2) => f.amplitude(),
            (Law::Poly23(f), 10) => f.coefficients().positive_acceleration,
            (Law::Poly23(f), 11) => f.coefficients().negative_acceleration,
            (Law::Poly23(f), 12) => f.coefficients().velocity,
            (Law::Poly345(f), 0) => f.width(),
            (Law::Poly345(f), 1) => f.height(),
            (Law::Poly345(f), 10) => f.coefficients().positive_acceleration,
            (Law::Poly345(f), 11) => f.coefficients().negative_acceleration,
            (Law::Poly345(f), 12) => f.coefficients().velocity,
            (Law::Cycloidal(f), 0) => f.width(),
            (Law::Cycloidal(f), 1) => f.height(),
            (Law::ConstAcc(f), 0) => f.duration(),
            (Law::ConstAcc(f), 1) => f.first_acceleration_end(),
            (Law::ConstAcc(f), 2) => f.second_acceleration_start(),
            (Law::ConstAcc(f), 3) => f.displacement(),
            (Law::ConstAcc(f), 10) => f.coefficients()?.positive_acceleration,
            (Law::ConstAcc(f), 11) => f.coefficients()?.negative_acceleration,
            (Law::ConstAcc(f), 12) => f.coefficients()?.velocity,
            (Law::Fillet3(f), 0) => f.width(),
            (Law::Fillet3(f), 1) => f.start_val(),
            (Law::Fillet3(f), 2) => f.end_val(),
            (Law::Fillet3(f), 3) => f.start_der(),
            (Law::Fillet3(f), 4) => f.end_der(),
            (Law::SineStep(f), 0) => f.first_point()[0],
            (Law::SineStep(f), 1) => f.first_point()[1],
            (Law::SineStep(f), 2) => f.second_point()[0],
            (Law::SineStep(f), 3) => f.second_point()[1],
            (Law::Interp(f), 0) => f.start()?,
            (Law::Interp(f), 1) => f.end()?,
            (Law::Interp(f), 2) => f.max()?,
            (Law::Interp(f), 3) => f.min()?,
            (Law::Interp(f), 4) => f.table().len() as f64,
            (Law::Interp(f), 5) => f.extrapolate() as u8 as f64,
            (Law::Interp(f), 6) => f.cursor() as f64,
            (Law::ConstJerk(f), 0) => f.duration(),
            (Law::ConstJerk(f), 1) => f.displacement(),
            (Law::Operator { operator, .. }, 0) => operator.operation_type()? as f64,
            (Law::Operator { operator, .. }, 1) => operator.mirror_axis()?,
            (Law::Operator { operator, .. }, 2) => operator.slice_start()?,
            (Law::Operator { operator, .. }, 3) => operator.slice_width()?,
            (Law::Operator { operator, .. }, 4) => operator.slice_shift()?,
            _ => return None,
        })
    })
    .unwrap_or(f64::NAN)
}

/// One setter with the field numbers of [function_law_get]. False, with the
/// law unchanged, where the Rust setter rejects the value. Field 20 is the
/// compiled SetDuration of CONSTACC and the compiled SetWidth of FILLET3,
/// which accept zero.
#[no_mangle]
pub extern "C" fn function_law_set(handle: u32, field: u32, value: f64) -> bool {
    with_law(handle, |law| match (law, field) {
        (Law::Const(f), 0) => f.set_constant(value),
        (Law::Ramp(f), 0) => f.set_start_val(value),
        (Law::Ramp(f), 1) => f.set_angular_coeff(value),
        (Law::Sine(f), 0) => f.set_amplitude(value),
        (Law::Sine(f), 1) => f.set_frequency(value),
        (Law::Sine(f), 2) => f.set_angular_rate(value),
        (Law::Sine(f), 3) => f.set_phase(value),
        (Law::Sine(f), 4) => f.set_shift(value),
        (Law::Poly23(f), 0) => f.set_start_arg(value),
        (Law::Poly23(f), 1) => f.set_end_arg(value),
        (Law::Poly23(f), 2) => f.set_amplitude(value),
        (Law::Poly345(f), 0) => f.set_width(value),
        (Law::Poly345(f), 1) => f.set_height(value),
        (Law::Cycloidal(f), 0) => f.set_width(value),
        (Law::Cycloidal(f), 1) => f.set_height(value),
        (Law::ConstAcc(f), 0) => f.set_duration(value),
        (Law::ConstAcc(f), 1) => f.set_first_acceleration_end(value),
        (Law::ConstAcc(f), 2) => f.set_second_acceleration_start(value),
        (Law::ConstAcc(f), 3) => f.set_displacement(value),
        (Law::Fillet3(f), 0) => f.set_width(value),
        (Law::Fillet3(f), 1) => f.set_start_val(value),
        (Law::Fillet3(f), 2) => f.set_end_val(value),
        (Law::Fillet3(f), 3) => f.set_start_der(value),
        (Law::Fillet3(f), 4) => f.set_end_der(value),
        (Law::ConstAcc(f), 20) => f.set_duration_compiled(value),
        (Law::Fillet3(f), 20) => f.set_width_compiled(value),
        (Law::Interp(f), 5) if value == 0. || value == 1. => {
            f.set_extrapolate(value == 1.);
            Some(())
        }
        (Law::Operator { operator, .. }, 0) => {
            let op = Operator::from_operation_type(value as u32)
                .filter(|_| value.fract() == 0. && value >= 0.)?;
            operator.operation_type()?;
            *operator = op;
            Some(())
        }
        (Law::Operator { operator, .. }, 1..=4) if value.is_finite() => {
            match (operator, field) {
                (Operator::Mirror { axis }, 1) => *axis = value,
                (Operator::Repeat { start, .. }, 2) => *start = value,
                (Operator::Repeat { width, .. }, 3) => *width = value,
                (Operator::Repeat { shift, .. }, 4) => *shift = value,
                _ => return None,
            }
            Some(())
        }
        _ => None,
    })
    .is_some()
}

/// Setters of two values: SetAccelerationPoints (field 0 of CONSTACC) and
/// SetFirstPoint and SetSecondPoint (fields 0 and 1 of SINE_STEP).
#[no_mangle]
pub extern "C" fn function_law_set2(handle: u32, field: u32, a: f64, b: f64) -> bool {
    with_law(handle, |law| match (law, field) {
        (Law::ConstAcc(f), 0) => f.set_acceleration_points(a, b),
        (Law::SineStep(f), 0) => f.set_first_point([a, b]),
        (Law::SineStep(f), 1) => f.set_second_point([a, b]),
        _ => None,
    })
    .is_some()
}

/// Calls without a value: Setup of FILLET3 (0) and Reset of INTERP (1).
#[no_mangle]
pub extern "C" fn function_law_call(handle: u32, call: u32) -> bool {
    with_law(handle, |law| match (law, call) {
        (Law::Fillet3(f), 0) => {
            f.setup();
            Some(())
        }
        (Law::Interp(f), 1) => {
            f.reset();
            Some(())
        }
        _ => None,
    })
    .is_some()
}

/// SetCoefficients of POLY from the values written to the input buffer.
#[no_mangle]
pub extern "C" fn function_law_set_coefficients(handle: u32) -> bool {
    let values = DATA.with_borrow(|d| d.clone());
    LAWS.with_borrow_mut(|laws| {
        let others = used(laws);
        let Some(Law::Poly(f)) = laws.get_mut((handle as usize).wrapping_sub(1)) else {
            return false;
        };
        if others - f.order() + values.len() > MAX_VALUES {
            return false;
        }
        f.set_coefficients(&values).is_some()
    })
}

/// AddPoint of INTERP. False for a repeated abscissa without `overwrite`,
/// for non-finite input and above the value budget of the instance.
#[no_mangle]
pub extern "C" fn function_law_add_point(handle: u32, x: f64, y: f64, overwrite: bool) -> bool {
    LAWS.with_borrow_mut(|laws| {
        let full = used(laws) + 2 > MAX_VALUES;
        let Some(Law::Interp(f)) = laws.get_mut((handle as usize).wrapping_sub(1)) else {
            return false;
        };
        let replace = f.table().iter().any(|p| p.0 == x);
        if full && !replace {
            return false;
        }
        f.add_point(x, y, overwrite).is_some()
    })
}

/// Setup of CONSTJERK from limits (mode 1) or prescribed times (mode 0).
#[no_mangle]
pub extern "C" fn function_law_jerk_setup(
    handle: u32,
    mode: u32,
    q: f64,
    r: f64,
    s: f64,
    t: f64,
    u: f64,
) -> bool {
    with_law(handle, |law| {
        let Law::ConstJerk(f) = law else { return None };
        *f = match mode {
            0 => None,
            1 => ConstantJerk::limited(q, r, 0., 0., s, t, u),
            _ => None,
        }?;
        Some(())
    })
    .is_some()
}

/// The first (0) or second (1) operand of an operator, or the operand of a
/// mirror or repeat (0). Handle 0 restores the zero constant. A law cannot
/// be its own operand.
#[no_mangle]
pub extern "C" fn function_law_operand(handle: u32, which: u32, operand: u32) -> bool {
    LAWS.with_borrow_mut(|laws| {
        let count = laws.len();
        let target = (operand as usize).checked_sub(1);
        if target.is_some_and(|t| t >= count) || operand == handle {
            return false;
        }
        let Some(Law::Operator { first, second, .. }) =
            laws.get_mut((handle as usize).wrapping_sub(1))
        else {
            return false;
        };
        match which {
            0 => *first = target,
            1 => *second = target,
            _ => return false,
        }
        true
    })
}

/// Lists: the coefficients of POLY (0), the table pairs of INTERP (0), the
/// boundary conditions of CONSTJERK (0) and the cubic of FILLET3 (0).
#[no_mangle]
pub extern "C" fn function_law_list(handle: u32) -> usize {
    let Some(values) = with_law(handle, |law| match law {
        Law::Poly(f) => Some(f.coefficients().to_vec()),
        Law::Interp(f) => Some(f.table().iter().flat_map(|&(x, y)| [x, y]).collect()),
        Law::ConstJerk(f) => Some(f.boundary_conditions().to_vec()),
        Law::Fillet3(f) => Some(f.cubic().to_vec()),
        _ => None,
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend(values);
        d.len()
    })
}

fn value(laws: &[Law], index: Option<usize>, x: f64, depth: usize) -> f64 {
    let Some(i) = index else { return 0. };
    let reads = EVALUATIONS.get() + 1;
    EVALUATIONS.set(reads);
    if depth > MAX_DEPTH || reads > MAX_EVALUATIONS {
        return f64::NAN;
    }
    match &laws[i] {
        Law::Operator {
            operator,
            first,
            second,
        } => {
            let f = |t: f64| value(laws, *first, t, depth + 1);
            let g = |t: f64| value(laws, *second, t, depth + 1);
            operator.value(x, &f, Some(&g))
        }
        law => sample_law(laws, law, x, depth)[0],
    }
}

fn sample_law(laws: &[Law], law: &Law, x: f64, depth: usize) -> Sample {
    match law {
        Law::Const(f) => f.sample(x),
        Law::Ramp(f) => f.sample(x),
        Law::Sine(f) => f.sample(x),
        Law::Poly(f) => f.sample(x),
        Law::Poly23(f) => f.sample(x),
        Law::Poly345(f) => f.sample(x),
        Law::Cycloidal(f) => f.sample(x),
        Law::ConstAcc(f) => f.sample(x),
        Law::Fillet3(f) => f.sample(x),
        Law::SineStep(f) => f.sample(x),
        Law::Interp(f) => f.sample(x),
        Law::ConstJerk(f) => f.sample(x),
        Law::Operator {
            operator,
            first,
            second,
        } => {
            let f = |t: f64| value(laws, *first, t, depth + 1);
            let g = |t: f64| value(laws, *second, t, depth + 1);
            functions::sample(|t| operator.value(t, &f, Some(&g)), x)
        }
    }
}

/// A law of the registry as the function of another object, read at each evaluation. A removed law and a sample that
/// [function_law_sample] refuses give NaN.
pub(super) struct RegisteredLaw(pub u32);

impl functions::ScalarFunction for RegisteredLaw {
    fn value(&self, x: f64) -> f64 {
        EVALUATIONS.set(0);
        LAWS.with_borrow(|laws| {
            let index = (self.0 as usize).checked_sub(1).filter(|&i| i < laws.len());
            index.map_or(f64::NAN, |i| value(laws, Some(i), x, 0))
        })
    }
}

/// Value and three derivatives. Returns 4, or 0 for an unknown handle, a
/// non-finite sample, an operand chain deeper than 32 or more than
/// 1,000,000 operand reads.
#[no_mangle]
pub extern "C" fn function_law_sample(handle: u32, x: f64) -> usize {
    EVALUATIONS.set(0);
    let s = LAWS.with_borrow(|laws| {
        let law = laws.get((handle as usize).checked_sub(1)?)?;
        Some(sample_law(laws, law, x, 0))
    });
    let Some(s) = s.filter(|s| s.iter().all(|v| v.is_finite())) else {
        return 0;
    };
    DATA.with_borrow_mut(|d| {
        d.clear();
        d.extend(s);
        d.len()
    })
}
