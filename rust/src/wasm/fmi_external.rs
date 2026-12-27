//! `ChExternalFmu` over the Van der Pol units of the Chrono::FMI demos (`fmi3::external`).
//! Variable names go through the shared input byte buffer; lists come back in it, one name
//! per line.
use super::fmi_units::{input_text, put_text};
use super::geometry::DATA;
use crate::{
    fmi2::units::Component,
    fmi3::{
        external::{Check, ExternalFmu, Input, ModelExchange},
        vdp::VanDerPol,
        winch::Winch,
        Family, FamilyKind, Version,
    },
};
use std::cell::RefCell;

/// Longest variable name or string value read from the input buffer (bytes).
const MAX_NAME: usize = 4096;

thread_local! {
    static FMU: RefCell<Option<ExternalFmu>> = const { RefCell::new(None) };
}

fn with<T>(default: T, f: impl FnOnce(&mut ExternalFmu) -> T) -> T {
    FMU.with_borrow_mut(|u| u.as_mut().map_or(default, f))
}

fn name() -> Option<String> {
    input_text(MAX_NAME).filter(|n| !n.is_empty())
}

fn kind(code: u32) -> Option<Check> {
    Some(match code {
        0 => Check::State,
        1 => Check::Input,
        2 => Check::Real,
        3 => Check::Int,
        4 => Check::String,
        _ => return None,
    })
}

/// Load a unit: `model` 0 is FMU2me_vdp, 1 FMU3me_vdp, 2 and 3 the winch of `fmi3::winch` in FMI 2.0 and
/// 3.0. With `verbose` (`SetVerbose`) the input buffer holds the file name that the text of
/// [fmi_external_text] shows. Returns the number of states, or -1 (the previous unit is kept).
#[no_mangle]
pub extern "C" fn fmi_external_load(model: u32, quirks: bool, verbose: bool) -> i32 {
    let version = if model.is_multiple_of(2) {
        Version::Fmi2
    } else {
        Version::Fmi3
    };
    let unit: Result<Box<dyn ModelExchange>, String> = match model {
        0 | 1 => Component::new(VanDerPol::new(version)).map(|c| Box::new(c) as _),
        2 | 3 => Component::new(Winch::new(version)).map(|c| Box::new(c) as _),
        _ => return -1,
    };
    let file = if verbose {
        input_text(MAX_NAME)
    } else {
        Some(String::new())
    };
    let (Ok(unit), Some(file)) = (unit, file) else {
        return -1;
    };
    let Ok(mut fmu) = ExternalFmu::load_from(&file, verbose, unit) else {
        return -1;
    };
    fmu.compiled_quirks = quirks;
    let n = fmu.num_states() as i32;
    FMU.with(|u| u.replace(Some(fmu)));
    n
}

/// Text `what` in the input buffer: 0 what `Load` printed, 1 `PrintFmuVariables`, 2 the categories of
/// `SetDebugLogging`, one on a line. Returns the byte count, 0 for none.
#[no_mangle]
pub extern "C" fn fmi_external_text(what: u32) -> usize {
    let text = with(String::new(), |f| match what {
        0 => f.log().to_owned(),
        1 => f.variables_text(),
        2 => f.debug_logging().unwrap_or_default().join("\n"),
        _ => String::new(),
    });
    if text.is_empty() {
        0
    } else {
        put_text(text)
    }
}

/// `SetDebugLogging`: `on` with the categories in the input buffer, one on a line (at most 4096 bytes).
/// Returns whether the messages are on after the call, or -1 when refused.
#[no_mangle]
pub extern "C" fn fmi_external_debug_logging(on: bool) -> i32 {
    let Some(text) = input_text(MAX_NAME) else {
        return -1;
    };
    let categories: Vec<String> = text.lines().map(str::to_owned).collect();
    with(-1, |f| match f.set_debug_logging(on, &categories) {
        Some(()) => i32::from(f.debug_logging().is_some()),
        None => -1,
    })
}

/// The names passing check `code` (0 state, 1 input, 2 real, 3 int, 4 string) in the input
/// buffer, one per line, sorted. Returns the byte count; 0 for none or without a unit.
#[no_mangle]
pub extern "C" fn fmi_external_list(code: u32) -> usize {
    let Some(k) = kind(code) else { return 0 };
    let names = with(Vec::new(), |f| f.list(k));
    if names.is_empty() {
        0
    } else {
        put_text(names.join("\n"))
    }
}

/// Whether the name in the input buffer passes check `code`.
#[no_mangle]
pub extern "C" fn fmi_external_check(code: u32) -> bool {
    let (Some(k), Some(n)) = (kind(code), name()) else {
        return false;
    };
    with(false, |f| f.check(k, &n).is_ok())
}

/// The setters before `Initialize`: `code` 0 initial condition, 1 real parameter, 2 integer
/// parameter (`value` an exact 32-bit integer). The name is in the input buffer.
#[no_mangle]
pub extern "C" fn fmi_external_set(code: u32, value: f64) -> bool {
    let Some(n) = name() else { return false };
    with(false, |f| match code {
        0 => f.set_initial_condition(&n, value).is_ok(),
        1 => f.set_real_parameter_value(&n, value).is_ok(),
        2 => {
            value.fract() == 0.
                && value.abs() <= i32::MAX as f64
                && f.set_int_parameter_value(&n, value as i32).is_ok()
        }
        _ => false,
    })
}

/// `SetStringParameterValue`: the input buffer holds the name, a NUL byte and the value.
#[no_mangle]
pub extern "C" fn fmi_external_set_string() -> bool {
    let Some(text) = input_text(2 * MAX_NAME + 1) else {
        return false;
    };
    let Some((n, v)) = text.split_once('\0') else {
        return false;
    };
    with(false, |f| f.set_string_parameter_value(n, v).is_ok())
}

/// A sine input `amplitude sin(rate t + phase) + shift` (rate in rad/s) on the input named in
/// the buffer: `kind` 0 as a `std::function`, 1 as a `ChFunctionSine` (`rate` = 2π frequency).
#[no_mangle]
pub extern "C" fn fmi_external_input(
    kind: u32,
    amplitude: f64,
    rate: f64,
    phase: f64,
    shift: f64,
) -> bool {
    let Some(n) = name() else { return false };
    if ![amplitude, rate, phase, shift]
        .iter()
        .all(|x| x.is_finite())
        || kind > 1
    {
        return false;
    }
    let law = move |t: f64| amplitude * (rate * t + phase).sin() + shift;
    let input = if kind == 0 {
        Input::Function(Box::new(law))
    } else {
        Input::ChFunction(Box::new(law))
    };
    with(false, |f| f.set_real_input(&n, input).is_ok())
}

#[no_mangle]
pub extern "C" fn fmi_external_initialize() -> bool {
    with(false, |f| f.initialize().is_ok())
}

/// `GetInitialStates` (initializes if needed): state `index`, NaN when refused.
#[no_mangle]
pub extern "C" fn fmi_external_initial_state(index: u32) -> f64 {
    with(f64::NAN, |f| {
        f.initial_states()
            .ok()
            .and_then(|y| y.get(index as usize).copied())
            .unwrap_or(f64::NAN)
    })
}

/// `GetStates`: state `index`, NaN when out of range.
#[no_mangle]
pub extern "C" fn fmi_external_state(index: u32) -> f64 {
    with(f64::NAN, |f| {
        f.states().get(index as usize).copied().unwrap_or(f64::NAN)
    })
}

#[no_mangle]
pub extern "C" fn fmi_external_step(dt: f64) -> bool {
    with(false, |f| f.step(dt).is_some())
}

#[no_mangle]
pub extern "C" fn fmi_external_time() -> f64 {
    with(f64::NAN, |f| f.time())
}

/// `GetRealVariable` of the name in the buffer; NaN when refused.
#[no_mangle]
pub extern "C" fn fmi_external_get_real() -> f64 {
    let Some(n) = name() else { return f64::NAN };
    with(f64::NAN, |f| f.get_real_variable(&n).unwrap_or(f64::NAN))
}

/// `SetRealVariable` of the name in the buffer.
#[no_mangle]
pub extern "C" fn fmi_external_set_real(value: f64) -> bool {
    let Some(n) = name() else { return false };
    with(false, |f| f.set_real_variable(&n, value).is_some())
}

/// `GetIntVariable` of the name in the buffer; NaN when refused.
#[no_mangle]
pub extern "C" fn fmi_external_get_int() -> f64 {
    let Some(n) = name() else { return f64::NAN };
    with(f64::NAN, |f| {
        f.get_int_variable(&n).map_or(f64::NAN, |v| v as f64)
    })
}

/// `SetIntVariable` of the name in the buffer: `value` is truncated toward zero.
#[no_mangle]
pub extern "C" fn fmi_external_set_int(value: f64) -> bool {
    let Some(n) = name() else { return false };
    with(false, |f| f.set_int_variable(&n, value).is_some())
}

/// `GetVecVariable` of the name in the buffer: 3 values in the output buffer, or 0 when refused.
#[no_mangle]
pub extern "C" fn fmi_external_get_vec() -> usize {
    let Some(n) = name() else { return 0 };
    match with(None, |f| f.get_family(FamilyKind::Vector, &n)) {
        Some(v) => {
            DATA.with(|b| b.replace(v.values()));
            3
        }
        None => 0,
    }
}

/// `SetVecVariable` of the name in the buffer. A refused component keeps the unit as it was.
#[no_mangle]
pub extern "C" fn fmi_external_set_vec(x: f64, y: f64, z: f64) -> bool {
    let Some(n) = name() else { return false };
    with(false, |f| {
        f.set_family(&n, &Family::Vector([x, y, z])).is_some()
    })
}
