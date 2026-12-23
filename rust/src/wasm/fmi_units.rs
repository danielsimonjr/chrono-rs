//! FMI model descriptions and the path-follower driver and force-element tire
//! units of Chrono::Vehicle. Text goes through the shared input byte buffer; real
//! results through the output buffer.
use super::geometry::{DATA, INPUT};
use crate::{
    fmi2::{
        driver::{PathFollowerCosim, PathFollowerModex, PATH_FILE},
        tire::{ForceElementTire, MAX_TIRE_TEXT, TIRE_FILE},
        units::{Component, Model},
        vehicle_units,
    },
    fmi3::{Description, Type, Value, MAX_TEXT},
};
use std::cell::RefCell;

enum Unit {
    Cosim(Component<PathFollowerCosim>),
    Modex(Component<PathFollowerModex>),
    Tire(Box<Component<ForceElementTire>>),
}

thread_local! {
    static UNIT: RefCell<Option<Unit>> = const { RefCell::new(None) };
}

macro_rules! with_unit {
    ($default:expr, |$c:ident| $body:expr) => {
        UNIT.with_borrow_mut(|u| match u.as_mut() {
            Some(Unit::Cosim($c)) => $body,
            Some(Unit::Modex($c)) => $body,
            Some(Unit::Tire($c)) => $body,
            None => $default,
        })
    };
}

pub(super) fn input_text(limit: usize) -> Option<String> {
    INPUT.with_borrow(|b| {
        (b.len() <= limit)
            .then(|| std::str::from_utf8(b).ok().map(str::to_owned))
            .flatten()
    })
}

pub(super) fn put_text(text: String) -> usize {
    let n = text.len();
    INPUT.with(|b| b.replace(text.into_bytes()));
    n
}

/// Replace the unit. `kind` 0 is the co-simulation driver, 1 the
/// model-exchange driver (`quirks` selects the compiled derivatives), 2 the
/// force-element tire (`quirks` selects the compiled terrain point and
/// bristle step). The input buffer holds the path file or the tire file text
/// (at most 1 MiB). A refused call keeps the previous unit.
#[no_mangle]
pub extern "C" fn fmi_unit_new(kind: u32, quirks: bool) -> bool {
    let limit = crate::fmi2::driver::MAX_PATH_TEXT.min(MAX_TIRE_TEXT);
    let Some(text) = input_text(limit) else {
        return false;
    };
    let file = if kind == 2 { TIRE_FILE } else { PATH_FILE };
    let resources = vec![(file.to_owned(), text)];
    let unit = match kind {
        0 => PathFollowerCosim::new(resources)
            .and_then(|m| Component::new(m).ok())
            .map(Unit::Cosim),
        1 => PathFollowerModex::new(resources)
            .and_then(|mut m| {
                m.compiled_quirks = quirks;
                Component::new(m).ok()
            })
            .map(Unit::Modex),
        2 => ForceElementTire::new(resources)
            .and_then(|mut m| {
                m.compiled_quirks = quirks;
                Component::new(m).ok()
            })
            .map(|c| Unit::Tire(Box::new(c))),
        _ => None,
    };
    let Some(unit) = unit else { return false };
    UNIT.with(|u| u.replace(Some(unit)));
    true
}

/// The description rows of the current unit (see `Description::rows_text`) in
/// the input buffer; the byte count, 0 without a unit.
#[no_mangle]
pub extern "C" fn fmi_unit_rows() -> usize {
    let text = with_unit!(None, |c| Some(c.description().rows_text()));
    text.map_or(0, put_text)
}

#[no_mangle]
pub extern "C" fn fmi_unit_enter() -> bool {
    with_unit!(false, |c| c.enter_initialization_mode().is_some())
}

#[no_mangle]
pub extern "C" fn fmi_unit_exit() -> bool {
    with_unit!(false, |c| c.exit_initialization_mode().is_some())
}

#[no_mangle]
pub extern "C" fn fmi_unit_set_real(reference: u32, value: f64) -> bool {
    with_unit!(false, |c| c
        .set(Type::Float64, reference, Value::Real(value))
        .is_some())
}

#[no_mangle]
pub extern "C" fn fmi_unit_get_real(reference: u32) -> f64 {
    with_unit!(f64::NAN, |c| match c.get(Type::Float64, reference) {
        Some(Value::Real(x)) => x,
        _ => f64::NAN,
    })
}

#[no_mangle]
pub extern "C" fn fmi_unit_step(current: f64, interval: f64) -> bool {
    with_unit!(false, |c| c.do_step(current, interval).is_some())
}

#[no_mangle]
pub extern "C" fn fmi_unit_time() -> f64 {
    with_unit!(f64::NAN, |c| c.time())
}

#[no_mangle]
pub extern "C" fn fmi_unit_set_time(time: f64) -> bool {
    with_unit!(false, |c| c.set_time(time).is_some())
}

#[no_mangle]
pub extern "C" fn fmi_unit_set_states(a: f64, b: f64) -> bool {
    with_unit!(false, |c| c.set_continuous_states(&[a, b]).is_some())
}

/// `fmi2GetDerivatives` into the output buffer; the count, 0 if refused.
#[no_mangle]
pub extern "C" fn fmi_unit_derivatives() -> usize {
    let d = with_unit!(None, |c| c.derivatives());
    match d {
        Some(d) => {
            let n = d.len();
            DATA.with(|b| b.replace(d));
            n
        }
        None => 0,
    }
}

#[no_mangle]
pub extern "C" fn fmi_unit_terminate() -> bool {
    with_unit!(false, |c| c.terminate().is_some())
}

/// The `modelDescription.xml` of a Chrono::Vehicle unit, by model identifier
/// in the input buffer, written back into it; the byte count, 0 if unknown.
#[no_mangle]
pub extern "C" fn fmi_unit_xml() -> usize {
    let Some(name) = input_text(64) else { return 0 };
    let table = match name.as_str() {
        "FMU2cs_PathFollowerDriver" => PathFollowerCosim::new(Vec::new()).map(|m| m.table()),
        "FMU2me_PathFollowerDriver" => PathFollowerModex::new(Vec::new()).map(|m| m.table()),
        other => vehicle_units::table(other),
    };
    match table.and_then(Result::ok).and_then(|e| e.to_xml().ok()) {
        Some(xml) => put_text(xml),
        None => 0,
    }
}

/// Read the `modelDescription.xml` text in the input buffer (at most 4 MiB)
/// and replace it with its rows; the byte count, or minus the length of the
/// error text.
#[no_mangle]
pub extern "C" fn fmi_description_rows() -> isize {
    let parsed = match input_text(MAX_TEXT) {
        Some(text) => Description::parse(&text),
        None => Err("model description is not UTF-8 or above 4 MiB".to_owned()),
    };
    match parsed {
        Ok(d) => put_text(d.rows_text()) as isize,
        Err(e) => -(put_text(e) as isize),
    }
}
