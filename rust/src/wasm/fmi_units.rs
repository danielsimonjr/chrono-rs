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
    fmi3::{Description, FamilyKind, Type, Value, MAX_TEXT},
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

/// The description rows of an exporter program (see
/// `fmi3::exporter_from_program`) in the input buffer: the byte count, or minus
/// the byte count of the refusal message.
#[no_mangle]
pub extern "C" fn fmi_export_rows() -> isize {
    let built = match input_text(MAX_TEXT) {
        Some(text) => crate::fmi3::exporter_from_program(&text),
        None => Err("program is not UTF-8 or above 4 MiB".to_owned()),
    };
    match built {
        Ok(rows) => put_text(rows) as isize,
        Err(e) => -(put_text(e) as isize),
    }
}

/// Longest family name of the family accessors, in bytes.
const MAX_FAMILY_NAME: usize = 256;

fn family_kind(kind: u32) -> Option<FamilyKind> {
    [
        FamilyKind::Vector,
        FamilyKind::Quaternion,
        FamilyKind::Coordsys,
        FamilyKind::FrameMoving,
    ]
    .get(kind as usize)
    .copied()
}

/// `GetVecVariable`, `GetQuatVariable`, `GetCoordsysVariable` and
/// `GetFrameMovingVariable` (`kind` 0 to 3) of the family named in the input
/// buffer (at most 256 bytes): the values in the output buffer and their count,
/// 0 if refused.
#[no_mangle]
pub extern "C" fn fmi_unit_get_family(kind: u32) -> usize {
    let (Some(kind), Some(name)) = (family_kind(kind), input_text(MAX_FAMILY_NAME)) else {
        return 0;
    };
    match with_unit!(None, |c| c.get_family(kind, &name)) {
        Some(v) => {
            let n = v.len();
            DATA.with(|b| b.replace(v));
            n
        }
        None => 0,
    }
}

/// The setters of the families (`kind` 0 to 3): the input buffer holds the name
/// and the values separated by tabs. A refused call keeps the unit.
#[no_mangle]
pub extern "C" fn fmi_unit_set_family(kind: u32) -> bool {
    let limit = MAX_FAMILY_NAME + 14 * 32;
    let (Some(kind), Some(text)) = (family_kind(kind), input_text(limit)) else {
        return false;
    };
    let mut fields = text.split('\t');
    let name = fields.next().unwrap_or_default().to_owned();
    let values: Option<Vec<f64>> = fields.map(|f| f.parse().ok()).collect();
    let Some(values) = values.filter(|v| v.len() == kind.size() && name.len() <= MAX_FAMILY_NAME)
    else {
        return false;
    };
    with_unit!(false, |c| c.set_family(kind, &name, &values).is_some())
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
