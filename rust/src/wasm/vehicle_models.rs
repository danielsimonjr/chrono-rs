//! Descriptions of the chrono_models/vehicle classes, see [crate::vehicle_models].
use super::geometry::INPUT;

// Replace INPUT with the UTF-8 text and return its length, or -1.
fn output(text: Option<String>) -> i32 {
    let Some(text) = text.filter(|t| !t.is_empty() && t.len() <= i32::MAX as usize) else {
        return -1;
    };
    let n = text.len() as i32;
    INPUT.with(|input| input.replace(text.into_bytes()));
    n
}

/// 0: the class names, one `vehicle<TAB>class` line each. 1: the JSON
/// description of the class named in INPUT. 2: the TIR text of the
/// `data/vehicle` file named in INPUT. 3 to 6: the description of the class
/// named in INPUT with the track brake of
/// [crate::vehicle_models::tracked_json]: 3 shafts, 4 simple, 5 shafts with
/// `compiled_quirks`, 6 simple with `compiled_quirks`. 7: the description of
/// [crate::vehicle_models::compiled_json] with `compiled_quirks`. Replaces INPUT with the
/// UTF-8 result and returns its length in bytes, or -1 for an unknown name or
/// kind.
#[no_mangle]
pub extern "C" fn vehicle_model_get(kind: u32) -> i32 {
    let name = INPUT.with_borrow(|bytes| std::str::from_utf8(bytes).map(str::to_owned).ok());
    output(match (kind, name) {
        (0, _) => Some(
            crate::vehicle_models::classes()
                .iter()
                .map(|(vehicle, class)| format!("{vehicle}\t{class}\n"))
                .collect(),
        ),
        (1, Some(name)) => crate::vehicle_models::json(&name),
        (2, Some(name)) => crate::vehicle_models::tir(&name).map(str::to_owned),
        (3..=6, Some(name)) => {
            use crate::vehicle_models::BrakeType;
            let brake = if kind % 2 == 1 {
                BrakeType::Shafts
            } else {
                BrakeType::Simple
            };
            crate::vehicle_models::tracked_json(&name, brake, kind >= 5)
        }
        (7, Some(name)) => crate::vehicle_models::compiled_json(&name, true),
        _ => None,
    })
}

/// [crate::vehicle_models::feda::pac02_file]: the index (0 to 3) of the TIR
/// file that `FEDA_Pac02Tire` loads at the inflation `pressure` in Pa, or -1
/// for a pressure that is not finite.
#[no_mangle]
pub extern "C" fn vehicle_model_feda_pac02_file(pressure: f64) -> i32 {
    crate::vehicle_models::feda::pac02_file(pressure).map_or(-1, |i| i as i32)
}

/// [crate::vehicle_models::feda::pac02_json]: replaces INPUT with the
/// description of `FEDA_Pac02Tire` at the inflation `pressure` in Pa and
/// returns its length in bytes, or -1 for a pressure that is not finite.
#[no_mangle]
pub extern "C" fn vehicle_model_feda_pac02_json(pressure: f64) -> i32 {
    output(crate::vehicle_models::feda::pac02_json(pressure))
}
