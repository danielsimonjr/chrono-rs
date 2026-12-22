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
/// `data/vehicle` file named in INPUT. Replaces INPUT with the UTF-8 result and
/// returns its length in bytes, or -1 for an unknown name or kind.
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
        _ => None,
    })
}
