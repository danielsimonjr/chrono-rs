//! In-memory path operations only. IO is opt-in on the calling host.
use super::geometry::INPUT;
use crate::data_path::DataPaths;
use std::cell::RefCell;

thread_local! {
    static PATHS: RefCell<DataPaths> = RefCell::new(DataPaths::default());
}

/// 0 data, 1 demo output, 2 test output, 3 vehicle data, 4 validation data,
/// 5 SynChrono data.
/// Input is UTF-8 in INPUT.
#[no_mangle]
pub extern "C" fn data_path_set(kind: u32) -> bool {
    INPUT.with_borrow(|bytes| {
        let Ok(text) = std::str::from_utf8(bytes) else {
            return false;
        };
        PATHS.with_borrow_mut(|paths| match kind {
            0 => paths.set_data_path(text),
            1 => paths.set_output_path(text),
            2 => paths.set_test_output_path(text),
            3 => paths.set_vehicle_data_path(text),
            4 => paths.set_validation_data_path(text),
            5 => paths.set_synchrono_data_path(text),
            _ => false,
        })
    })
}

/// Prefixes 0 to 2 as for data_path_set, 5 the vehicle, 7 the validation and
/// 9 the SynChrono prefix. 3 concatenates the data prefix, 6 the vehicle, 8
/// the validation and 10 the SynChrono prefix and a name in INPUT, and 4
/// resolves a name in INPUT. Replaces INPUT with the UTF-8 result and returns
/// bytes or -1.
#[no_mangle]
pub extern "C" fn data_path_get(kind: u32) -> i32 {
    let result = PATHS.with_borrow(|paths| match kind {
        0 => Some(paths.data_path().to_owned()),
        1 => Some(paths.output_path().to_owned()),
        2 => Some(paths.test_output_path().to_owned()),
        5 => Some(paths.vehicle_data_path().to_owned()),
        7 => Some(paths.validation_data_path().to_owned()),
        9 => Some(paths.synchrono_data_path().to_owned()),
        3 | 4 | 6 | 8 | 10 => INPUT.with_borrow(|bytes| {
            let name = std::str::from_utf8(bytes).ok()?;
            match kind {
                3 => paths.data_file(name),
                4 => paths.resource(name),
                8 => paths.validation_data_file(name),
                10 => paths.synchrono_data_file(name),
                _ => paths.vehicle_data_file(name),
            }
        }),
        _ => None,
    });
    let Some(text) = result else { return -1 };
    let n = text.len();
    INPUT.with(|input| input.replace(text.into_bytes()));
    n as i32
}
