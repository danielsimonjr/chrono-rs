//! In-memory path operations only. IO is opt-in on the calling host.
use super::geometry::INPUT;
use crate::data_path::DataPaths;
use std::cell::RefCell;

thread_local! {
    static PATHS: RefCell<DataPaths> = RefCell::new(DataPaths::default());
}

/// 0 data, 1 demo output, 2 test output. Input is UTF-8 in INPUT.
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
            _ => false,
        })
    })
}

/// Prefixes as for data_path_set. 3 concatenates and 4 resolves a name in
/// INPUT. Replaces INPUT with the UTF-8 result and returns bytes or -1.
#[no_mangle]
pub extern "C" fn data_path_get(kind: u32) -> i32 {
    let result = PATHS.with_borrow(|paths| match kind {
        0 => Some(paths.data_path().to_owned()),
        1 => Some(paths.output_path().to_owned()),
        2 => Some(paths.test_output_path().to_owned()),
        3 | 4 => INPUT.with_borrow(|bytes| {
            let name = std::str::from_utf8(bytes).ok()?;
            if kind == 3 {
                paths.data_file(name)
            } else {
                paths.resource(name)
            }
        }),
        _ => None,
    });
    let Some(text) = result else { return -1 };
    let n = text.len();
    INPUT.with(|input| input.replace(text.into_bytes()));
    n as i32
}
