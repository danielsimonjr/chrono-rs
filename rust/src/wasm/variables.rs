//! Stateful bindings for a generic solver block.
use super::geometry::{DATA, INPUT};
use crate::variables::Variables;
use std::cell::RefCell;

thread_local! {
    static BLOCK:RefCell<Variables>=RefCell::new(Variables::default());
}

#[no_mangle]
pub extern "C" fn variables_new(dof: usize, diagonal: u32) -> bool {
    let result = match diagonal {
        0 => Variables::dense(dof),
        1 => Variables::diagonal(dof),
        _ => return false,
    };
    let Ok(block) = result else { return false };
    BLOCK.set(block);
    true
}

#[no_mangle]
pub extern "C" fn variables_offset() -> u32 {
    BLOCK.with_borrow(Variables::offset)
}

#[no_mangle]
pub extern "C" fn variables_set_offset(offset: u32) {
    BLOCK.with_borrow_mut(|b| b.set_offset(offset));
}

#[no_mangle]
pub extern "C" fn variables_disabled() -> bool {
    BLOCK.with_borrow(Variables::is_disabled)
}

#[no_mangle]
pub extern "C" fn variables_set_disabled(value: bool) {
    BLOCK.with_borrow_mut(|b| b.set_disabled(value));
}

#[no_mangle]
pub extern "C" fn variables_set(field: u32) -> bool {
    BLOCK.with_borrow_mut(|b| {
        DATA.with_borrow(|v| {
            match field {
                0 => b.set_state(v),
                1 => b.set_force(v),
                2 => b.set_mass(v),
                3 => b.set_inverse_mass(v),
                _ => return false,
            }
            .is_ok()
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_get(field: u32) -> usize {
    BLOCK.with_borrow(|b| {
        DATA.with_borrow_mut(|out| {
            let v = match field {
                0 => b.state(),
                1 => b.force(),
                2 => b.mass(),
                3 => b.inverse_mass().unwrap_or_default(),
                _ => return 0,
            };
            out.clear();
            out.extend_from_slice(v);
            out.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_product(kind: u32, result_len: usize, scale: f64) -> usize {
    BLOCK.with_borrow(|b| {
        DATA.with_borrow_mut(|data| {
            if kind == 0 {
                let Ok(result) = b.inverse_times(data) else {
                    return 0;
                };
                *data = result;
                return data.len();
            }
            let Some((dst, x)) = data.split_at_mut_checked(result_len) else {
                return 0;
            };
            let result = match kind {
                1 => b.add_mass_times(dst, x),
                2 => b.add_mass_times_into(dst, x, scale),
                3 if x.is_empty() => b.add_mass_diagonal_into(dst, scale),
                _ => return 0,
            };
            if result.is_ok() {
                result_len
            } else {
                0
            }
        })
    })
}

#[no_mangle]
pub extern "C" fn variables_archive() -> usize {
    INPUT.with_borrow_mut(|text| {
        *text = BLOCK.with_borrow(Variables::metadata_json).into_bytes();
        text.len()
    })
}

#[no_mangle]
pub extern "C" fn variables_read() -> bool {
    INPUT.with_borrow(|text| {
        std::str::from_utf8(text)
            .is_ok_and(|s| BLOCK.with_borrow_mut(|b| b.read_metadata(s).is_ok()))
    })
}
