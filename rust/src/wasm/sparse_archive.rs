//! One growable sparse matrix per Wasm instance.
use super::geometry::{DATA, INPUT};
use crate::sparsity::SparseMatrix;
use std::cell::RefCell;

thread_local! {
    static MATRIX: RefCell<Option<SparseMatrix>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn sparse_matrix_new(rows: usize, columns: usize, complex: u32) -> bool {
    if complex > 1 {
        return false;
    }
    let Ok(m) = SparseMatrix::new(rows, columns, complex != 0) else {
        return false;
    };
    MATRIX.set(Some(m));
    true
}

#[no_mangle]
pub extern "C" fn sparse_matrix_read(complex: u32) -> bool {
    if complex > 1 {
        return false;
    }
    let m = INPUT.with_borrow(|input| {
        let (name, json) = std::str::from_utf8(input).ok()?.split_once('\0')?;
        SparseMatrix::from_json(json, name, complex != 0).ok()
    });
    let Some(m) = m else { return false };
    MATRIX.set(Some(m));
    true
}

#[no_mangle]
pub extern "C" fn sparse_matrix_dimension(axis: u32) -> usize {
    MATRIX.with_borrow(|matrix| match (matrix, axis) {
        (Some(m), 0) => m.rows(),
        (Some(m), 1) => m.columns(),
        _ => 0,
    })
}

#[no_mangle]
pub extern "C" fn sparse_matrix_archive() -> usize {
    MATRIX.with_borrow(|matrix| {
        let Some(m) = matrix else { return 0 };
        INPUT.with_borrow_mut(|input| {
            let Ok(name) = std::str::from_utf8(input) else {
                return 0;
            };
            let Ok(json) = m.to_json(name) else { return 0 };
            *input = json.into_bytes();
            input.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sparse_matrix_set(
    row: usize,
    column: usize,
    real: f64,
    imaginary: f64,
    overwrite: u32,
) -> bool {
    overwrite <= 1
        && MATRIX.with_borrow_mut(|matrix| {
            matrix.as_mut().is_some_and(|m| {
                m.set_element(row, column, real, imaginary, overwrite != 0)
                    .is_ok()
            })
        })
}

#[no_mangle]
pub extern "C" fn sparse_matrix_clear() -> bool {
    MATRIX.with_borrow_mut(|matrix| {
        let Some(m) = matrix else { return false };
        m.clear();
        true
    })
}

#[no_mangle]
pub extern "C" fn sparse_matrix_entries() -> usize {
    MATRIX.with_borrow(|matrix| {
        let Some(m) = matrix else { return 0 };
        DATA.with_borrow_mut(|data| {
            let n = m.entries().len();
            data.clear();
            if data.try_reserve_exact(1 + 4 * n).is_err() {
                return 0;
            }
            data.push(n as f64);
            for (r, c, re, im) in m.entries() {
                data.extend_from_slice(&[r as f64, c as f64, re, im]);
            }
            data.len()
        })
    })
}

// The caller copies a separate variables instance's mass into DATA.
#[no_mangle]
pub extern "C" fn sparse_matrix_block(
    row: usize,
    column: usize,
    dof: usize,
    diagonal: u32,
    scale: f64,
) -> bool {
    diagonal <= 1
        && MATRIX.with_borrow_mut(|m| {
            m.as_mut().is_some_and(|m| {
                DATA.with_borrow(|data| {
                    m.overwrite_block([row, column], dof, diagonal != 0, data, scale)
                        .is_ok()
                })
            })
        })
}
