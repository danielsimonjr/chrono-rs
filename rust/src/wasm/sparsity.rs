//! Each Wasm instance holds one learned pattern and its working values.
use super::geometry::{index, DATA};
use crate::sparsity::{FixedMatrix, SparsityPattern};
use std::cell::RefCell;

thread_local! {
    static MATRIX: RefCell<Option<FixedMatrix>> = const { RefCell::new(None) };
}

#[no_mangle]
pub extern "C" fn sparsity_learn(rows: usize, columns: usize) -> bool {
    if !(1..=250_000).contains(&rows) || !(1..=250_000).contains(&columns) {
        return false;
    }
    let pattern = DATA.with_borrow(|data| {
        let (pairs, rest) = data.as_chunks::<2>();
        if !rest.is_empty() || pairs.len() > 1_000_000 {
            return None;
        }
        let entries = pairs
            .iter()
            .map(|&[i, j]| Some([index(i)?, index(j)?]))
            .collect::<Option<Vec<_>>>()?;
        SparsityPattern::learn(rows, columns, &entries).ok()
    });
    let Some(pattern) = pattern else {
        return false;
    };
    MATRIX.set(Some(pattern.apply()));
    true
}

#[no_mangle]
pub extern "C" fn sparsity_assemble(overwrite: u32) -> bool {
    overwrite <= 1
        && MATRIX.with_borrow_mut(|m| {
            m.as_mut()
                .is_some_and(|m| DATA.with_borrow(|data| m.assemble(data, overwrite != 0).is_ok()))
        })
}

#[no_mangle]
pub extern "C" fn sparsity_set(row: usize, column: usize, value: f64, overwrite: u32) -> bool {
    overwrite <= 1
        && MATRIX.with_borrow_mut(|m| {
            m.as_mut()
                .is_some_and(|m| m.set_element(row, column, value, overwrite != 0).is_ok())
        })
}

#[no_mangle]
pub extern "C" fn sparsity_clear() -> bool {
    MATRIX.with_borrow_mut(|matrix| {
        let Some(m) = matrix else {
            return false;
        };
        m.clear();
        true
    })
}

#[no_mangle]
pub extern "C" fn sparsity_compressed() -> usize {
    MATRIX.with_borrow(|matrix| {
        let Some(m) = matrix else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(m.pattern().offsets().iter().map(|&i| i as f64));
            data.extend(m.pattern().indices().iter().map(|&i| i as f64));
            data.extend_from_slice(m.values());
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sparsity_multiply() -> usize {
    MATRIX.with_borrow(|matrix| {
        let Some(m) = matrix else {
            return 0;
        };
        DATA.with_borrow_mut(|data| {
            let Ok(product) = m.multiply(data) else {
                return 0;
            };
            *data = product;
            data.len()
        })
    })
}

#[no_mangle]
pub extern "C" fn sparsity_paste(
    row: usize,
    column: usize,
    rows: usize,
    columns: usize,
    overwrite: u32,
) -> bool {
    if overwrite > 1 {
        return false;
    }
    let Some(block) = super::matrix::read(rows, columns) else {
        return false;
    };
    MATRIX.with_borrow_mut(|matrix| {
        matrix
            .as_mut()
            .is_some_and(|m| m.paste_matrix(&block, row, column, overwrite != 0).is_ok())
    })
}

#[no_mangle]
pub extern "C" fn sparsity_stream(one_indexed: u32) -> i32 {
    sparsity_stream_precision(one_indexed, 6)
}

#[no_mangle]
pub extern "C" fn sparsity_stream_precision(one_indexed: u32, precision: usize) -> i32 {
    if one_indexed > 1 || precision > 17 {
        return -1;
    }
    MATRIX.with_borrow(|matrix| {
        matrix.as_ref().map_or(-1, |m| {
            super::matrix::text(m.stream_with_precision(one_indexed != 0, precision)) as i32
        })
    })
}
