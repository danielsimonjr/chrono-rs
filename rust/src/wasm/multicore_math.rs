//! One flat input packet containing all left records followed by all right
//! records. Return the output length, zero for an empty batch, or -1 on error.
use super::geometry::DATA;
use crate::multicore_math::Operation;

const MAX_BATCH: usize = 65_536;

#[no_mangle]
pub extern "C" fn multicore_matrix(code: usize, left_len: usize) -> i32 {
    let Some(&operation) = Operation::ALL.get(code) else {
        return -1;
    };
    let (a, b, _) = operation.widths();
    if left_len > MAX_BATCH * a {
        return -1;
    }
    DATA.with_borrow_mut(|data| {
        let Some((left, right)) = data.split_at_checked(left_len) else {
            return -1;
        };
        if right.len() > MAX_BATCH * b {
            return -1;
        }
        let Some(output) = operation.apply(left, right) else {
            return -1;
        };
        *data = output;
        data.len() as i32
    })
}
