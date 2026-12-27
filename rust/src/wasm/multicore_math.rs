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

/// Flag bit 0 selects f32, bit 1 selects scalar C++ quirks.
#[no_mangle]
pub extern "C" fn multicore_vectors(code: usize, left_len: usize, flags: u32) -> i32 {
    use crate::multicore_math::VectorOperation;
    let Some(&op) = VectorOperation::ALL.get(code) else {
        return -1;
    };
    let (a, b, _) = op.widths();
    let quirks = flags & 2 != 0;
    DATA.with_borrow_mut(|data| {
        if flags > 3 || left_len > MAX_BATCH * a || data.len() > MAX_BATCH * (a + b) {
            return None;
        }
        let (left, right) = data.split_at_checked(left_len)?;
        *data = if flags & 1 == 0 {
            op.apply(left, right, quirks)?
        } else {
            let input: Vec<_> = data.iter().map(|&x| x as f32).collect();
            let (l, r) = input.split_at(left_len);
            op.apply_f32(l, r, quirks)?
                .into_iter()
                .map(f64::from)
                .collect()
        };
        Some(data.len() as i32)
    })
    .unwrap_or(-1)
}

/// All left records followed by all right records. Flag 1 selects f32
/// arithmetic, with the same f64 transport as the existing Mat33 API.
#[no_mangle]
pub extern "C" fn multicore_rectangular(code: usize, left_len: usize, single: u32) -> i32 {
    use crate::multicore_math::Rectangular;
    let Some(&op) = Rectangular::ALL.get(code) else {
        return -1;
    };
    let (a, b, _) = op.widths();
    DATA.with_borrow_mut(|data| {
        if left_len > MAX_BATCH * a || data.len() > MAX_BATCH * (a + b) {
            return None;
        }
        let (left, right) = data.split_at_checked(left_len)?;
        *data = match single {
            0 => op.apply(left, right)?,
            1 => {
                let input: Vec<_> = data.iter().map(|&x| x as f32).collect();
                let (l, r) = input.split_at(left_len);
                op.apply_f32(l, r)?.into_iter().map(f64::from).collect()
            }
            _ => return None,
        };
        Some(data.len() as i32)
    })
    .unwrap_or(-1)
}

/// The SVD (`polar` 0) or the polar factors (1) of the matrices in the buffer; -1 for another value.
#[no_mangle]
pub extern "C" fn multicore_mixed(polar: u32) -> i32 {
    use crate::multicore_math::{mixed_polar, mixed_svd};
    DATA.with_borrow_mut(|data| {
        if data.len() > MAX_BATCH * 9 || polar > 1 {
            return None;
        }
        let input: Vec<_> = data.iter().map(|&x| x as f32).collect();
        let result = if polar == 1 {
            mixed_polar(&input)
        } else {
            mixed_svd(&input)
        }?;
        *data = result.into_iter().map(f64::from).collect();
        Some(data.len() as i32)
    })
    .unwrap_or(-1)
}

#[no_mangle]
pub extern "C" fn thread_team(request: usize, forced: usize, length: usize) -> usize {
    let mut team = crate::parallel::ThreadTeam::default();
    if team.set_num_threads(request).is_none() {
        return 0;
    }
    let Some(result) = team.map((forced != 0).then_some(forced), |worker| {
        let r = worker.partition(length);
        [
            team.num_procs(),
            team.max_threads(),
            worker.num_threads(),
            worker.thread_num(),
            r.start,
            r.end,
        ]
    }) else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(result[0].map(|n| n as f64));
        out.len()
    })
}

/// Packed integer vectors and compact symmetric matrices. All u32 and i32
/// values travel exactly over the existing f64 buffer.
#[no_mangle]
pub extern "C" fn multicore_compact(code: usize, left_len: usize) -> i32 {
    use crate::multicore_math::CompactOperation;
    let Some(&op) = CompactOperation::ALL.get(code) else {
        return -1;
    };
    let (a, b, _) = op.widths();
    DATA.with_borrow_mut(|data| {
        if left_len > MAX_BATCH * a || data.len() > MAX_BATCH * (a + b) {
            return None;
        }
        let (left, right) = data.split_at_checked(left_len)?;
        *data = op.apply(left, right)?;
        Some(data.len() as i32)
    })
    .unwrap_or(-1)
}
