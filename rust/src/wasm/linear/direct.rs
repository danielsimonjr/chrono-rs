//! Direct solver lifecycle independent of the sparse_factor slot. All
//! inputs are little-endian f64 in INPUT. Results are copied into DATA.
use super::{error_code, index, rhs_input, valid_size, LinearError, DATA};
use crate::linear::DirectSolver;
use std::cell::RefCell;

thread_local! {
    static DIRECT: RefCell<Option<DirectSolver>> = const { RefCell::new(None) };
}

/// Analyze zero-based row-column writes in their original order.
#[no_mangle]
pub extern "C" fn direct_analyze(n: usize, count: usize, limit: usize) -> i32 {
    direct_analyze_ordered(n, count, limit, 0)
}

/// Flag bit 0 selects symmetric lower writes. Bit 1 appends n positions
/// (original index -> new index) after the coordinate pairs.
#[no_mangle]
pub extern "C" fn direct_analyze_ordered(n: usize, count: usize, limit: usize, flags: u32) -> i32 {
    if !valid_size(n, count) || !(1..=1_000_000).contains(&limit) || flags > 3 {
        return -1;
    }
    let analyze = || {
        let input = rhs_input(2 * count + if flags & 2 != 0 { n } else { 0 })?;
        let (coords, positions) = input.split_at(2 * count);
        let pattern = coords
            .as_chunks::<2>()
            .0
            .iter()
            .map(|&[r, c]| Ok([index(r, n)?, index(c, n)?]))
            .collect::<Result<Vec<_>, LinearError>>()?;
        let order = positions
            .iter()
            .map(|&k| index(k, n))
            .collect::<Result<Vec<_>, _>>()?;
        DIRECT.set(Some(DirectSolver::analyze_ordered(
            n,
            &pattern,
            limit,
            flags & 1 != 0,
            (!order.is_empty()).then_some(order.as_slice()),
        )?));
        Ok(1)
    };
    analyze().unwrap_or_else(error_code)
}

/// Read one scalar per write. Return packed LU entry count followed by
/// zero-based null pivot columns. A singular factorization has no usable LU.
#[no_mangle]
pub extern "C" fn direct_factor(count: usize, tolerance: f64) -> i32 {
    if count > 1_000_000 {
        return -1;
    }
    DIRECT
        .with_borrow_mut(|slot| {
            let solver = slot.as_mut().ok_or(LinearError::InvalidInput)?;
            let report = solver.factor(&rhs_input(count)?, tolerance)?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.push(report.stored_entries as f64);
                out.extend(report.null_pivots.into_iter().map(|k| k as f64));
                Ok(out.len() as i32)
            })
        })
        .unwrap_or_else(error_code)
}

/// Read consecutive RHS vectors. Return residual, backward error and x per RHS.
#[no_mangle]
pub extern "C" fn direct_solve(count: usize, transpose: u32) -> i32 {
    DIRECT
        .with_borrow(|slot| {
            let solver = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            if !(1..=64).contains(&count) || count * solver.size() > 2_000_000 || transpose > 1 {
                return Err(LinearError::InvalidInput);
            }
            let rhs = rhs_input(count * solver.size())?;
            let solutions = solver.solve_many(&rhs, transpose != 0)?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                for s in solutions {
                    out.extend([s.residual_inf, s.backward_error]);
                    out.extend(s.x);
                }
                Ok(out.len() as i32)
            })
        })
        .unwrap_or_else(error_code)
}

/// Read x followed by b, return residual and backward error.
#[no_mangle]
pub extern "C" fn direct_errors(transpose: u32) -> i32 {
    if transpose > 1 {
        return -1;
    }
    DIRECT
        .with_borrow(|slot| {
            let solver = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            let vectors = rhs_input(2 * solver.size())?;
            let (x, b) = vectors.split_at(solver.size());
            let (r, e) = solver.errors(x, b, transpose != 0)?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend([r, e]);
            });
            Ok(2)
        })
        .unwrap_or_else(error_code)
}

/// Return determinant sign, log absolute determinant and original pivot rows.
#[no_mangle]
pub extern "C" fn direct_factor_info() -> i32 {
    DIRECT
        .with_borrow(|slot| {
            let solver = slot.as_ref()?;
            let (sign, log_abs) = solver.signed_log_determinant()?;
            let rows = solver.pivot_rows()?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend([f64::from(sign), log_abs]);
                out.extend(rows.into_iter().map(|i| i as f64));
                Some(out.len() as i32)
            })
        })
        .unwrap_or(-1)
}

/// Return accepted updates, residual infinity norm, backward error and x.
#[no_mangle]
pub extern "C" fn direct_refine(transpose: u32, max_refinements: usize, tolerance: f64) -> i32 {
    if transpose > 1 {
        return -1;
    }
    DIRECT
        .with_borrow(|slot| {
            let solver = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            let rhs = rhs_input(solver.size())?;
            let (result, count) =
                solver.solve_refined(&rhs, transpose != 0, max_refinements, tolerance)?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.extend([count as f64, result.residual_inf, result.backward_error]);
                out.extend(result.x);
                Ok(out.len() as i32)
            })
        })
        .unwrap_or_else(error_code)
}
