//! One ChDirectSolverLScomplex per Wasm instance.
use super::geometry::{index, DATA, INPUT};
use crate::solver::{ComplexDirectLs, DirectKind};
use crate::sparsity::SparseMatrix;
use std::cell::RefCell;

thread_local! {
    static SOLVER: RefCell<Option<ComplexDirectLs>> = const { RefCell::new(None) };
}

/// Kind 0 is the sparse LU, kind 1 the sparse QR.
#[no_mangle]
pub extern "C" fn complex_ls_new(kind: u32, verbose: bool, compiled_quirks: bool) -> bool {
    let kind = match kind {
        0 => DirectKind::SparseLu,
        1 => DirectKind::SparseQr,
        _ => return false,
    };
    let mut solver = ComplexDirectLs::new(kind);
    solver.verbose = verbose;
    solver.compiled_quirks = compiled_quirks;
    SOLVER.set(Some(solver));
    true
}

/// A of `size` rows from the (row, column, real, imaginary) records of the input. Repeated coordinates add.
#[no_mangle]
pub extern "C" fn complex_ls_matrix(size: usize) -> bool {
    SOLVER
        .with_borrow_mut(|s| {
            let mut matrix = SparseMatrix::new(size, size, true).ok()?;
            DATA.with_borrow(|data| {
                if data.len() % 4 != 0 {
                    return None;
                }
                for e in data.as_chunks::<4>().0 {
                    matrix
                        .set_element(index(e[0])?, index(e[1])?, e[2], e[3], false)
                        .ok()?;
                }
                Some(())
            })?;
            s.as_mut()?.set_matrix(matrix).ok()
        })
        .is_some()
}

/// Setup: 1 when factored, 2 when the factorization failed, 0 without a matrix.
#[no_mangle]
pub extern "C" fn complex_ls_setup() -> u32 {
    SOLVER
        .with_borrow_mut(|s| {
            let s = s.as_mut()?;
            s.matrix()?;
            Some(1 + u32::from(s.setup().is_err()))
        })
        .unwrap_or(0)
}

/// Solve for the real then the imaginary parts in the input. Writes x in the same layout, the residual norm and whether the
/// matrix is rank deficient.
#[no_mangle]
pub extern "C" fn complex_ls_solve() -> usize {
    let values = SOLVER.with_borrow_mut(|s| {
        let s = s.as_mut()?;
        DATA.with_borrow(|data| {
            let n = data.len() / 2;
            let (real, imaginary) = data.split_at(n);
            s.solve(real, imaginary).ok()?;
            let mut v = s.solution().concat();
            v.push(s.residual_norm(real, imaginary)?);
            v.push(f64::from(s.is_rank_deficient()));
            Some(v)
        })
    });
    values.map_or(0, |v| {
        let n = v.len();
        DATA.set(v);
        n
    })
}

/// Text 0 is the log of the last call, 1 the error message.
#[no_mangle]
pub extern "C" fn complex_ls_text(field: u32) -> i32 {
    SOLVER
        .with_borrow(|s| {
            let s = s.as_ref()?;
            let value = if field == 0 {
                s.log()
            } else {
                s.error_message()
            };
            INPUT.set(value.as_bytes().to_vec());
            i32::try_from(value.len()).ok()
        })
        .unwrap_or(-1)
}
