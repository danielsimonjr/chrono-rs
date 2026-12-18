//! Sparse solve ABI. INPUT contains little-endian f64 (row, column, value)
//! triplets or vectors. Each Wasm instance stores its most recent successful
//! LU and QR factors independently of one another and of iterative queries.

use super::geometry::{DATA, INPUT};
use crate::linear::{CsrMatrix, KrylovMethod, KrylovOptions, LinearError, SparseLu, SparseQr};
use std::cell::RefCell;

type Triplet = (usize, usize, f64);

thread_local! {
    static QR_FACTOR: RefCell<Option<SparseQr>> = const { RefCell::new(None) };
    static LU_FACTOR: RefCell<Option<(usize, SparseLu)>> = const { RefCell::new(None) };
}

fn error_code(error: LinearError) -> i32 {
    match error {
        LinearError::InvalidEntry => -2,
        LinearError::NumericalBreakdown => -3,
        LinearError::NoConvergence => -4,
        LinearError::StorageLimit => -5,
        LinearError::RankDeficient => -6,
        _ => -1,
    }
}

fn valid_size(n: usize, nnz: usize) -> bool {
    (1..=100_000).contains(&n) && nnz <= 1_000_000
}

fn index(value: f64, n: usize) -> Result<usize, LinearError> {
    if (0.0..n as f64).contains(&value) && value.fract() == 0. {
        Ok(value as usize)
    } else {
        Err(LinearError::InvalidEntry)
    }
}

fn read_entries(matrix: &[u8], rows: usize, columns: usize) -> Result<Vec<Triplet>, LinearError> {
    let mut entries = Vec::with_capacity(matrix.len() / 24);
    for triple in matrix.chunks_exact(24) {
        let row = index(f64::from_le_bytes(triple[..8].try_into().unwrap()), rows)?;
        let col = index(
            f64::from_le_bytes(triple[8..16].try_into().unwrap()),
            columns,
        )?;
        let value = f64::from_le_bytes(triple[16..].try_into().unwrap());
        if !value.is_finite() {
            return Err(LinearError::InvalidEntry);
        }
        entries.push((row, col, value));
    }
    Ok(entries)
}

fn read_vectors(vectors: &[u8]) -> Result<Vec<f64>, LinearError> {
    let vectors: Vec<_> = vectors
        .chunks_exact(8)
        .map(|bytes| f64::from_le_bytes(bytes.try_into().unwrap()))
        .collect();
    if !vectors.iter().all(|v| v.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    Ok(vectors)
}

fn solve(
    input: &[u8],
    n: usize,
    nnz: usize,
    guess: bool,
    options: KrylovOptions,
) -> Result<i32, LinearError> {
    // Dimensions are bounded before multiplying. Require an exact payload to
    // avoid accepting an incomplete triplet or omitted initial guess.
    let count = 3 * nnz + if guess { 2 * n } else { n };
    if input.len() != 8 * count {
        return Err(LinearError::InvalidInput);
    }
    let (matrix, vectors) = input.split_at(24 * nnz);
    let a = CsrMatrix::from_triplets(n, read_entries(matrix, n, n)?)?;
    let vectors = read_vectors(vectors)?;
    let (rhs, initial) = vectors.split_at(n);
    let result = a.solve_krylov(rhs, guess.then_some(initial), options)?;
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([result.iterations as f64, result.relative_residual]);
        out.extend(result.x);
        Ok(out.len() as i32)
    })
}

/// Read triplets, RHS and optional initial guess. Return iterations, relative
/// residual and solution in DATA.
#[no_mangle]
pub extern "C" fn sparse_solve(
    method: u32,
    n: usize,
    nnz: usize,
    guess: bool,
    tolerance: f64,
    max_iterations: usize,
    restart: usize,
    precondition: bool,
) -> i32 {
    if !valid_size(n, nnz)
        || !(1..=100_000).contains(&max_iterations)
        || restart > 256
        || !tolerance.is_finite()
        || tolerance <= 0.
    {
        return -1;
    }
    let method = match method {
        0 if restart > 0 && n * restart.min(n).min(max_iterations) <= 4_000_000 => {
            KrylovMethod::Gmres { restart }
        }
        1 => KrylovMethod::Bicgstab,
        _ => return -1,
    };
    let options = KrylovOptions {
        method,
        tolerance,
        max_iterations,
        precondition,
    };
    INPUT
        .with_borrow(|input| solve(input, n, nnz, guess, options))
        .unwrap_or_else(error_code)
}

fn factor_input(
    rows: usize,
    columns: usize,
    nnz: usize,
    limit: usize,
) -> Result<Vec<Triplet>, LinearError> {
    if !valid_size(rows, nnz) || !(1..=rows).contains(&columns) || !(1..=1_000_000).contains(&limit)
    {
        return Err(LinearError::InvalidInput);
    }
    INPUT.with_borrow(|input| {
        if input.len() != 24 * nnz {
            return Err(LinearError::InvalidInput);
        }
        read_entries(input, rows, columns)
    })
}

fn rhs_input(rows: usize) -> Result<Vec<f64>, LinearError> {
    INPUT.with_borrow(|input| {
        if input.len() != 8 * rows {
            return Err(LinearError::InvalidInput);
        }
        read_vectors(input)
    })
}

/// Read only the triplets. Return the stored entry count. Replace the
/// previous factor only after both assembly and factorization succeed.
#[no_mangle]
pub extern "C" fn sparse_factor(n: usize, nnz: usize, max_entries: usize) -> i32 {
    factor_input(n, n, nnz, max_entries)
        .and_then(|entries| {
            let factor = CsrMatrix::from_triplets(n, entries)?.factor_lu_with_limit(max_entries)?;
            let count = factor.stored_entries();
            LU_FACTOR.with(|slot| slot.replace(Some((n, factor))));
            Ok(count as i32)
        })
        .unwrap_or_else(error_code)
}

/// Read one RHS and write the solution of Ax=b or Aᵀx=b to DATA.
#[no_mangle]
pub extern "C" fn sparse_direct(transpose: bool) -> i32 {
    LU_FACTOR
        .with_borrow(|slot| {
            let (n, factor) = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            let rhs = rhs_input(*n)?;
            let x = if transpose {
                factor.solve_transpose(&rhs)?
            } else {
                factor.solve(&rhs)?
            };
            DATA.with(|out| out.replace(x));
            Ok(*n as i32)
        })
        .unwrap_or_else(error_code)
}

/// Store a reusable QR factor for a square or overdetermined system.
#[no_mangle]
pub extern "C" fn sparse_qr_factor(
    rows: usize,
    columns: usize,
    nnz: usize,
    max_entries: usize,
) -> i32 {
    factor_input(rows, columns, nnz, max_entries)
        .and_then(|entries| {
            let factor = SparseQr::from_triplets_with_limit(rows, columns, entries, max_entries)?;
            let count = factor.stored_entries();
            QR_FACTOR.with(|slot| slot.replace(Some(factor)));
            Ok(count as i32)
        })
        .unwrap_or_else(error_code)
}

/// Read a row-sized RHS. Write the residual norm and one value per column.
#[no_mangle]
pub extern "C" fn sparse_qr_solve() -> i32 {
    QR_FACTOR
        .with_borrow(|slot| {
            let factor = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            let solution = factor.solve(&rhs_input(factor.rows())?)?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                out.push(solution.residual_norm);
                out.extend(solution.x);
            });
            Ok((factor.columns() + 1) as i32)
        })
        .unwrap_or_else(error_code)
}
