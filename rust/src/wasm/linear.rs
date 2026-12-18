//! Sparse solve ABI. INPUT contains little-endian f64 (row, column, value)
//! triplets or vectors. The last successful LU factor belongs to the Wasm
//! instance and is independent of iterative solver queries.

use super::geometry::{DATA, INPUT};
use crate::linear::{CsrMatrix, KrylovMethod, KrylovOptions, LinearError, SparseLu};
use std::cell::RefCell;

thread_local! {
    static FACTOR: RefCell<Option<(usize, SparseLu)>> = const { RefCell::new(None) };
}

fn error_code(error: LinearError) -> i32 {
    match error {
        LinearError::InvalidEntry => -2,
        LinearError::NumericalBreakdown => -3,
        LinearError::NoConvergence => -4,
        LinearError::StorageLimit => -5,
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

fn read_matrix(matrix: &[u8], n: usize) -> Result<CsrMatrix, LinearError> {
    let mut entries = Vec::with_capacity(matrix.len() / 24);
    for triple in matrix.chunks_exact(24) {
        let row = index(f64::from_le_bytes(triple[..8].try_into().unwrap()), n)?;
        let col = index(f64::from_le_bytes(triple[8..16].try_into().unwrap()), n)?;
        let value = f64::from_le_bytes(triple[16..].try_into().unwrap());
        if !value.is_finite() {
            return Err(LinearError::InvalidEntry);
        }
        entries.push((row, col, value));
    }
    CsrMatrix::from_triplets(n, entries)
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
    let a = read_matrix(matrix, n)?;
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

/// Read only the triplets. Return the stored entry count. Replace the
/// previous factor only after both assembly and factorization succeed.
#[no_mangle]
pub extern "C" fn sparse_factor(n: usize, nnz: usize, max_entries: usize) -> i32 {
    if !valid_size(n, nnz) || !(1..=1_000_000).contains(&max_entries) {
        return -1;
    }
    INPUT
        .with_borrow(|input| {
            if input.len() != 24 * nnz {
                return Err(LinearError::InvalidInput);
            }
            let factor = read_matrix(input, n)?.factor_lu_with_limit(max_entries)?;
            let count = factor.stored_entries();
            FACTOR.with(|slot| slot.replace(Some((n, factor))));
            Ok(count as i32)
        })
        .unwrap_or_else(error_code)
}

/// Read one RHS and write the solution of Ax=b or Aᵀx=b to DATA.
#[no_mangle]
pub extern "C" fn sparse_direct(transpose: bool) -> i32 {
    FACTOR
        .with_borrow(|slot| {
            let (n, factor) = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            let rhs = INPUT.with_borrow(|input| {
                if input.len() != 8 * n {
                    return Err(LinearError::InvalidInput);
                }
                read_vectors(input)
            })?;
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
