//! Sparse solve ABI. INPUT contains little-endian f64 (row, column, value)
//! triplets, the right hand side and optionally the initial solution.
//! Success writes [iterations, relative residual, solution...] to DATA.

use super::geometry::{DATA, INPUT};
use crate::linear::{CsrMatrix, KrylovMethod, KrylovOptions, LinearError};

fn index(value: f64, n: usize) -> Result<usize, LinearError> {
    if (0.0..n as f64).contains(&value) && value.fract() == 0. {
        Ok(value as usize)
    } else {
        Err(LinearError::InvalidEntry)
    }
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
    let mut entries = Vec::with_capacity(nnz);
    for triple in matrix.chunks_exact(24) {
        let row = index(f64::from_le_bytes(triple[..8].try_into().unwrap()), n)?;
        let col = index(f64::from_le_bytes(triple[8..16].try_into().unwrap()), n)?;
        let value = f64::from_le_bytes(triple[16..].try_into().unwrap());
        if !value.is_finite() {
            return Err(LinearError::InvalidEntry);
        }
        entries.push((row, col, value));
    }
    let a = CsrMatrix::from_triplets(n, entries)?;
    let vectors: Vec<_> = vectors
        .chunks_exact(8)
        .map(|bytes| f64::from_le_bytes(bytes.try_into().unwrap()))
        .collect();
    if !vectors.iter().all(|v| v.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let (rhs, initial) = vectors.split_at(n);
    let result = a.solve_krylov(rhs, guess.then_some(initial), options)?;
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([result.iterations as f64, result.relative_residual]);
        out.extend(result.x);
        Ok(out.len() as i32)
    })
}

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
    if !(1..=100_000).contains(&n)
        || nnz > 1_000_000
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
        .unwrap_or_else(|error| match error {
            LinearError::InvalidEntry => -2,
            LinearError::NumericalBreakdown => -3,
            LinearError::NoConvergence => -4,
            _ => -1,
        })
}
