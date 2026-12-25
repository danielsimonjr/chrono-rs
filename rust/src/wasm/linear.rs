//! Sparse solve ABI. INPUT uses little-endian f64 for indices and values.
//! Each Wasm instance retains independent real LU, QR and complex LU factors.
//! Harmonic response uses the same complex factor slot as general systems.

use super::geometry::{DATA, INPUT};
use crate::harmonic;
use crate::linear::{
    ComplexLu, CsrMatrix, KrylovMethod, KrylovOptions, KrylovSolution, LinearError, SparseLu,
    SparseQr,
};
use std::cell::RefCell;

mod direct;

type Triplet = (usize, usize, f64);

thread_local! {
    static COMPLEX_FACTOR: RefCell<Option<ComplexLu>> = const { RefCell::new(None) };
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

// A complex entry extends a real triplet by one imaginary component.
fn read_entry(bytes: &[u8], rows: usize, columns: usize) -> Result<Triplet, LinearError> {
    let row = index(f64::from_le_bytes(bytes[..8].try_into().unwrap()), rows)?;
    let col = index(
        f64::from_le_bytes(bytes[8..16].try_into().unwrap()),
        columns,
    )?;
    let value = f64::from_le_bytes(bytes[16..24].try_into().unwrap());
    if !value.is_finite() {
        return Err(LinearError::InvalidEntry);
    }
    Ok((row, col, value))
}

fn read_entries(matrix: &[u8], rows: usize, columns: usize) -> Result<Vec<Triplet>, LinearError> {
    matrix
        .as_chunks::<24>()
        .0
        .iter()
        .map(|bytes| read_entry(bytes, rows, columns))
        .collect()
}

fn read_vectors(vectors: &[u8]) -> Result<Vec<f64>, LinearError> {
    let vectors: Vec<_> = vectors
        .as_chunks::<8>()
        .0
        .iter()
        .map(|bytes| f64::from_le_bytes(*bytes))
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
        out.push(result.residual);
        Ok(out.len() as i32)
    })
}

/// `KrylovSolution::verbose_line` of the result that the last [sparse_solve] left in the result block, in the
/// byte buffer. Returns the length, or -1 without a result.
#[no_mangle]
pub extern "C" fn sparse_solve_report() -> i32 {
    DATA.with_borrow(|d| match (d.first(), d.last()) {
        (Some(&n), Some(&residual)) if d.len() > 3 && n >= 0. && residual.is_finite() => {
            let last = KrylovSolution {
                x: Vec::new(),
                iterations: n as usize,
                relative_residual: d[1],
                residual,
            };
            Some(last.verbose_line())
        }
        _ => None,
    })
    .map_or(-1, super::mesh_io::text)
}

/// Read triplets, RHS and optional initial guess. Return iterations, relative
/// residual, solution and absolute residual `||b - A x||` in DATA. `absolute_tolerance`
/// is [KrylovOptions::absolute_tolerance] (`SetAbsRes`, 0 for none).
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
    absolute_tolerance: f64,
) -> i32 {
    if !valid_size(n, nnz)
        || !(1..=100_000).contains(&max_iterations)
        || restart > 256
        || !tolerance.is_finite()
        || tolerance <= 0.
        || !absolute_tolerance.is_finite()
        || absolute_tolerance < 0.
    {
        return -1;
    }
    let method = match method {
        0 if restart > 0
            && n * (restart.min(n).min(max_iterations) + 1)
                <= crate::linear::ITERATIVE_LS_MAX_BASIS =>
        {
            KrylovMethod::Gmres { restart }
        }
        1 => KrylovMethod::Bicgstab,
        _ => return -1,
    };
    let options = KrylovOptions {
        method,
        tolerance,
        absolute_tolerance,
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

fn valid_complex_size(n: usize, nnz: usize, max_entries: usize) -> bool {
    (1..=50_000).contains(&n) && nnz <= 250_000 && (1..=1_000_000).contains(&max_entries)
}

fn store_complex(factor: ComplexLu) -> i32 {
    let count = factor.stored_entries();
    COMPLEX_FACTOR.with(|slot| slot.replace(Some(factor)));
    count as i32
}

/// Read (row, column, real, imaginary) quadruples and factor a complex matrix.
#[no_mangle]
pub extern "C" fn sparse_complex_factor(n: usize, nnz: usize, max_entries: usize) -> i32 {
    if !valid_complex_size(n, nnz, max_entries) {
        return -1;
    }
    INPUT
        .with_borrow(|input| {
            if input.len() != 32 * nnz {
                return Err(LinearError::InvalidInput);
            }
            let mut entries = Vec::with_capacity(nnz);
            for bytes in input.as_chunks::<32>().0 {
                let (row, col, real) = read_entry(bytes, n, n)?;
                let imaginary = f64::from_le_bytes(bytes[24..].try_into().unwrap());
                if !imaginary.is_finite() {
                    return Err(LinearError::InvalidEntry);
                }
                entries.push((row, col, real, imaginary));
            }
            ComplexLu::from_triplets_with_limit(n, entries, max_entries)
        })
        .map(store_complex)
        .unwrap_or_else(error_code)
}

/// Read real stiffness triplets followed by real mass triplets. A successful
/// factorization replaces the previous complex system.
#[no_mangle]
pub extern "C" fn sparse_harmonic_factor(
    n: usize,
    nk: usize,
    nm: usize,
    frequency: f64,
    alpha: f64,
    beta: f64,
    max_entries: usize,
) -> i32 {
    let Some(nnz) = nk.checked_add(nm) else {
        return -1;
    };
    if !valid_complex_size(n, nnz, max_entries) {
        return -1;
    }
    INPUT
        .with_borrow(|input| {
            if input.len() != 24 * nnz {
                return Err(LinearError::InvalidInput);
            }
            let (stiffness, mass) = input.split_at(24 * nk);
            let k = read_entries(stiffness, n, n)?;
            let m = read_entries(mass, n, n)?;
            harmonic::factor_sparse(n, &k, &m, frequency, alpha, beta, max_entries)
        })
        .map(store_complex)
        .unwrap_or_else(error_code)
}

/// Read and write the real components followed by the imaginary components.
/// Set adjoint to solve against the conjugate transpose of the stored system.
#[no_mangle]
pub extern "C" fn sparse_complex_solve(adjoint: bool) -> i32 {
    COMPLEX_FACTOR
        .with_borrow(|slot| {
            let factor = slot.as_ref().ok_or(LinearError::InvalidInput)?;
            let n = factor.size();
            let rhs = rhs_input(2 * n)?;
            let (real, imaginary) = rhs.split_at(n);
            let (mut x, y) = if adjoint {
                factor.solve_adjoint(real, imaginary)?
            } else {
                factor.solve(real, imaginary)?
            };
            x.extend(y);
            DATA.with(|out| out.replace(x));
            Ok((2 * n) as i32)
        })
        .unwrap_or_else(error_code)
}

/// Solve a bounded full-rank square system. INPUT = triplets then RHS.
/// DATA = solution in original order followed by zero-based pivot columns.
#[no_mangle]
pub extern "C" fn sparse_ordered_qr(n: usize, nnz: usize) -> i32 {
    if !(1..=crate::linear::ORDERED_QR_LIMIT).contains(&n) || nnz > 65536 {
        return -1;
    }
    INPUT
        .with_borrow(|input| {
            if input.len() != 8 * (3 * nnz + n) {
                return Err(LinearError::InvalidInput);
            }
            let (matrix, vector) = input.split_at(24 * nnz);
            let entries = read_entries(matrix, n, n)?;
            let result = crate::linear::solve_ordered_qr(entries, &read_vectors(vector)?)?;
            DATA.with_borrow_mut(|out| {
                *out = result.x;
                out.extend(result.columns.into_iter().map(|i| i as f64));
                Ok(out.len() as i32)
            })
        })
        .unwrap_or_else(error_code)
}
