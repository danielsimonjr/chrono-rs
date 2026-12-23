//! WebAssembly access to `crate::fea::lu`, LU_factor and LU_solve of ChUtilsFEA.h, for orders 1 to 8. The input
//! buffer holds the row-major matrix, then the right-hand side, as little-endian f64 values.
use super::geometry::{DATA, INPUT};
use crate::fea::lu::lu_factor_with;

/// The largest order: the C++ functions are templates of a fixed size.
const MAX_ORDER: usize = 8;

fn solve<const N: usize>(v: &[f64], quirks: bool) -> Option<Vec<f64>> {
    let a = std::array::from_fn(|i| std::array::from_fn(|j| v[N * i + j]));
    let b = std::array::from_fn(|i| v[N * N + i]);
    let f = lu_factor_with::<N>(&a, quirks)?;
    let x = f.solve(&b)?;
    let mut out = vec![f64::from(u8::from(f.pivoting))];
    out.extend(f.lu.iter().flatten());
    out.extend(f.pivots.iter().map(|&p| p as f64));
    out.extend(x);
    Some(out)
}

/// Factorize and solve a system of order `n` (1 to 8). Output: the pivoting flag, the factors (n²), the pivot rows
/// (n) and the solution (n). Zero for a wrong input size, non-finite values, a matrix with a zero row or, unless
/// `quirks` is 1 (the compiled 1e-20 pivot), an exact zero pivot.
#[no_mangle]
pub extern "C" fn fea_lu_solve(n: u32, quirks: u32) -> usize {
    let n = n as usize;
    if !(1..=MAX_ORDER).contains(&n) || quirks > 1 {
        return 0;
    }
    let values = INPUT.with_borrow(|bytes| {
        (bytes.len() == 8 * (n * n + n)).then(|| {
            bytes
                .as_chunks::<8>()
                .0
                .iter()
                .map(|c| f64::from_le_bytes(*c))
                .collect::<Vec<_>>()
        })
    });
    let Some(v) = values else {
        return 0;
    };
    let out = match n {
        1 => solve::<1>(&v, quirks == 1),
        2 => solve::<2>(&v, quirks == 1),
        3 => solve::<3>(&v, quirks == 1),
        4 => solve::<4>(&v, quirks == 1),
        5 => solve::<5>(&v, quirks == 1),
        6 => solve::<6>(&v, quirks == 1),
        7 => solve::<7>(&v, quirks == 1),
        _ => solve::<8>(&v, quirks == 1),
    };
    out.map_or(0, |out| {
        DATA.with_borrow_mut(|data| {
            data.clear();
            data.extend(out);
            data.len()
        })
    })
}
