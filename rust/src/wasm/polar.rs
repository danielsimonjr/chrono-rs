//! WebAssembly access to `crate::fea::polar`, the polar decomposition of
//! `ChPolarDecomposition`.
use super::geometry::{DATA, INPUT};
use crate::fea::polar::{polar_decomposition, Options};

/// Input: the nine entries of M, row-major. Output: Q and S row-major, then
/// the determinant (19 values). Zero means the call was rejected.
#[no_mangle]
pub extern "C" fn fea_polar_decomposition(tolerance: f64, compiled_quirks: bool) -> usize {
    let values: Vec<f64> = INPUT.with_borrow(|bytes| {
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    });
    if values.len() != 9 {
        return 0;
    }
    let m = std::array::from_fn(|i| std::array::from_fn(|j| values[3 * i + j]));
    let options = Options {
        tolerance,
        compiled_quirks,
    };
    let Some(p) = polar_decomposition(&m, options) else {
        return 0;
    };
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(p.q.iter().chain(&p.s).flatten());
        data.push(p.det);
        data.len()
    })
}
