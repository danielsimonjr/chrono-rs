//! WebAssembly access to `crate::fea::polar`, the polar decomposition of
//! `ChPolarDecomposition`.
use super::geometry::{DATA, INPUT};
use crate::fea::polar::{polar_decomposition, Options};

/// Input: the nine entries of M, row-major. Output: Q and S row-major, then
/// the determinant (19 values). Zero means the call was rejected.
#[no_mangle]
pub extern "C" fn fea_polar_decomposition(tolerance: f64, compiled_quirks: bool) -> usize {
    // Check the length before reading, so that a large input is not copied.
    let Some(values) = INPUT.with_borrow(|bytes| {
        let (chunks, rest) = bytes.as_chunks::<8>();
        (chunks.len() == 9 && rest.is_empty())
            .then(|| std::array::from_fn::<f64, 9, _>(|k| f64::from_le_bytes(chunks[k])))
    }) else {
        return 0;
    };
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
