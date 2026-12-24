//! Symmetric 3x3 eigenvalues followed by the row-major eigenvector matrix.
use super::geometry::DATA;
use crate::eigen3::symmetric_eigen;

#[no_mangle]
pub extern "C" fn symmetric_eigen3() -> usize {
    DATA.with_borrow_mut(|data| {
        let (rows, tail) = data.as_chunks::<3>();
        let [x, y, z] = rows else {
            return 0;
        };
        if !tail.is_empty() {
            return 0;
        }
        let Some((values, vectors)) = symmetric_eigen([*x, *y, *z]) else {
            return 0;
        };
        data.clear();
        data.extend(values);
        data.extend(vectors.into_iter().flatten());
        data.len()
    })
}
