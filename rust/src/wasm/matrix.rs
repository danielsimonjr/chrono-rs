//! Bounded ChMatrix dense buffers, column-major exchange and archives.
use super::geometry::{index, DATA, INPUT};
use crate::matrix::{
    slice_vector, wrms_norm, DenseMatrix, StorageOrder, MAX_ELEMENTS, MAX_JSON_BYTES,
};

fn order(column_major: u32) -> Option<StorageOrder> {
    match column_major {
        0 => Some(StorageOrder::RowMajor),
        1 => Some(StorageOrder::ColumnMajor),
        _ => None,
    }
}

fn encode(m: DenseMatrix, order: StorageOrder) -> usize {
    let shape = [m.rows() as f64, m.columns() as f64];
    let data = m.into_storage(order);
    DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend(shape);
        out.extend(data);
        out.len()
    })
}

pub(super) fn text(value: String) -> usize {
    let n = value.len();
    INPUT.set(value.into_bytes());
    n
}

pub(super) fn read(rows: usize, columns: usize) -> Option<DenseMatrix> {
    DATA.with_borrow(|data| {
        if data.len() > MAX_ELEMENTS {
            return None;
        }
        DenseMatrix::new(rows, columns, data.clone(), StorageOrder::RowMajor)
    })
}

/// Operation 0 imports column-major, 1 exports, 2 fills diagonal, 3 adds a
/// scalar, 4 maps uniform draws, 5 returns the RMS, 6 weighted RMS and 7
/// slices a vector. Results include rows and columns even for empty shapes.
#[no_mangle]
pub extern "C" fn dense_matrix_op(mode: u32, rows: usize, columns: usize) -> usize {
    let result = DATA.with_borrow(|data| {
        let n = rows.checked_mul(columns)?;
        if rows.max(columns).max(n) > MAX_ELEMENTS || data.len() > MAX_ELEMENTS * 2 {
            return None;
        }
        let (a, b) = data.split_at_checked(n)?;
        let matrix = || DenseMatrix::new(rows, columns, a.to_vec(), StorageOrder::RowMajor);
        let scalar = |x| DenseMatrix::new(1, 1, vec![x], StorageOrder::RowMajor);
        match (mode, b) {
            (0, []) => DenseMatrix::new(rows, columns, a.to_vec(), StorageOrder::ColumnMajor),
            (1, []) => matrix(),
            (2, [value]) => {
                let mut m = matrix()?;
                m.fill_diagonal(*value).then_some(m)
            }
            (3, [value]) => matrix()?.add_scalar(*value),
            (4, [lo, hi]) => DenseMatrix::from_uniform(rows, columns, *lo, *hi, a),
            (5, []) => scalar(matrix()?.rms_norm()?),
            (6, _) if columns == 1 => scalar(wrms_norm(a, b)?),
            (7, _) if columns == 1 && b.len() <= MAX_ELEMENTS => {
                let indices = b.iter().map(|&x| index(x)).collect::<Option<Vec<_>>>()?;
                DenseMatrix::new(
                    indices.len(),
                    1,
                    slice_vector(a, &indices)?,
                    StorageOrder::RowMajor,
                )
            }
            _ => None,
        }
    });
    result.map_or(0, |m| {
        encode(
            m,
            if mode == 1 {
                StorageOrder::ColumnMajor
            } else {
                StorageOrder::RowMajor
            },
        )
    })
}

#[no_mangle]
pub extern "C" fn dense_matrix_load(column_major: u32) -> usize {
    let m = INPUT.with_borrow(|bytes| {
        if bytes.len() > MAX_JSON_BYTES {
            return None;
        }
        DenseMatrix::from_json(std::str::from_utf8(bytes).ok()?, order(column_major)?)
    });
    m.map_or(0, |m| encode(m, StorageOrder::RowMajor))
}

#[no_mangle]
pub extern "C" fn dense_matrix_save(rows: usize, columns: usize, column_major: u32) -> usize {
    let (Some(m), Some(order)) = (read(rows, columns), order(column_major)) else {
        return 0;
    };
    text(m.to_json(order))
}

#[no_mangle]
pub extern "C" fn dense_matrix_stream(rows: usize, columns: usize) -> i32 {
    dense_matrix_stream_precision(rows, columns, 6)
}

#[no_mangle]
pub extern "C" fn dense_matrix_stream_precision(
    rows: usize,
    columns: usize,
    precision: usize,
) -> i32 {
    if precision > 17 {
        return -1;
    }
    read(rows, columns).map_or(-1, |m| text(m.stream_with_precision(precision)) as i32)
}
