// Copyright (c) 2025 projectchrono.org. BSD license, see LICENSE.
//! `ChUtilsHDF5`: `ReadDouble`, `ReadVector` and `ReadMatrix` on the in-memory reader
//! of [crate::hdf5]. Values are converted to `f64` as `H5::PredType::NATIVE_DOUBLE`
//! converts them.
//!
//! The C++ functions size their buffers from a two-element `dims` array, so a rank-1
//! dataset yields an empty vector or matrix after writing past a zero-length buffer,
//! a rank of 3 or more writes past `dims`, and `ReadDouble` reads every element of a
//! non-scalar dataset into one `double`. By default these inputs give the documented
//! results (a rank-1 dataset is a vector, or a matrix with one column) or an error;
//! [Quirks::compiled] reproduces the values that the compiled code returns.
use crate::hdf5::{Datatype, Error, File, Result};

/// Choice between documented and compiled results for inputs the C++ mishandles.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Quirks {
    /// Scalar and rank-1 datasets read as empty vectors and matrices, and `ReadDouble`
    /// keeps the first of several elements, as compiled (ChUtilsHDF5.cpp:33-37, 51-59
    /// and 83-93).
    pub compiled: bool,
}

/// Rows, columns and row-major values of `ReadMatrix`.
#[derive(Clone, Debug, PartialEq)]
pub struct MatrixData {
    pub rows: usize,
    pub columns: usize,
    pub values: Vec<f64>,
}

fn shape2(shape: &[u64], quirks: Quirks) -> Result<(usize, usize)> {
    let dim = |d: u64| usize::try_from(d).map_err(|_| Error::Limit("dimension"));
    match *shape {
        [] if quirks.compiled => Ok((0, 0)),
        [] => Ok((1, 1)),
        [n] if quirks.compiled => Ok((dim(n)?, 0)),
        [n] => Ok((dim(n)?, 1)),
        [r, c] => Ok((dim(r)?, dim(c)?)),
        _ => Err(Error::Unsupported("ChUtilsHDF5 dataset of rank above 2")),
    }
}

/// `ReadDouble(file, name)`: a single little-endian `float` or `double` element. Other
/// types throw `"Incorrect data type"` in C++ and give [Error::Type] here.
pub fn read_double(file: &File, name: &str, quirks: Quirks) -> Result<f64> {
    let set = file.dataset(name)?;
    if !matches!(
        set.datatype,
        Datatype::Float {
            big_endian: false,
            ..
        }
    ) {
        return Err(Error::Type("Incorrect data type"));
    }
    shape2(&set.shape, Quirks::default())?;
    let values = file.read(&set)?.to_f64()?;
    match values.as_slice() {
        [v] => Ok(*v),
        [v, ..] if quirks.compiled => Ok(*v),
        _ => Err(Error::Type(
            "ReadDouble of a dataset without exactly one element",
        )),
    }
}

/// `ReadVector(file, name)`: all elements of a rank 0 to 2 numeric dataset, row-major.
pub fn read_vector(file: &File, name: &str, quirks: Quirks) -> Result<Vec<f64>> {
    let set = file.dataset(name)?;
    let (rows, columns) = shape2(&set.shape, quirks)?;
    let values = file.read(&set)?.to_f64()?;
    Ok(if rows * columns == 0 {
        Vec::new()
    } else {
        values
    })
}

/// `ReadMatrix(file, name)`: a rank 0 to 2 numeric dataset as a matrix.
pub fn read_matrix(file: &File, name: &str, quirks: Quirks) -> Result<MatrixData> {
    let set = file.dataset(name)?;
    let (rows, columns) = shape2(&set.shape, quirks)?;
    let values = file.read(&set)?.to_f64()?;
    if rows * columns == 0 {
        return Ok(MatrixData {
            rows,
            columns,
            values: Vec::new(),
        });
    }
    Ok(MatrixData {
        rows,
        columns,
        values,
    })
}
