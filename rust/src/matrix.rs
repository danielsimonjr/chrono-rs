// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Dense values corresponding to `ChMatrix.h` and Eigen extensions.
//!
//! Use [DenseMatrix] for dynamic dimensions or [crate::mbd_matrix::Matrix]
//! for statically sized matrices. Both use logical rows internally. Select
//! [StorageOrder] explicitly for flat data and standalone JSON exchange.
//! Sparse blocks can be inserted with [crate::sparsity::FixedMatrix::paste_matrix].

mod single;
pub use single::Mat6f;

use crate::{mbd_matrix::Matrix, vehicle_json::Object};
use std::fmt::Write;

const VERSION: &str = "_version_N6chrono26ChMatrix_dense_version_tagE";
/// Maximum dimension and total number of values in a dense operation.
pub const MAX_ELEMENTS: usize = 262_144;
/// Enough space for all entries as round-trip JSON doubles.
pub const MAX_JSON_BYTES: usize = 8 * 1024 * 1024;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StorageOrder {
    #[default]
    RowMajor,
    ColumnMajor,
}

/// Finite, rectangular values. Empty rows and columns are supported.
#[derive(Clone, Debug, PartialEq)]
pub struct DenseMatrix {
    rows: usize,
    columns: usize,
    data: Vec<f64>,
}

// Same permutation for dynamic buffers and Eigen's fixed ChMatrix43.
pub(crate) fn column_index(row: usize, column: usize, rows: usize) -> usize {
    column * rows + row
}

fn size(rows: usize, columns: usize) -> Option<usize> {
    let n = rows.checked_mul(columns)?;
    (rows.max(columns).max(n) <= MAX_ELEMENTS).then_some(n)
}

fn row_index(k: usize, rows: usize, cols: usize) -> usize {
    (k % rows) * cols + k / rows
}

fn finite(data: &[f64]) -> bool {
    data.len() <= MAX_ELEMENTS && data.iter().all(|x| x.is_finite())
}

impl DenseMatrix {
    /// Read a rectangular data buffer, converting column-major storage once.
    pub fn new(
        rows: usize,
        columns: usize,
        mut data: Vec<f64>,
        order: StorageOrder,
    ) -> Option<Self> {
        let n = size(rows, columns)?;
        if n != data.len() || !finite(&data) {
            return None;
        }
        if order == StorageOrder::ColumnMajor && rows > 1 && columns > 1 {
            data = (0..n)
                .map(|k| data[column_index(k / columns, k % columns, rows)])
                .collect();
        }
        Some(Self {
            rows,
            columns,
            data,
        })
    }

    pub fn rows(&self) -> usize {
        self.rows
    }
    pub fn columns(&self) -> usize {
        self.columns
    }
    /// Borrow the row-major coefficients.
    pub fn values(&self) -> &[f64] {
        &self.data
    }

    pub fn into_storage(self, order: StorageOrder) -> Vec<f64> {
        if order == StorageOrder::RowMajor || self.rows <= 1 || self.columns <= 1 {
            return self.data;
        }
        (0..self.data.len())
            .map(|k| self.data[row_index(k, self.rows, self.columns)])
            .collect()
    }

    pub fn from_fixed<const R: usize, const C: usize>(m: &Matrix<R, C>) -> Option<Self> {
        size(R, C)?;
        Self::new(R, C, m.0.as_flattened().to_vec(), StorageOrder::RowMajor)
    }

    pub fn to_fixed<const R: usize, const C: usize>(&self) -> Option<Matrix<R, C>> {
        if (R, C) != (self.rows, self.columns) {
            return None;
        }
        Some(Matrix(std::array::from_fn(|i| {
            std::array::from_fn(|j| self.data[i * C + j])
        })))
    }

    /// Replace the main diagonal, leaving other entries unchanged.
    pub fn fill_diagonal(&mut self, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        for i in 0..self.rows.min(self.columns) {
            self.data[i * self.columns + i] = value;
        }
        true
    }

    /// Apply fillRandom's range mapping to supplied uniform draws from
    /// `[0,1]` in logical row order. This avoids relying on libc's global RNG.
    pub fn from_uniform(
        rows: usize,
        columns: usize,
        min: f64,
        max: f64,
        samples: &[f64],
    ) -> Option<Self> {
        if size(rows, columns)? != samples.len()
            || !min.is_finite()
            || !max.is_finite()
            || !(max - min).is_finite()
            || !samples.iter().all(|s| (0.0..=1.).contains(s))
        {
            return None;
        }
        let data = samples.iter().map(|s| s * (max - min) + min).collect();
        Self::new(rows, columns, data, StorageOrder::RowMajor)
    }

    /// Componentwise matrix + scalar or scalar + matrix.
    pub fn add_scalar(&self, value: f64) -> Option<Self> {
        if !value.is_finite() {
            return None;
        }
        let data = self.data.iter().map(|x| x + value).collect();
        Self::new(self.rows, self.columns, data, StorageOrder::RowMajor)
    }

    pub fn rms_norm(&self) -> Option<f64> {
        rms(&self.data, None)
    }

    /// Chrono StreamOut with the standard stream default of six significant digits.
    pub fn stream_out(&self) -> String {
        self.stream_with_precision(6)
    }

    /// Rows in the classic locale with C++ defaultfloat precision.
    pub fn stream_with_precision(&self, precision: usize) -> String {
        let mut out = String::new();
        for i in 0..self.rows {
            for j in 0..self.columns {
                if j > 0 {
                    out.push(' ');
                }
                crate::math::stream::write_number(
                    &mut out,
                    self.data[i * self.columns + j],
                    precision,
                )
                .unwrap();
            }
            out.push('\n');
        }
        out
    }

    /// Read one standalone `CHNVP(matrix)` from Chrono's version 1 JSON
    /// archive. The archive does not identify the Eigen storage order.
    pub fn from_json(text: &str, order: StorageOrder) -> Option<Self> {
        if text.len() > MAX_JSON_BYTES {
            return None;
        }
        let root = Object::parse_archive(text)?;
        let m = root.object("matrix")?;
        if !root.only_keys(&["matrix"])
            || !m.only_keys(&[VERSION, "rows", "columns", "data"])
            || m.id(VERSION)? != 1
        {
            return None;
        }
        let rows = m.id("rows")? as usize;
        let columns = m.id("columns")? as usize;
        let values = m.numbers("data")?;
        if values.len() != size(rows, columns)? {
            return None;
        }
        Self::new(rows, columns, values.to_vec(), order)
    }

    /// Write standalone JSON with data in the order expected by the C++ reader.
    pub fn to_json(&self, order: StorageOrder) -> String {
        let (rows, cols) = (self.rows, self.columns);
        let mut out =
            format!(r#"{{"matrix":{{"{VERSION}":1,"rows":{rows},"columns":{cols},"data":["#);
        for k in 0..self.data.len() {
            if k > 0 {
                out.push(',');
            }
            let i = match order {
                StorageOrder::RowMajor => k,
                StorageOrder::ColumnMajor => row_index(k, rows, cols),
            };
            write!(out, "{:?}", self.data[i]).unwrap();
        }
        out.push_str("]}}");
        out
    }
}

fn rms(values: &[f64], weights: Option<&[f64]>) -> Option<f64> {
    if values.is_empty() {
        return Some(0.);
    }
    let sum: f64 = values
        .iter()
        .enumerate()
        .map(|(i, v)| {
            let x = weights.map_or(*v, |w| *v * w[i]);
            x * x
        })
        .sum();
    let result = (sum / values.len() as f64).sqrt();
    result.is_finite().then_some(result)
}

/// Weighted RMS for a column or row vector. Weights multiply entries before
/// squaring. Equal-length empty inputs yield zero.
pub fn wrms_norm(values: &[f64], weights: &[f64]) -> Option<f64> {
    if values.len() != weights.len() || !finite(values) || !finite(weights) {
        return None;
    }
    rms(values, Some(weights))
}

/// Chrono SliceVector. Indices are zero-based. Preserve order and duplicates.
pub fn slice_vector(values: &[f64], indices: &[usize]) -> Option<Vec<f64>> {
    if !finite(values) || indices.len() > MAX_ELEMENTS {
        return None;
    }
    indices.iter().map(|&i| values.get(i).copied()).collect()
}
