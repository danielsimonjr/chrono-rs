//! Growable Chrono sparse matrices and single-record JSON exchange.
use super::{FixedMatrix, LinearError, SparsityPattern};
use crate::vehicle_json::{
    archive_string,
    sparse::{read, MAX_DIM, MAX_ENTRIES},
};
use std::collections::BTreeMap;
use std::fmt::Write;

/// A real row-major `ChSparseMatrix` or complex column-major
/// `ChComplexSparseMatrix`. Explicit zeros and canceled entries remain in
/// the pattern. For repeated assembly on a known pattern use [FixedMatrix].
///
/// [Self::new] supports 1 to 250,000 entries per axis with at most 100,000 occupied
/// slots in total. Complex coefficients are ordered real then imaginary.
/// [Self::default] represents a real 0 × 0 matrix for a system with no active unknowns.
#[derive(Debug, Clone, Default)]
pub struct SparseMatrix {
    rows: usize,
    columns: usize,
    complex: bool,
    // Keyed by outer and inner indices in Chrono's compressed storage order.
    slots: BTreeMap<[usize; 2], [f64; 2]>,
}

impl SparseMatrix {
    pub fn new(rows: usize, columns: usize, complex: bool) -> Result<Self, LinearError> {
        if !(1..=MAX_DIM).contains(&rows) || !(1..=MAX_DIM).contains(&columns) {
            return Err(LinearError::InvalidInput);
        }
        Ok(Self {
            rows,
            columns,
            complex,
            slots: BTreeMap::new(),
        })
    }

    pub fn rows(&self) -> usize {
        self.rows
    }
    pub fn columns(&self) -> usize {
        self.columns
    }
    pub fn is_complex(&self) -> bool {
        self.complex
    }

    fn outer_size(&self) -> usize {
        if self.complex {
            self.columns
        } else {
            self.rows
        }
    }

    fn key(&self, row: usize, col: usize) -> [usize; 2] {
        if self.complex {
            [col, row]
        } else {
            [row, col]
        }
    }

    /// Coordinates and values in storage order, including structural zeros.
    /// The tuple layout also matches `ComplexLu::from_triplets`.
    pub fn entries(&self) -> impl ExactSizeIterator<Item = (usize, usize, f64, f64)> + '_ {
        self.slots.iter().map(|(&[outer, inner], &[re, im])| {
            let [row, col] = self.key(outer, inner);
            (row, col, re, im)
        })
    }

    /// Insert, replace or accumulate at a zero-based coordinate. A real
    /// matrix requires an imaginary part of zero. Invalid writes are atomic.
    pub fn set_element(
        &mut self,
        row: usize,
        column: usize,
        real: f64,
        imaginary: f64,
        overwrite: bool,
    ) -> Result<(), LinearError> {
        if row >= self.rows
            || column >= self.columns
            || !real.is_finite()
            || !imaginary.is_finite()
            || (!self.complex && imaginary != 0.)
        {
            return Err(LinearError::InvalidEntry);
        }
        let key = self.key(row, column);
        let mut value = [real, imaginary];
        if let Some(old) = self.slots.get(&key) {
            if !overwrite {
                value[0] += old[0];
                value[1] += old[1];
                if !value.iter().all(|v| v.is_finite()) {
                    return Err(LinearError::NumericalBreakdown);
                }
            }
        } else if self.slots.len() == MAX_ENTRIES {
            return Err(LinearError::StorageLimit);
        }
        self.slots.insert(key, value);
        Ok(())
    }

    // Transactional block paste used by ChVariables. Count only newly
    // occupied slots against the storage budget, including structural zeros.
    pub(crate) fn overwrite_block(
        &mut self,
        origin: [usize; 2],
        dof: usize,
        diagonal: bool,
        values: &[f64],
        scale: f64,
    ) -> Result<(), LinearError> {
        let [row, col] = origin;
        let width = if diagonal { 1 } else { dof };
        if self.complex
            || dof == 0
            || row > self.rows
            || col > self.columns
            || dof > self.rows - row
            || dof > self.columns - col
            || dof.checked_mul(width) != Some(values.len())
            || !scale.is_finite()
        {
            return Err(LinearError::InvalidInput);
        }
        if values.len() > MAX_ENTRIES {
            return Err(LinearError::StorageLimit);
        }
        let entries = values.iter().enumerate().map(|(i, v)| {
            let r = i / width;
            let c = if diagonal { r } else { i % width };
            ([row + r, col + c], scale * v)
        });
        let mut count = self.slots.len();
        for (key, value) in entries.clone() {
            if !value.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            if !self.slots.contains_key(&key) {
                count += 1;
            }
        }
        if count > MAX_ENTRIES {
            return Err(LinearError::StorageLimit);
        }
        for (key, value) in entries {
            self.slots.insert(key, [value, 0.]);
        }
        Ok(())
    }

    /// Equivalent to `setZeroValues`, preserving all stored coordinates.
    pub fn clear(&mut self) {
        for value in self.slots.values_mut() {
            *value = [0.; 2];
        }
    }

    /// Take a real snapshot preserving all slots in row-major order. Later
    /// assembly passes on this snapshot use that order, with one value per slot.
    pub fn to_fixed(&self) -> Result<FixedMatrix, LinearError> {
        if self.complex {
            return Err(LinearError::InvalidInput);
        }
        let coordinates: Vec<_> = self.slots.keys().copied().collect();
        let mut result = SparsityPattern::learn(self.rows, self.columns, &coordinates)?.apply();
        for (v, pair) in result.values.iter_mut().zip(self.slots.values()) {
            *v = pair[0];
        }
        Ok(result)
    }

    /// Read a single named real or complex Chrono JSON matrix. A type is
    /// required because an empty square matrix carries no type tag.
    /// Reject duplicates, inconsistent counts and out-of-range indices.
    /// Input is limited to 16 MiB and names to 256 UTF-8 bytes.
    pub fn from_json(text: &str, name: &str, complex: bool) -> Result<Self, LinearError> {
        let data = read(text, name, complex).ok_or(LinearError::InvalidInput)?;
        let mut result = if !complex && data.rows == 0 && data.cols == 0 {
            Self::default()
        } else {
            Self::new(data.rows, data.cols, complex)?
        };
        let n = data.values.len();
        if data.reserve.len() != result.outer_size()
            || data.row_indices.len() != n
            || data.col_indices.len() != n
        {
            return Err(LinearError::InvalidInput);
        }
        let mut remaining = data.reserve;
        for ((r, c), v) in data
            .row_indices
            .into_iter()
            .zip(data.col_indices)
            .zip(data.values)
        {
            let key = result.key(r, c);
            if r >= result.rows
                || c >= result.columns
                || remaining[key[0]] == 0
                || result.slots.insert(key, v).is_some()
            {
                return Err(LinearError::InvalidEntry);
            }
            remaining[key[0]] -= 1;
        }
        if remaining.iter().any(|&n| n != 0) {
            return Err(LinearError::InvalidInput);
        }
        Ok(result)
    }

    /// Encode the compressed layout used by `ChSparseMatrixEigenExtensions`.
    pub fn to_json(&self, name: &str) -> Result<String, LinearError> {
        if name.is_empty() || name.len() > 256 {
            return Err(LinearError::InvalidInput);
        }
        let mut reserve = vec![0usize; self.outer_size()];
        for &[outer, _] in self.slots.keys() {
            reserve[outer] += 1;
        }
        let mut out = String::from("{");
        archive_string(&mut out, name).ok_or(LinearError::InvalidInput)?;
        write!(
            out,
            ":{{\"rows\":{},\"cols\":{},\"reserve_sizes\":[",
            self.rows, self.columns
        )
        .unwrap();
        for (i, n) in reserve.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            write!(out, "{n}").unwrap();
        }
        out.push(']');
        for (key, slot) in [
            ("rowIndex", usize::from(self.complex)),
            ("colIndex", usize::from(!self.complex)),
        ] {
            write!(out, ",\"{key}\":[").unwrap();
            for (i, coord) in self.slots.keys().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                write!(out, "{}", coord[slot]).unwrap();
            }
            out.push(']');
        }
        out.push_str(",\"values\":[");
        for (i, [re, im]) in self.slots.values().enumerate() {
            if i > 0 {
                out.push(',');
            }
            if self.complex {
                write!(out, "{{\"real\":{re:?},\"imag\":{im:?}}}").unwrap();
            } else {
                write!(out, "{re:?}").unwrap();
            }
        }
        out.push_str("]}}");
        Ok(out)
    }
}
