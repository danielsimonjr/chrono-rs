//! Reusable row-major sparsity following Chrono's ChSparsityPatternLearner.
//! Structural entries survive cancellation and explicit zero writes.
use crate::linear::{CsrMatrix, LinearError};
use std::sync::Arc;

mod dynamic;
pub use dynamic::SparseMatrix;

#[derive(Debug)]
struct Structure {
    columns: usize,
    offsets: Vec<usize>,
    indices: Vec<usize>,
    // Original write index -> slot in the compressed values array.
    slots: Vec<usize>,
}

/// Immutable compressed pattern, shareable across independently filled matrices.
#[derive(Clone, Debug)]
pub struct SparsityPattern(Arc<Structure>);

impl SparsityPattern {
    /// Learn from zero-based coordinates in assembly order. Repeated writes
    /// occupy one structural entry, even if their values later sum to zero.
    pub fn learn(rows: usize, columns: usize, entries: &[[usize; 2]]) -> Result<Self, LinearError> {
        if rows == 0 || columns == 0 {
            return Err(LinearError::InvalidInput);
        }
        if entries.iter().any(|&[r, c]| r >= rows || c >= columns) {
            return Err(LinearError::InvalidEntry);
        }
        let size = rows.checked_add(1).ok_or(LinearError::StorageLimit)?;
        let mut offsets = Vec::new();
        offsets
            .try_reserve_exact(size)
            .map_err(|_| LinearError::StorageLimit)?;
        offsets.resize(size, 0);
        let mut order: Vec<_> = (0..entries.len()).collect();
        order.sort_unstable_by_key(|&i| entries[i]);
        let mut slots = vec![0; entries.len()];
        let mut indices = Vec::new();
        for group in order.chunk_by(|&i, &j| entries[i] == entries[j]) {
            let [row, column] = entries[group[0]];
            for &i in group {
                slots[i] = indices.len();
            }
            indices.push(column);
            offsets[row + 1] += 1;
        }
        for i in 0..rows {
            offsets[i + 1] += offsets[i];
        }
        Ok(Self(Arc::new(Structure {
            columns,
            offsets,
            indices,
            slots,
        })))
    }

    pub fn rows(&self) -> usize {
        self.0.offsets.len() - 1
    }
    pub fn columns(&self) -> usize {
        self.0.columns
    }
    /// CSR row boundaries, including the final entry count.
    pub fn offsets(&self) -> &[usize] {
        &self.0.offsets
    }
    /// Sorted, unique column indices within each row.
    pub fn indices(&self) -> &[usize] {
        &self.0.indices
    }

    /// Create a zero matrix sharing the learned structure.
    pub fn apply(&self) -> FixedMatrix {
        FixedMatrix {
            pattern: self.clone(),
            values: vec![0.; self.indices().len()],
            scratch: Vec::new(),
        }
    }
}

/// Numeric values on a fixed pattern. Out-of-pattern writes are rejected.
#[derive(Clone, Debug)]
pub struct FixedMatrix {
    pattern: SparsityPattern,
    values: Vec<f64>,
    scratch: Vec<f64>,
}

impl FixedMatrix {
    pub fn pattern(&self) -> &SparsityPattern {
        &self.pattern
    }
    /// CSR values, aligned with [SparsityPattern::indices].
    pub fn values(&self) -> &[f64] {
        &self.values
    }
    pub fn clear(&mut self) {
        self.values.fill(0.);
    }

    /// Replace the matrix with one assembly pass in the original coordinate
    /// order. Duplicates add unless overwrite selects last-write-wins.
    /// No sorting or lookup is required. Failure preserves the prior values.
    pub fn assemble(&mut self, values: &[f64], overwrite: bool) -> Result<(), LinearError> {
        let slots = &self.pattern.0.slots;
        if values.len() != slots.len() {
            return Err(LinearError::InvalidInput);
        }
        self.scratch.clear();
        self.scratch.resize(self.values.len(), 0.);
        for (&slot, &value) in slots.iter().zip(values) {
            write(&mut self.scratch[slot], value, overwrite)?;
        }
        std::mem::swap(&mut self.values, &mut self.scratch);
        Ok(())
    }

    /// Write or accumulate a single learned entry without changing the pattern.
    pub fn set_element(
        &mut self,
        row: usize,
        column: usize,
        value: f64,
        overwrite: bool,
    ) -> Result<(), LinearError> {
        if row >= self.pattern.rows() {
            return Err(LinearError::InvalidEntry);
        }
        let offsets = self.pattern.offsets();
        let start = offsets[row];
        let pos = self.pattern.indices()[start..offsets[row + 1]]
            .binary_search(&column)
            .map_err(|_| LinearError::InvalidEntry)?;
        write(&mut self.values[start + pos], value, overwrite)
    }

    /// Chrono PasteMatrix into a prelearned pattern. Every destination,
    /// including entries with zero coefficients, must exist. A failed
    /// overwrite or accumulation leaves this matrix unchanged.
    pub fn paste_matrix(
        &mut self,
        block: &crate::matrix::DenseMatrix,
        row: usize,
        column: usize,
        overwrite: bool,
    ) -> Result<(), LinearError> {
        let pattern = &self.pattern;
        if row > pattern.rows()
            || column > pattern.columns()
            || block.rows() > pattern.rows() - row
            || block.columns() > pattern.columns() - column
        {
            return Err(LinearError::InvalidEntry);
        }
        if block.values().is_empty() {
            return Ok(());
        }
        self.scratch.clone_from(&self.values);
        for (i, values) in block.values().chunks_exact(block.columns()).enumerate() {
            let start = pattern.offsets()[row + i];
            let columns = &pattern.indices()[start..pattern.offsets()[row + i + 1]];
            let offset = columns
                .binary_search(&column)
                .map_err(|_| LinearError::InvalidEntry)?;
            // Sorted unique indices imply a contiguous block between the endpoints.
            if columns.get(offset + values.len() - 1) != Some(&(column + values.len() - 1)) {
                return Err(LinearError::InvalidEntry);
            }
            for (slot, &value) in self.scratch[start + offset..].iter_mut().zip(values) {
                write(slot, value, overwrite)?;
            }
        }
        std::mem::swap(&mut self.values, &mut self.scratch);
        Ok(())
    }

    /// Chrono StreamOut COO layout. Suppress zero entries. Add an extent
    /// record if the pattern misses the last row or the last column.
    pub fn stream_out(&self, one_indexed: bool) -> String {
        self.stream_with_precision(one_indexed, 6)
    }

    /// As stream_out, with C++ defaultfloat significant digits for nonzero values.
    pub fn stream_with_precision(&self, one_indexed: bool, precision: usize) -> String {
        use std::fmt::Write;
        let mut out = String::new();
        let offset = usize::from(one_indexed);
        let p = &self.pattern;
        let last = (p.rows() - 1, p.columns() - 1);
        let mut seen = (false, false);
        for (i, span) in p.offsets().windows(2).enumerate() {
            let range = span[0]..span[1];
            for (&j, &value) in p.indices()[range.clone()].iter().zip(&self.values[range]) {
                seen.0 |= i == last.0;
                seen.1 |= j == last.1;
                if value != 0. {
                    write!(out, "{} {} ", i + offset, j + offset).unwrap();
                    crate::math::stream::write_number(&mut out, value, precision).unwrap();
                    out.push('\n');
                }
            }
        }
        if !seen.0 || !seen.1 {
            writeln!(out, "{} {} 0", last.0 + offset, last.1 + offset).unwrap();
        }
        out
    }

    /// Multiply a rectangular matrix by a dense column vector.
    pub fn multiply(&self, x: &[f64]) -> Result<Vec<f64>, LinearError> {
        if x.len() != self.pattern.columns() || !x.iter().all(|v| v.is_finite()) {
            return Err(LinearError::InvalidInput);
        }
        self.pattern
            .offsets()
            .windows(2)
            .map(|span| {
                // Chrono starts each row at +0, including an empty row.
                let mut sum = 0.;
                for k in span[0]..span[1] {
                    sum += self.values[k] * x[self.pattern.indices()[k]];
                }
                sum.is_finite()
                    .then_some(sum)
                    .ok_or(LinearError::NumericalBreakdown)
            })
            .collect()
    }

    /// Snapshot a square matrix for the sparse solvers. The snapshot may
    /// omit zero values without modifying this matrix's structural entries.
    pub fn to_csr(&self) -> Result<CsrMatrix, LinearError> {
        if self.pattern.rows() != self.pattern.columns() {
            return Err(LinearError::InvalidInput);
        }
        let entries = self
            .pattern
            .offsets()
            .windows(2)
            .enumerate()
            .flat_map(|(row, span)| {
                (span[0]..span[1]).map(move |k| (row, self.pattern.indices()[k], self.values[k]))
            });
        CsrMatrix::from_triplets(self.pattern.rows(), entries)
    }
}

fn write(slot: &mut f64, value: f64, overwrite: bool) -> Result<(), LinearError> {
    if !value.is_finite() {
        return Err(LinearError::InvalidEntry);
    }
    let next = if overwrite { value } else { *slot + value };
    if !next.is_finite() {
        return Err(LinearError::NumericalBreakdown);
    }
    *slot = next;
    Ok(())
}
