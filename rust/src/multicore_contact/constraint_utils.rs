// Copyright (c) 2016 projectchrono.org. BSD license, see LICENSE.
//! The matrix helpers of ChConstraintUtils.h on a small sparse matrix, for
//! a caller that builds constraint rows of its own. The steps of
//! [`super::system`] store their rows directly ([`super::constraints`]).

use crate::math::{Quat, Vec3};
use std::collections::BTreeMap;

/// Most stored entries of one [`ConstraintMatrix`].
pub const MAX_CONSTRAINT_ENTRIES: usize = 1 << 16;

/// A sparse matrix that the helpers fill (Eigen `SparseMatrix` in C++).
/// `append` helpers and the column helpers insert new entries (`insert`);
/// `set` and `weak` helpers write an entry whether it is stored or not
/// (`coeffRef`). Every helper returns false, with the matrix unchanged, for
/// an entry out of range, an insertion where an entry is stored (undefined
/// in C++), a value that is not finite or more than
/// [`MAX_CONSTRAINT_ENTRIES`] entries.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstraintMatrix {
    rows: usize,
    cols: usize,
    entries: BTreeMap<(usize, usize), f64>,
}

fn three(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn six(a: Vec3, b: Vec3) -> [f64; 6] {
    [a.x, a.y, a.z, b.x, b.y, b.z]
}

impl ConstraintMatrix {
    /// An empty matrix of `rows` rows and `cols` columns.
    pub fn new(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            entries: BTreeMap::new(),
        }
    }

    /// The stored entries (row, column, value) by row, then by column.
    pub fn entries(&self) -> Vec<(usize, usize, f64)> {
        self.entries.iter().map(|(&(r, c), &v)| (r, c, v)).collect()
    }

    // Write `values` at (row + i dr, col + i dc); `insert` refuses a stored
    // entry.
    fn write(
        &mut self,
        (row, col): (usize, usize),
        (dr, dc): (usize, usize),
        values: &[f64],
        insert: bool,
    ) -> bool {
        let place = |i: usize| {
            let r = row.checked_add(i * dr).filter(|&r| r < self.rows)?;
            let c = col.checked_add(i * dc).filter(|&c| c < self.cols)?;
            Some((r, c))
        };
        let Some(places) = (0..values.len()).map(place).collect::<Option<Vec<_>>>() else {
            return false;
        };
        let stored = places
            .iter()
            .filter(|p| self.entries.contains_key(p))
            .count();
        if (insert && stored > 0)
            || self.entries.len() + places.len() - stored > MAX_CONSTRAINT_ENTRIES
            || values.iter().any(|v| !v.is_finite())
        {
            return false;
        }
        self.entries
            .extend(places.into_iter().zip(values.iter().copied()));
        true
    }

    /// `SetRow3`: `a` at three columns of a row.
    pub fn set_row3(&mut self, row: usize, col: usize, a: Vec3) -> bool {
        self.write((row, col), (0, 1), &three(a), false)
    }

    /// `SetRow6`: `a`, then `b`, at six columns of a row.
    pub fn set_row6(&mut self, row: usize, col: usize, a: Vec3, b: Vec3) -> bool {
        self.write((row, col), (0, 1), &six(a, b), false)
    }

    /// `AppendRow3` with one value: new entries of `init` at three columns.
    pub fn append_row3(&mut self, row: usize, col: usize, init: f64) -> bool {
        self.write((row, col), (0, 1), &[init; 3], true)
    }

    /// `AppendRow6`: new entries of `init` at six columns.
    pub fn append_row6(&mut self, row: usize, col: usize, init: f64) -> bool {
        self.write((row, col), (0, 1), &[init; 6], true)
    }

    /// `AppendRow3Weak`: `init` at three columns, stored or not.
    pub fn append_row3_weak(&mut self, row: usize, col: usize, init: f64) -> bool {
        self.write((row, col), (0, 1), &[init; 3], false)
    }

    /// `AppendRow6Weak`: `init` at six columns, stored or not.
    pub fn append_row6_weak(&mut self, row: usize, col: usize, init: f64) -> bool {
        self.write((row, col), (0, 1), &[init; 6], false)
    }

    /// `SetRow3Weak`: the components of `a` that are not zero at three
    /// columns; a zero component leaves its entry as it is.
    pub fn set_row3_weak(&mut self, row: usize, col: usize, a: Vec3) -> bool {
        let mut next = self.clone();
        let ok = row < self.rows
            && col.checked_add(3).is_some_and(|end| end <= self.cols)
            && three(a)
                .iter()
                .enumerate()
                .filter(|(_, v)| **v != 0.)
                .all(|(i, &v)| next.write((row, col + i), (0, 1), &[v], false));
        if ok {
            *self = next;
        }
        ok
    }

    /// `SetCol3`: new entries `a` at three rows of a column.
    pub fn set_col3(&mut self, row: usize, col: usize, a: Vec3) -> bool {
        self.write((row, col), (1, 0), &three(a), true)
    }

    /// `SetCol6`: new entries `a`, then `b`, at six rows of a column.
    pub fn set_col6(&mut self, row: usize, col: usize, a: Vec3, b: Vec3) -> bool {
        self.write((row, col), (1, 0), &six(a, b), true)
    }
}

/// `Compute_Jacobian_Rolling`: the axes of a contact in the frame of a body
/// with orientation `rotation`, the Jacobian of the rolling and spinning
/// rows. `None` for a value that is not finite.
pub fn compute_jacobian_rolling(rotation: Quat, axes: [Vec3; 3]) -> Option<[Vec3; 3]> {
    let conjugate = Quat::new(rotation.w, -rotation.x, -rotation.y, -rotation.z);
    let out = axes.map(|a| conjugate.rotate(a));
    (rotation.is_finite() && out.iter().all(|v| v.is_finite())).then_some(out)
}
