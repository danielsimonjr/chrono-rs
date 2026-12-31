//! Left-looking sparse LU with partial pivoting (Gilbert and Peierls, "Sparse partial pivoting in time proportional
//! to arithmetic operations", SIAM J. Sci. Stat. Comput. 9, 1988), written for this crate. Column `k` of the factors
//! comes from one sparse triangular solve with the columns of `L` found so far: a depth-first search finds the rows
//! that the solve reaches, so the work is proportional to the floating point operations.
use super::SparseLu;
use crate::linear::{CsrMatrix, LinearError};

/// Pivot rule of one factorization.
#[derive(Clone, Copy)]
pub(super) struct Pivoting {
    /// A pivot must be larger than this in magnitude.
    pub tolerance: f64,
    /// `Some(t)`: the diagonal entry is the pivot when its magnitude is at least `t` times the largest candidate
    /// (threshold partial pivoting, which keeps a fill-reducing symmetric order). `None`: always the largest
    /// candidate, the first row among equal ones.
    pub diagonal: Option<f64>,
}

impl Compressed {
    /// The columns of `B = Q A Qᵀ`, where row and column `i` of A become `position[i]` (the identity without
    /// `position`), with ascending rows in each column. Rejects a value that is not finite.
    pub(super) fn columns_of(
        a: &CsrMatrix,
        position: Option<&[usize]>,
    ) -> Result<Self, LinearError> {
        Self::columns_with_rows(a, position, None)
    }

    /// As columns_of, but exchange rows before the symmetric reordering.
    /// Iterating in the final order keeps the row indices sorted without
    /// materializing another CSR matrix.
    pub(super) fn columns_with_rows(
        a: &CsrMatrix,
        position: Option<&[usize]>,
        rows_before: Option<&[usize]>,
    ) -> Result<Self, LinearError> {
        let n = a.offsets.len() - 1;
        let place = |i: usize| position.map_or(i, |p| p[i]);
        let mut offsets = vec![0usize; n + 1];
        for &j in &a.columns {
            offsets[place(j) + 1] += 1;
        }
        for j in 0..n {
            offsets[j + 1] += offsets[j];
        }
        let mut order = vec![0; n];
        for i in 0..n {
            order[place(i)] = rows_before.map_or(i, |rows| rows[i]);
        }
        let mut rows = vec![0usize; a.values.len()];
        let mut values = vec![0.; a.values.len()];
        let mut next = offsets.clone();
        for (new, &i) in order.iter().enumerate() {
            for k in a.offsets[i]..a.offsets[i + 1] {
                if !a.values[k].is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                let j = place(a.columns[k]);
                rows[next[j]] = new;
                values[next[j]] = a.values[k];
                next[j] += 1;
            }
        }
        Ok(Self {
            offsets,
            rows,
            values,
        })
    }
}

/// Factor `P A = L U` column after column, from the columns of A. `nulls` collects the columns without a usable
/// pivot and lets the elimination go on to find later ones; the factors are then `None`. Without `nulls` such a
/// column, or a row without entries, fails.
///
/// `fill` is the expected number of strictly lower (and strictly upper) entries. L and U share one store, which
/// reserves `2 fill + n` entries once, up to `max_entries`, and is refused before a column would pass the budget.
/// When the expectation is short (off-diagonal pivots), the store grows by doubling, but never past `max_entries`:
/// the factors then hold at most `16 max_entries` bytes, and a reallocation briefly twice that.
pub(super) fn factor_left(
    a: &Compressed,
    max_entries: usize,
    fill: usize,
    pivoting: Pivoting,
    mut nulls: Option<&mut Vec<usize>>,
) -> Result<Option<SparseLu>, LinearError> {
    let n = a.offsets.len() - 1;
    if a.values.len() > max_entries {
        return Err(LinearError::StorageLimit);
    }
    if nulls.is_none() {
        let mut used = vec![false; n];
        for &i in &a.rows {
            used[i] = true;
        }
        if used.contains(&false) {
            return Err(LinearError::NumericalBreakdown);
        }
    }
    let (column_offsets, column_rows, column_values) = (&a.offsets, &a.rows, &a.values);

    // Column k of the store: strict L in start[k]..split[k] with original row numbers, then U in
    // split[k]..start[k + 1] with the original row numbers of pivotal rows, the pivot last.
    let capacity = fill.saturating_mul(2).saturating_add(n).min(max_entries);
    let mut start = Vec::with_capacity(n + 1);
    start.push(0usize);
    let mut split: Vec<usize> = Vec::with_capacity(n);
    let mut rows: Vec<usize> = Vec::with_capacity(capacity);
    let mut values: Vec<f64> = Vec::with_capacity(capacity);
    let mut step_of_row = vec![usize::MAX; n];
    let mut x = vec![0.; n];
    let mut visited = vec![usize::MAX; n];
    let mut reach: Vec<usize> = Vec::with_capacity(n);
    let mut stack: Vec<(usize, usize)> = Vec::new();
    let mut failed = false;
    for k in 0..n {
        // Rows reached from the pattern of column k through the graph of L, in reverse topological order.
        reach.clear();
        let children = |row: usize| match step_of_row[row] {
            usize::MAX => (0, 0),
            step => (start[step], split[step]),
        };
        for &first in &column_rows[column_offsets[k]..column_offsets[k + 1]] {
            if visited[first] == k {
                continue;
            }
            visited[first] = k;
            stack.push((first, children(first).0));
            while let Some(&(row, mut position)) = stack.last() {
                let end = children(row).1;
                while position < end && visited[rows[position]] == k {
                    position += 1;
                }
                if position < end {
                    let child = rows[position];
                    let top = stack.len() - 1;
                    stack[top].1 = position + 1;
                    visited[child] = k;
                    stack.push((child, children(child).0));
                } else {
                    stack.pop();
                    reach.push(row);
                }
            }
        }
        for t in column_offsets[k]..column_offsets[k + 1] {
            x[column_rows[t]] = column_values[t];
        }
        // Sparse triangular solve in topological order.
        for &row in reach.iter().rev() {
            let step = step_of_row[row];
            if step == usize::MAX {
                continue;
            }
            let value = x[row];
            if value == 0. {
                continue;
            }
            for t in start[step]..split[step] {
                x[rows[t]] -= values[t] * value;
            }
        }
        // Pivot among the rows not chosen yet.
        let mut largest = 0.;
        let mut pivot = usize::MAX;
        for &row in &reach {
            if step_of_row[row] == usize::MAX {
                let magnitude = x[row].abs();
                if magnitude > largest || (magnitude == largest && magnitude > 0. && row < pivot) {
                    largest = magnitude;
                    pivot = row;
                }
            }
        }
        if !largest.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        if let Some(t) = pivoting.diagonal {
            if step_of_row[k] == usize::MAX && visited[k] == k && x[k].abs() >= t * largest {
                pivot = k;
            }
        }
        if pivot == usize::MAX || x[pivot].abs() <= pivoting.tolerance {
            let columns = nulls.as_mut().ok_or(LinearError::NumericalBreakdown)?;
            columns.push(k);
            failed = true;
            for &row in &reach {
                x[row] = 0.;
            }
            split.push(rows.len());
            start.push(rows.len());
            continue;
        }
        let diagonal = x[pivot];
        // Refuse the column before it is stored, then make room within the budget.
        let entries = 1 + reach
            .iter()
            .filter(|&&row| row != pivot && x[row] != 0.)
            .count();
        let stored = rows.len() + entries;
        if stored > max_entries {
            return Err(LinearError::StorageLimit);
        }
        if stored > rows.capacity() {
            let target = rows.capacity().saturating_mul(2).clamp(stored, max_entries);
            rows.reserve_exact(target - rows.len());
            values.reserve_exact(target - values.len());
        }
        for &row in reach.iter().rev() {
            let value = x[row];
            if row == pivot || value == 0. || step_of_row[row] != usize::MAX {
                continue;
            }
            let multiplier = value / diagonal;
            if !multiplier.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            // A multiplier that underflows to zero (a fill that decays through a chain of steps) is a zero entry.
            if multiplier == 0. {
                continue;
            }
            rows.push(row);
            values.push(multiplier);
        }
        split.push(rows.len());
        for &row in reach.iter().rev() {
            let value = std::mem::take(&mut x[row]);
            if row == pivot || value == 0. || step_of_row[row] == usize::MAX {
                continue;
            }
            if !value.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            rows.push(row);
            values.push(value);
        }
        rows.push(pivot);
        values.push(diagonal);
        step_of_row[pivot] = k;
        start.push(rows.len());
    }
    if failed {
        return Ok(None);
    }
    // Rows by their pivot step, in place; the pivot, last in each column, moves to its own array.
    let mut diagonal = Vec::with_capacity(n);
    let mut kept = 0;
    for k in 0..n {
        let (first, middle, end) = (start[k], split[k], start[k + 1]);
        start[k] = kept;
        for t in first..end - 1 {
            if t == middle {
                split[k] = kept;
            }
            rows[kept] = step_of_row[rows[t]];
            values[kept] = values[t];
            kept += 1;
        }
        if middle == end - 1 {
            split[k] = kept;
        }
        diagonal.push(values[end - 1]);
    }
    start[n] = kept;
    rows.truncate(kept);
    values.truncate(kept);
    let mut permutation = vec![0; n];
    for (row, &step) in step_of_row.iter().enumerate() {
        permutation[step] = row;
    }
    Ok(Some(SparseLu {
        factors: Columns {
            start,
            split,
            rows,
            values,
            diagonal,
        },
        permutation,
        order: Vec::new(),
    }))
}

/// Compressed columns; rows are pivot steps.
#[derive(Clone, Debug)]
pub(super) struct Compressed {
    pub(super) offsets: Vec<usize>,
    pub(super) rows: Vec<usize>,
    pub(super) values: Vec<f64>,
}

/// The factors of the left-looking elimination in one store: column `k` holds strict L in `start[k]..split[k]` and
/// strict U in `split[k]..start[k + 1]`, rows as pivot steps; the pivots are apart.
#[derive(Clone, Debug)]
pub(super) struct Columns {
    pub(super) start: Vec<usize>,
    pub(super) split: Vec<usize>,
    pub(super) rows: Vec<usize>,
    pub(super) values: Vec<f64>,
    pub(super) diagonal: Vec<f64>,
}

fn finite(value: f64) -> Result<f64, LinearError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(LinearError::NumericalBreakdown)
    }
}

impl Columns {
    /// Factors from the strict lower and strict upper entries of each column and the pivots.
    #[cfg(test)]
    pub(super) fn from_columns(
        lower: &[&[(usize, f64)]],
        upper: &[&[(usize, f64)]],
        diagonal: Vec<f64>,
    ) -> Self {
        let mut columns = Self {
            start: vec![0],
            split: Vec::new(),
            rows: Vec::new(),
            values: Vec::new(),
            diagonal,
        };
        for (l, u) in lower.iter().zip(upper) {
            for (part, last) in [(l, false), (u, true)] {
                for &(i, v) in *part {
                    columns.rows.push(i);
                    columns.values.push(v);
                }
                if last {
                    columns.start.push(columns.rows.len());
                } else {
                    columns.split.push(columns.rows.len());
                }
            }
        }
        columns
    }

    fn range(&self, range: std::ops::Range<usize>) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.rows[range.clone()]
            .iter()
            .copied()
            .zip(self.values[range].iter().copied())
    }

    /// Strict lower entries of column `k`.
    pub(super) fn lower(&self, k: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.range(self.start[k]..self.split[k])
    }

    /// Strict upper entries of column `k`.
    pub(super) fn upper(&self, k: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.range(self.split[k]..self.start[k + 1])
    }

    pub(super) fn stored_entries(&self) -> usize {
        self.values.len() + self.diagonal.len()
    }

    /// `A x = rhs` for `P A = L U`, where row `i` of `P A` is row `permutation[i]` of A.
    pub(super) fn solve(
        &self,
        permutation: &[usize],
        rhs: &[f64],
    ) -> Result<Vec<f64>, LinearError> {
        let mut y: Vec<f64> = permutation.iter().map(|&i| rhs[i]).collect();
        for k in 0..y.len() {
            let value = finite(y[k])?;
            if value != 0. {
                for (i, l) in self.lower(k) {
                    y[i] -= l * value;
                }
            }
        }
        for k in (0..y.len()).rev() {
            let value = finite(y[k] / self.diagonal[k])?;
            y[k] = value;
            if value != 0. {
                for (i, u) in self.upper(k) {
                    y[i] -= u * value;
                }
            }
        }
        Ok(y)
    }

    /// `Aᵀ x = rhs`: `Uᵀ z = rhs`, `Lᵀ w = z`, then `x = Pᵀ w`.
    pub(super) fn solve_transpose(
        &self,
        permutation: &[usize],
        rhs: &[f64],
    ) -> Result<Vec<f64>, LinearError> {
        let mut z = rhs.to_vec();
        for k in 0..z.len() {
            let sum = self.upper(k).fold(z[k], |s, (i, u)| s - u * z[i]);
            z[k] = finite(sum / self.diagonal[k])?;
        }
        for k in (0..z.len()).rev() {
            let sum = self.lower(k).fold(z[k], |s, (i, l)| s - l * z[i]);
            z[k] = finite(sum)?;
        }
        let mut x = vec![0.; z.len()];
        for (&i, value) in permutation.iter().zip(z) {
            x[i] = value;
        }
        Ok(x)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn random_matrix(n: usize, per_row: usize, seed: u64) -> CsrMatrix {
        let mut state = seed;
        let mut next = || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state >> 11
        };
        let mut entries = Vec::new();
        for i in 0..n {
            entries.push((i, i, 0.5 + (next() % 1000) as f64 / 1000.));
            for _ in 0..per_row {
                let j = (next() % n as u64) as usize;
                entries.push((i, j, (next() % 2001) as f64 / 1000. - 1.));
            }
        }
        CsrMatrix::from_triplets(n, entries).unwrap()
    }

    const PARTIAL: Pivoting = Pivoting {
        tolerance: 0.,
        diagonal: None,
    };

    /// Dense `L` and `U` of the factors, rows by pivot step.
    fn dense(lu: &SparseLu) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
        let n = lu.size();
        let mut l = vec![vec![0.; n]; n];
        let mut u = vec![vec![0.; n]; n];
        for k in 0..n {
            l[k][k] = 1.;
            u[k][k] = lu.factors.diagonal[k];
            for (i, v) in lu.factors.lower(k) {
                l[i][k] = v;
            }
            for (i, v) in lu.factors.upper(k) {
                u[i][k] = v;
            }
        }
        (l, u)
    }

    #[test]
    fn partial_pivoting_selects_the_rows_of_dense_elimination() {
        for seed in 0..20 {
            let n = 40;
            let a = random_matrix(n, 3, seed);
            let lu = factor_left(
                &Compressed::columns_of(&a, None).unwrap(),
                usize::MAX,
                0,
                PARTIAL,
                None,
            )
            .unwrap()
            .unwrap();
            // Dense Gaussian elimination with the same rule: the largest magnitude, the first row among equal ones.
            let mut m: Vec<Vec<f64>> = (0..n)
                .map(|i| (0..n).map(|j| a.entry(i, j)).collect())
                .collect();
            let mut rows: Vec<usize> = (0..n).collect();
            for k in 0..n {
                let mut p = k;
                for i in k + 1..n {
                    if m[i][k].abs() > m[p][k].abs()
                        || (m[i][k].abs() == m[p][k].abs() && rows[i] < rows[p])
                    {
                        p = i;
                    }
                }
                m.swap(k, p);
                rows.swap(k, p);
                for i in k + 1..n {
                    let f = m[i][k] / m[k][k];
                    for j in k..n {
                        m[i][j] -= f * m[k][j];
                    }
                }
            }
            assert_eq!(lu.permutation, rows);
            let (_, u) = dense(&lu);
            for k in 0..n {
                for j in k..n {
                    assert!((u[k][j] - m[k][j]).abs() <= 1e-11 * (1. + m[k][j].abs()));
                }
            }
        }
    }

    #[test]
    fn later_pivots_permute_previously_computed_multipliers() {
        let a = CsrMatrix::from_triplets(
            3,
            [
                (0, 0, 2.),
                (0, 1, 2.),
                (0, 2, 2.),
                (1, 0, 4.),
                (1, 1, 4.),
                (2, 0, 1.),
                (2, 1, 5.),
                (2, 2, 1.),
            ],
        )
        .unwrap();
        let lu = a.factor_lu_with_limit(8).unwrap();
        assert_eq!(lu.permutation, [1, 2, 0]);
        let (l, u) = dense(&lu);
        for (i, &row) in lu.permutation.iter().enumerate() {
            for j in 0..3 {
                let product: f64 = l[i]
                    .iter()
                    .zip(&u)
                    .map(|(lower, upper)| lower * upper[j])
                    .sum();
                assert_eq!(product, a.entry(row, j));
            }
        }
    }

    #[test]
    fn storage_counts_fill_and_drops_cancellation() {
        let a = CsrMatrix::from_triplets(
            3,
            [
                (0, 0, 2.),
                (0, 2, 4.),
                (1, 0, 1.),
                (1, 1, 4.),
                (2, 1, 2.),
                (2, 2, 1.),
            ],
        )
        .unwrap();
        // The first pivot introduces a new value in (1,2).
        for limit in [5, 6] {
            assert_eq!(
                a.factor_lu_with_limit(limit).unwrap_err(),
                LinearError::StorageLimit
            );
        }
        let lu = a.factor_lu_with_limit(7).unwrap();
        let (_, u) = dense(&lu);
        assert_eq!(u[1][2], -2.);
        assert_eq!(u[2][2], 2.);
        // (1,1) cancels exactly and is not stored.
        let a = CsrMatrix::from_triplets(
            3,
            [
                (0, 0, 4.),
                (0, 1, 4.),
                (0, 2, 4.),
                (1, 0, 2.),
                (1, 1, 2.),
                (2, 1, 2.),
                (2, 2, 4.),
            ],
        )
        .unwrap();
        let lu = a.factor_lu_with_limit(7).unwrap();
        assert_eq!(lu.permutation, [0, 2, 1]);
        assert_eq!(lu.stored_entries(), 7);
    }

    #[test]
    fn underflowing_multipliers_are_zero_entries() {
        // The multiplier 1e-200 / 1e200 underflows: L has no entry there, and the solution is exact.
        let a = CsrMatrix::from_triplets(2, [(0, 0, 1e200), (1, 0, 1e-200), (1, 1, 1.)]).unwrap();
        for lu in [a.factor_lu().unwrap(), a.factor_lu_ordered(3).unwrap()] {
            assert_eq!(lu.stored_entries(), 2);
            assert_eq!(lu.solve(&[2e200, 3.]).unwrap(), [2., 3.]);
        }
    }

    #[test]
    fn singular_or_overflowing_pivots_fail() {
        let matrix = |last| {
            CsrMatrix::from_triplets(2, [(0, 0, 1.), (0, 1, last), (1, 0, -1.), (1, 1, last)])
                .unwrap()
        };
        for a in [matrix(0.), matrix(f64::MAX)] {
            assert_eq!(
                a.factor_lu_with_limit(4).unwrap_err(),
                LinearError::NumericalBreakdown
            );
        }
    }

    #[test]
    fn ordered_factors_solve_with_less_fill() {
        // A grid of 12 x 10 nodes with two coordinates each and a five-point coupling.
        let (nx, ny) = (12, 10);
        let id = |i: usize, j: usize, r: usize| 2 * (i * ny + j) + r;
        let mut entries = Vec::new();
        for i in 0..nx {
            for j in 0..ny {
                for r in 0..2 {
                    entries.push((id(i, j, r), id(i, j, r), 8. + r as f64));
                    entries.push((id(i, j, r), id(i, j, 1 - r), 0.5));
                    for (di, dj) in [(1, 0), (0, 1)] {
                        if i + di < nx && j + dj < ny {
                            entries.push((id(i, j, r), id(i + di, j + dj, r), -1.25));
                            entries.push((id(i + di, j + dj, r), id(i, j, r), -0.75));
                        }
                    }
                }
            }
        }
        let n = 2 * nx * ny;
        let a = CsrMatrix::from_triplets(n, entries).unwrap();
        let natural = a.factor_lu().unwrap();
        let ordered = a.factor_lu_ordered(usize::MAX).unwrap();
        assert!(ordered.stored_entries() * 10 < natural.stored_entries() * 7);
        let b: Vec<f64> = (0..n).map(|i| (i as f64 * 0.37).sin()).collect();
        for transpose in [false, true] {
            let (x, y) = if transpose {
                (
                    natural.solve_transpose(&b).unwrap(),
                    ordered.solve_transpose(&b).unwrap(),
                )
            } else {
                (natural.solve(&b).unwrap(), ordered.solve(&b).unwrap())
            };
            for (p, q) in x.iter().zip(&y) {
                assert!((p - q).abs() < 1e-13, "{p} {q}");
            }
        }
        // The natural order expects no fill: its store grows by doubling, but not past the budget.
        let exact = a.factor_lu_with_limit(natural.stored_entries()).unwrap();
        assert!(exact.factors.rows.capacity() <= natural.stored_entries());
        assert!(natural.factors.rows.capacity() > natural.stored_entries());
        // The budget counts the stored factors; one below fails.
        let stored = ordered.stored_entries();
        assert!(a.factor_lu_ordered(stored).is_ok());
        assert_eq!(
            a.factor_lu_ordered(stored - 1).unwrap_err(),
            LinearError::StorageLimit
        );
    }

    #[test]
    fn the_diagonal_pivot_holds_down_to_the_threshold() {
        // Column 0 offers the diagonal d and the off-diagonal 1: the diagonal stays the pivot from 1e-3 on.
        for (d, kept) in [
            (1.001e-3, true),
            (1e-3, true),
            (0.999e-3, false),
            (2., true),
        ] {
            let a = CsrMatrix::from_triplets(2, [(0, 0, d), (0, 1, 1.), (1, 0, 1.), (1, 1, 1.)])
                .unwrap();
            let lu = a.factor_lu_ordered(16).unwrap();
            assert_eq!(lu.order, [0, 1]);
            assert_eq!(lu.permutation == [0, 1], kept, "{d}");
            let x = lu.solve(&[d + 2., 3.]).unwrap();
            assert!(
                (x[0] - 1.).abs() < 1e-12 && (x[1] - 2.).abs() < 1e-12,
                "{x:?}"
            );
            // Partial pivoting of the natural order always takes the larger entry.
            let natural = a.factor_lu().unwrap();
            assert_eq!(natural.permutation == [0, 1], d > 1.);
        }
    }

    #[test]
    fn zero_diagonals_pivot_off_the_diagonal_and_singular_columns_fail() {
        // A saddle point: [[2, 1], [1, 0]] needs the off-diagonal pivot of the second column.
        let a =
            CsrMatrix::from_triplets(3, [(0, 0, 2.), (0, 2, 1.), (1, 1, 4.), (2, 0, 1.)]).unwrap();
        let lu = a.factor_lu_ordered(16).unwrap();
        let x = lu.solve(&[3., 8., 1.]).unwrap();
        assert_eq!(x, [1., 2., 1.]);
        let singular =
            CsrMatrix::from_triplets(2, [(0, 0, 1.), (0, 1, 2.), (1, 0, 2.), (1, 1, 4.)]).unwrap();
        assert_eq!(
            singular.factor_lu_ordered(16).unwrap_err(),
            LinearError::NumericalBreakdown
        );
        let mut nulls = Vec::new();
        assert!(factor_left(
            &Compressed::columns_of(&singular, None).unwrap(),
            16,
            0,
            PARTIAL,
            Some(&mut nulls)
        )
        .unwrap()
        .is_none());
        assert_eq!(nulls, [1]);
        let empty_row = CsrMatrix::from_triplets(2, [(0, 0, 1.), (0, 1, 1.)]).unwrap();
        assert_eq!(
            empty_row.factor_lu_ordered(16).unwrap_err(),
            LinearError::NumericalBreakdown
        );
        let empty = CsrMatrix::from_triplets(0, []).unwrap();
        assert_eq!(
            empty.factor_lu_ordered(16).unwrap_err(),
            LinearError::InvalidInput
        );
    }

    /// A grid of `nx × ny` nodes with 3 coordinates each and four-node elements, and `m` constraint rows with a zero
    /// diagonal block, each coupling one coordinate of two distinct nodes: the pattern of a mesh with joints.
    fn saddle(nx: usize, ny: usize, m: usize, seed: u64) -> CsrMatrix {
        let mut state = seed;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let nodes = nx * ny;
        let mut entries = Vec::new();
        for i in 0..nx - 1 {
            for j in 0..ny - 1 {
                let ids = [
                    i * ny + j,
                    (i + 1) * ny + j,
                    (i + 1) * ny + j + 1,
                    i * ny + j + 1,
                ];
                for &a in &ids {
                    for &b in &ids {
                        for r in 0..3 {
                            for c in 0..3 {
                                let v = match (a == b, r == c) {
                                    (true, true) => 4.,
                                    (true, false) => 0.3,
                                    (false, true) => -1.,
                                    (false, false) => 0.1,
                                };
                                entries.push((a * 3 + r, b * 3 + c, v * (1. + 0.1 * next())));
                            }
                        }
                    }
                }
            }
        }
        let first = nodes * 3;
        for k in 0..m {
            // Distinct nodes, and a coordinate that changes with the row: the rows stay independent.
            let a = (next() * nodes as f64) as usize;
            let b = (a + 1 + (next() * (nodes - 1) as f64) as usize) % nodes;
            for (node, sign) in [(a, 1.), (b, -1.)] {
                let v = sign * (0.5 + next());
                entries.push((first + k, node * 3 + k % 3, v));
                entries.push((node * 3 + k % 3, first + k, v));
            }
        }
        CsrMatrix::from_triplets(first + m, entries).unwrap()
    }

    fn residual(a: &CsrMatrix, lu: &SparseLu) -> f64 {
        let n = lu.size();
        let b: Vec<f64> = (0..n).map(|i| (i as f64 * 0.37).sin()).collect();
        let x = lu.solve(&b).unwrap();
        let mut ax = vec![0.; n];
        a.multiply(&x, &mut ax);
        let scale = 1. + x.iter().fold(0f64, |m, v| m.max(v.abs()));
        ax.iter()
            .zip(&b)
            .fold(0f64, |m, (p, q)| m.max((p - q).abs()))
            / scale
    }

    #[test]
    fn constraint_rows_keep_the_fill_of_the_mesh() {
        // 1,200 coordinates and 60 constraint rows. Taken early by their small degree, the zero-diagonal rows
        // forced off-diagonal pivots that discarded the order: 3.3 times the fill of the plain mesh.
        let plain = saddle(20, 20, 0, 3).factor_lu_ordered(usize::MAX).unwrap();
        let a = saddle(20, 20, 60, 3);
        let lu = a.factor_lu_ordered(usize::MAX).unwrap();
        assert!(
            lu.stored_entries() * 10 < plain.stored_entries() * 15,
            "{} {}",
            lu.stored_entries(),
            plain.stored_entries()
        );
        assert!(residual(&a, &lu) < 1e-13);
        // Every pivot of a constraint row stays on its diagonal: the deferred row has received the fill of its nodes.
        assert!(lu
            .permutation
            .iter()
            .enumerate()
            .all(|(k, &row)| lu.order[k] < 1200 || row == k));
    }

    #[test]
    fn random_constraint_systems_solve_with_small_growth() {
        for seed in 0..200u64 {
            let (nx, ny, m) = (
                3 + seed as usize % 7,
                2 + seed as usize % 5,
                1 + seed as usize % 5,
            );
            let a = saddle(nx, ny, m, seed);
            let lu = a.factor_lu_ordered(usize::MAX).unwrap();
            assert!(residual(&a, &lu) < 1e-13, "{seed}");
            let largest = |values: &[f64]| values.iter().fold(0f64, |m, v| m.max(v.abs()));
            let growth =
                largest(&lu.factors.values).max(largest(&lu.factors.diagonal)) / largest(&a.values);
            assert!(growth < 100., "{seed} {growth}");
        }
    }

    /// The grid of [saddle] and `bodies` rigid bodies (1 kg, 0.01 kg m²), each held to two of its nodes by two
    /// spherical joints: 6 coordinates and 6 rows per body, coupled by 1 and by lever arms of up to 0.5 m.
    fn jointed(nx: usize, ny: usize, bodies: usize) -> CsrMatrix {
        let mesh = saddle(nx, ny, 0, 5);
        let first = 3 * nx * ny;
        let mut entries = Vec::new();
        for i in 0..first {
            for k in mesh.offsets[i]..mesh.offsets[i + 1] {
                entries.push((i, mesh.columns[k], mesh.values[k]));
            }
        }
        let mut couple = |row: usize, column: usize, value: f64| {
            entries.extend([(row, column, value), (column, row, value)]);
        };
        for b in 0..bodies {
            let body = first + 12 * b;
            for end in 0..2 {
                let node = (37 * b + 171 * end) % (nx * ny);
                let row = body + 6 + 3 * end;
                let lever = [0.5, 0.2, 0.05].map(|r| if end == 0 { r } else { -r });
                for c in 0..3 {
                    couple(row + c, 3 * node + c, 1.);
                    couple(row + c, body + c, -1.);
                    couple(row + c, body + 3 + (c + 1) % 3, lever[(c + 2) % 3]);
                    couple(row + c, body + 3 + (c + 2) % 3, -lever[(c + 1) % 3]);
                }
            }
        }
        for b in 0..bodies {
            for c in 0..6 {
                let i = first + 12 * b + c;
                entries.push((i, i, if c < 3 { 1. } else { 0.01 }));
            }
        }
        CsrMatrix::from_triplets(first + 12 * bodies, entries).unwrap()
    }

    #[test]
    fn the_joints_of_light_bodies_keep_the_fill_of_the_mesh() {
        // The inertia of a body is some 100 times smaller than the lever arms of its joints, yet its diagonal stays
        // the pivot of its column: the rows of the joints wait for it.
        let plain = saddle(20, 20, 0, 5).factor_lu_ordered(usize::MAX).unwrap();
        let a = jointed(20, 20, 30);
        assert_eq!(a.deferred_rows().iter().filter(|&&d| d).count(), 180);
        let lu = a.factor_lu_ordered(usize::MAX).unwrap();
        assert!(
            lu.stored_entries() * 10 < plain.stored_entries() * 16,
            "{} {}",
            lu.stored_entries(),
            plain.stored_entries()
        );
        assert!(residual(&a, &lu) < 1e-13, "{}", residual(&a, &lu));
    }

    #[test]
    fn a_failed_deferred_order_falls_back_to_the_plain_one() {
        // Row 0 couples to row 1 by c. Deferred, it has the pivot -c² / 4, which underflows to zero for c = 1e-170;
        // the plain order takes the row first and pivots on c itself.
        let c = 1e-170;
        let mut entries = vec![(0, 1, c), (1, 0, c)];
        for i in 1..5 {
            for j in 1..5 {
                entries.push((i, j, if i == j { 4. } else { -1. }));
            }
        }
        let a = CsrMatrix::from_triplets(5, entries).unwrap();
        assert_eq!(a.deferred_rows(), [true, false, false, false, false]);
        for budget in [64, usize::MAX] {
            // x = (1 / c, 0, 1, 1, 1) solves A x = b.
            let x = a
                .factor_lu_ordered(budget)
                .unwrap()
                .solve(&[0., -2., 2., 2., 2.])
                .unwrap();
            assert!((x[0] * c - 1.).abs() < 1e-14, "{x:?}");
            for (v, e) in x[1..].iter().zip([0., 1., 1., 1.]) {
                assert!((v - e).abs() < 1e-14, "{x:?}");
            }
        }
    }

    #[test]
    fn the_deferred_order_may_use_the_whole_budget() {
        // The deferred factors fit exactly; the plain order needs several times as many entries.
        let a = saddle(20, 20, 60, 3);
        let stored = a.factor_lu_ordered(usize::MAX).unwrap().stored_entries();
        let lu = a.factor_lu_ordered(stored).unwrap();
        assert_eq!(lu.stored_entries(), stored);
        assert_eq!(
            a.factor_lu_ordered(stored - 1).unwrap_err(),
            LinearError::StorageLimit
        );
    }

    #[test]
    fn only_rows_whose_neighbours_dominate_wait() {
        // Row 2 has a zero diagonal and couples to rows 0 and 1; row 1's diagonal is d.
        let matrix = |d: f64| {
            CsrMatrix::from_triplets(
                3,
                [
                    (0, 0, 4.),
                    (1, 1, d),
                    (0, 2, 1.),
                    (2, 0, 1.),
                    (1, 2, 2.),
                    (2, 1, 2.),
                ],
            )
            .unwrap()
        };
        assert_eq!(matrix(0.002).deferred_rows(), [false, false, true]);
        // A light coordinate (the slope of an ANCF node held by a joint): its column pivots on row 2 in any order.
        assert_eq!(matrix(0.00199).deferred_rows(), [false, false, false]);
        // An asymmetric coupling counts on both sides.
        let a = CsrMatrix::from_triplets(2, [(0, 0, 1.), (0, 1, 1001.), (1, 0, 0.5)]).unwrap();
        assert_eq!(a.deferred_rows(), [false, false]);
        for d in [2., 0.002, 0.00199] {
            let x = matrix(d)
                .factor_lu_ordered(64)
                .unwrap()
                .solve(&[5., d + 2., 3.])
                .unwrap();
            assert!(x.iter().all(|v| (v - 1.).abs() < 1e-14), "{x:?}");
        }
    }

    #[test]
    fn a_chain_of_links_keeps_the_plain_order() {
        // A bar of 30 × 2 × 2 hexahedra with one temperature per node, the first node held and every node linked to
        // the one before (ChLinkField and ChLinkFieldField rows). The deferred order predicts five times the fill of
        // the plain one here: the plain order goes first and keeps its fill.
        let (a, b, c) = (30, 2, 2);
        let id = |i: usize, j: usize, k: usize| (i * (b + 1) + j) * (c + 1) + k;
        let nodes = (a + 1) * (b + 1) * (c + 1);
        let mut entries = Vec::new();
        for i in 0..a {
            for j in 0..b {
                for k in 0..c {
                    let ids = [
                        id(i, j, k),
                        id(i + 1, j, k),
                        id(i + 1, j + 1, k),
                        id(i, j + 1, k),
                        id(i, j, k + 1),
                        id(i + 1, j, k + 1),
                        id(i + 1, j + 1, k + 1),
                        id(i, j + 1, k + 1),
                    ];
                    for &p in &ids {
                        for &q in &ids {
                            entries.push((p, q, if p == q { 1e5 } else { -1. }));
                        }
                    }
                }
            }
        }
        let bar = CsrMatrix::from_triplets(nodes, entries.clone()).unwrap();
        entries.extend([(nodes, 0, 1.), (0, nodes, 1.)]);
        for i in 1..nodes {
            let row = nodes + i;
            entries.extend([
                (row, i, 1.),
                (i, row, 1.),
                (row, i - 1, -1.),
                (i - 1, row, -1.),
            ]);
        }
        let linked = CsrMatrix::from_triplets(2 * nodes, entries).unwrap();
        assert_eq!(linked.deferred_rows().iter().filter(|&&d| d).count(), nodes);
        let plain = bar.factor_lu_ordered(usize::MAX).unwrap().stored_entries();
        let lu = linked.factor_lu_ordered(usize::MAX).unwrap();
        assert!(
            lu.stored_entries() < 2 * plain,
            "{} {plain}",
            lu.stored_entries()
        );
        assert!(residual(&linked, &lu) < 1e-13);
    }
}
