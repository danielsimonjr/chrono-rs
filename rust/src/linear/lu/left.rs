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
            order[place(i)] = i;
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
/// `fill` is the expected number of strictly lower (and strictly upper) entries: the factors reserve it once, up to
/// `max_entries` together, so that they do not grow by doubling.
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

    // L by columns with original row numbers, U by columns with original row numbers of pivotal rows.
    let lower_capacity = fill.min(max_entries / 2);
    let upper_capacity = fill.saturating_add(n).min(max_entries - lower_capacity);
    let mut lower_offsets = Vec::with_capacity(n + 1);
    lower_offsets.push(0usize);
    let mut lower_rows: Vec<usize> = Vec::with_capacity(lower_capacity);
    let mut lower_values: Vec<f64> = Vec::with_capacity(lower_capacity);
    let mut upper_offsets = Vec::with_capacity(n + 1);
    upper_offsets.push(0usize);
    let mut upper_rows: Vec<usize> = Vec::with_capacity(upper_capacity);
    let mut upper_values: Vec<f64> = Vec::with_capacity(upper_capacity);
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
            step => (lower_offsets[step], lower_offsets[step + 1]),
        };
        for &start in &column_rows[column_offsets[k]..column_offsets[k + 1]] {
            if visited[start] == k {
                continue;
            }
            visited[start] = k;
            stack.push((start, children(start).0));
            while let Some(&(row, mut position)) = stack.last() {
                let end = children(row).1;
                while position < end && visited[lower_rows[position]] == k {
                    position += 1;
                }
                if position < end {
                    let child = lower_rows[position];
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
            for t in lower_offsets[step]..lower_offsets[step + 1] {
                x[lower_rows[t]] -= lower_values[t] * value;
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
            lower_offsets.push(lower_rows.len());
            upper_offsets.push(upper_rows.len());
            continue;
        }
        let diagonal = x[pivot];
        for &row in reach.iter().rev() {
            let value = std::mem::take(&mut x[row]);
            if row == pivot || value == 0. {
                continue;
            }
            if step_of_row[row] != usize::MAX {
                if !value.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                upper_rows.push(row);
                upper_values.push(value);
            } else {
                let multiplier = value / diagonal;
                // A nonzero entry whose multiplier underflows would corrupt later columns.
                if multiplier == 0. || !multiplier.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                lower_rows.push(row);
                lower_values.push(multiplier);
            }
        }
        upper_rows.push(pivot);
        upper_values.push(diagonal);
        if lower_rows.len() + upper_rows.len() > max_entries {
            return Err(LinearError::StorageLimit);
        }
        step_of_row[pivot] = k;
        lower_offsets.push(lower_rows.len());
        upper_offsets.push(upper_rows.len());
    }
    if failed {
        return Ok(None);
    }
    // Rows by their pivot step; the diagonal of U, pushed last in each column, moves to its own array.
    let mut diagonal = Vec::with_capacity(n);
    let mut kept = 0;
    let mut start = 0;
    for k in 0..n {
        let end = upper_offsets[k + 1];
        for t in start..end - 1 {
            upper_rows[kept] = step_of_row[upper_rows[t]];
            upper_values[kept] = upper_values[t];
            kept += 1;
        }
        diagonal.push(upper_values[end - 1]);
        upper_offsets[k + 1] = kept;
        start = end;
    }
    upper_rows.truncate(kept);
    upper_values.truncate(kept);
    for row in &mut lower_rows {
        *row = step_of_row[*row];
    }
    let mut permutation = vec![0; n];
    for (row, &step) in step_of_row.iter().enumerate() {
        permutation[step] = row;
    }
    Ok(Some(SparseLu {
        factors: Columns {
            lower: Compressed {
                offsets: lower_offsets,
                rows: lower_rows,
                values: lower_values,
            },
            upper: Compressed {
                offsets: upper_offsets,
                rows: upper_rows,
                values: upper_values,
            },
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

impl Compressed {
    fn column(&self, k: usize) -> impl Iterator<Item = (usize, f64)> + '_ {
        let range = self.offsets[k]..self.offsets[k + 1];
        self.rows[range.clone()]
            .iter()
            .copied()
            .zip(self.values[range].iter().copied())
    }
}

/// The factors of the left-looking elimination: strict lower L and strict upper U by columns, and the pivots.
#[derive(Clone, Debug)]
pub(super) struct Columns {
    pub(super) lower: Compressed,
    pub(super) upper: Compressed,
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
    pub(super) fn stored_entries(&self) -> usize {
        self.lower.values.len() + self.upper.values.len() + self.diagonal.len()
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
                for (i, l) in self.lower.column(k) {
                    y[i] -= l * value;
                }
            }
        }
        for k in (0..y.len()).rev() {
            let value = finite(y[k] / self.diagonal[k])?;
            y[k] = value;
            if value != 0. {
                for (i, u) in self.upper.column(k) {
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
            let sum = self.upper.column(k).fold(z[k], |s, (i, u)| s - u * z[i]);
            z[k] = finite(sum / self.diagonal[k])?;
        }
        for k in (0..z.len()).rev() {
            let sum = self.lower.column(k).fold(z[k], |s, (i, l)| s - l * z[i]);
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
            for (i, v) in lu.factors.lower.column(k) {
                l[i][k] = v;
            }
            for (i, v) in lu.factors.upper.column(k) {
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
}
