//! Sparse QR by row rotations. Active row IDs never change, so the stored
//! rotations apply directly to a right-hand side in original row order.
use super::{Rotation, SparseQr};
use crate::linear::{CsrMatrix, LinearError};
use std::collections::{BTreeMap, BTreeSet};

type Row = BTreeMap<usize, f64>;

pub(super) fn factor(
    mut rows: Vec<Row>,
    columns: usize,
    max_entries: usize,
) -> Result<SparseQr, LinearError> {
    let m = rows.len();
    let mut free = max_entries;
    let mut original = vec![0_f64; columns];
    let mut active = vec![BTreeSet::new(); columns];
    for (i, row) in rows.iter().enumerate() {
        free = free
            .checked_sub(row.len())
            .ok_or(LinearError::StorageLimit)?;
        for (&j, &value) in row {
            original[j] = crate::math::hypot(original[j], value);
            if !original[j].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            active[j].insert(i);
        }
    }

    let mut rotations = Vec::new();
    let mut pivots = Vec::with_capacity(columns);
    let mut upper = Vec::with_capacity(columns);
    let mut keys = Vec::new();
    for k in 0..columns {
        let mut candidates = std::mem::take(&mut active[k]);
        let mut remaining = 0_f64;
        let mut largest = 0.;
        let mut pivot = None;
        for &i in &candidates {
            let magnitude = rows[i][&k].abs();
            remaining = crate::math::hypot(remaining, magnitude);
            if magnitude > largest {
                largest = magnitude;
                pivot = Some(i);
            }
        }
        if !remaining.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        let pivot = pivot.ok_or(LinearError::RankDeficient)?;
        if remaining / original[k] <= f64::EPSILON * m as f64 {
            return Err(LinearError::RankDeficient);
        }
        // The pivot row is now part of R. Only the other row of each
        // rotation participates in future pivot searches.
        candidates.remove(&pivot);
        let mut top = std::mem::take(&mut rows[pivot]);
        for (&j, _) in top.range(k + 1..) {
            active[j].remove(&pivot);
        }
        for row in candidates {
            let bottom = &mut rows[row];
            let x = top[&k];
            let y = bottom.remove(&k).ok_or(LinearError::NumericalBreakdown)?;
            // Compute the direction separately from the pivot to retain
            // orthogonality even when the pivot is subnormal.
            let scale = x.abs().max(y.abs());
            let (u, v) = (x / scale, y / scale);
            let length = crate::math::hypot(u, v);
            let (c, s) = (u / length, v / length);
            let diagonal = crate::math::hypot(x, y);
            if !diagonal.is_finite() || s == 0. {
                return Err(LinearError::NumericalBreakdown);
            }
            top.insert(k, diagonal);
            // The eliminated entry pays for its rotation. Only fill in
            // the trailing columns requires additional storage.
            rotations.push(Rotation { pivot, row, c, s });
            keys.clear();
            keys.extend(top.range(k + 1..).map(|(&j, _)| j));
            keys.extend(bottom.keys().copied().filter(|j| !top.contains_key(j)));
            for &j in &keys {
                let a = top.get(&j).copied().unwrap_or(0.);
                let b = bottom.get(&j).copied().unwrap_or(0.);
                let upper_value = c * a + s * b;
                let lower_value = c * b - s * a;
                if !upper_value.is_finite() || !lower_value.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                free += usize::from(a != 0.) + usize::from(b != 0.);
                let needed = usize::from(upper_value != 0.) + usize::from(lower_value != 0.);
                free = free.checked_sub(needed).ok_or(LinearError::StorageLimit)?;
                if upper_value == 0. {
                    top.remove(&j);
                } else {
                    top.insert(j, upper_value);
                }
                if lower_value == 0. {
                    bottom.remove(&j);
                    active[j].remove(&row);
                } else {
                    bottom.insert(j, lower_value);
                    if b == 0. {
                        active[j].insert(row);
                    }
                }
            }
        }
        pivots.push(pivot);
        upper.push(top);
    }
    Ok(SparseQr {
        rows: m,
        upper: CsrMatrix::from_sorted_rows(upper)?,
        pivots,
        rotations,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotations_reproduce_upper_in_selected_rows_and_zero_the_rest() {
        let mut dense = [
            [0., 1., 0.],
            [4., 0., 2.],
            [3., 1., 1.],
            [0., 5., 2.],
            [2., 0., 0.],
        ];
        let rows = dense
            .iter()
            .map(|row| {
                row.iter()
                    .copied()
                    .enumerate()
                    .filter(|&(_, x)| x != 0.)
                    .collect()
            })
            .collect();
        let qr = factor(rows, 3, usize::MAX).unwrap();
        assert_eq!(qr.pivots[0], 1);
        for r in &qr.rotations {
            #[allow(clippy::needless_range_loop)] // Column index shared by several rows.
            for j in 0..3 {
                let a = dense[r.pivot][j];
                let b = dense[r.row][j];
                dense[r.pivot][j] = r.c * a + r.s * b;
                dense[r.row][j] = r.c * b - r.s * a;
            }
        }
        for (id, row) in dense.iter().enumerate() {
            let pivot = qr.pivots.iter().position(|&p| p == id);
            for (j, &value) in row.iter().enumerate() {
                let expected = pivot.map_or(0., |i| qr.upper.entry(i, j));
                assert!((value - expected).abs() < 1e-13);
            }
        }
    }

    #[test]
    fn rank_threshold_is_relative_to_each_original_column() {
        let run = |delta| {
            factor(
                vec![
                    Row::from([(0, 1.), (1, 1.)]),
                    Row::from([(0, 1.), (1, 1. + delta)]),
                ],
                2,
                8,
            )
        };
        for delta in [0., f64::EPSILON] {
            assert!(matches!(run(delta), Err(LinearError::RankDeficient)));
        }
        assert!(run(1e-10).is_ok());
        assert!(factor(
            vec![Row::from([(0, 1e200)]), Row::from([(1, 1e-200)])],
            2,
            2
        )
        .is_ok());
        assert!(matches!(
            factor(vec![Row::new()], 1, 1),
            Err(LinearError::RankDeficient)
        ));
    }

    #[test]
    fn budget_counts_rotations_and_fill_and_rejects_overflow() {
        let run = |limit| {
            factor(
                vec![Row::from([(0, 4.), (1, 1.)]), Row::from([(0, 3.)])],
                2,
                limit,
            )
        };
        assert!(matches!(run(3), Err(LinearError::StorageLimit)));
        let qr = run(4).unwrap();
        assert_eq!(qr.rotations.len() + qr.upper.values.len(), 4);
        assert!(matches!(
            factor(vec![Row::from([(0, f64::MAX)]); 2], 1, 2),
            Err(LinearError::NumericalBreakdown)
        ));
    }
}
