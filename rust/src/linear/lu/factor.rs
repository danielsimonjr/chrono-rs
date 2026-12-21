//! Row-oriented sparse elimination in natural column order.
use super::SparseLu;
use crate::linear::{CsrMatrix, LinearError};
use std::collections::{BTreeMap, BTreeSet};

pub(super) fn factor(a: &CsrMatrix, max_entries: usize) -> Result<SparseLu, LinearError> {
    eliminate(a, max_entries, 0., None)?.ok_or(LinearError::NumericalBreakdown)
}

// When collecting diagnostics, skip unusable columns and continue the
// elimination to identify later dependent columns. Never solve with a
// partial factor. Ordinary LU still stops immediately on the first failure.
pub(super) fn eliminate(
    a: &CsrMatrix,
    max_entries: usize,
    tolerance: f64,
    mut nulls: Option<&mut Vec<usize>>,
) -> Result<Option<SparseLu>, LinearError> {
    let n = a.offsets.len() - 1;
    let mut entries = a.values.len();
    if entries > max_entries {
        return Err(LinearError::StorageLimit);
    }
    if nulls.is_none() && a.offsets.windows(2).any(|pair| pair[0] == pair[1]) {
        return Err(LinearError::NumericalBreakdown);
    }
    let mut rows = Vec::with_capacity(n);
    let mut active = vec![BTreeSet::new(); n];
    for i in 0..n {
        let mut row = BTreeMap::new();
        for k in a.offsets[i]..a.offsets[i + 1] {
            let j = a.columns[k];
            if !a.values[k].is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            row.insert(j, a.values[k]);
            active[j].insert(i);
        }
        rows.push(row);
    }

    let mut permutation = Vec::with_capacity(n);
    let mut packed = Vec::with_capacity(n);
    for k in 0..n {
        // Keep rows at their original IDs until selected. Moving the entire
        // row to the output permutes its earlier L entries along with U.
        let mut candidates = std::mem::take(&mut active[k]);
        let mut largest = tolerance;
        let mut pivot = None;
        for &i in &candidates {
            let magnitude = rows[i][&k].abs();
            if magnitude > largest {
                largest = magnitude;
                pivot = Some(i);
            }
        }
        let Some(pivot) = pivot else {
            let columns = nulls.as_mut().ok_or(LinearError::NumericalBreakdown)?;
            columns.push(k);
            continue;
        };
        candidates.remove(&pivot);
        let source = std::mem::take(&mut rows[pivot]);
        let diagonal = source[&k];
        for (&j, _) in source.range(k + 1..) {
            active[j].remove(&pivot);
        }

        for i in candidates {
            let row = &mut rows[i];
            let multiplier = row[&k] / diagonal;
            // The input entry was nonzero. Underflow here loses the
            // multiplier and can corrupt subsequent elimination updates.
            if multiplier == 0. || !multiplier.is_finite() {
                return Err(LinearError::NumericalBreakdown);
            }
            row.insert(k, multiplier);
            for (&j, &upper) in source.range(k + 1..) {
                let old = row.get(&j).copied().unwrap_or(0.);
                let value = old - multiplier * upper;
                if !value.is_finite() {
                    return Err(LinearError::NumericalBreakdown);
                }
                // Exact cancellation removes the pivot candidate too.
                // Never drop a small nonzero pivot based on its magnitude.
                if value == 0. {
                    if row.remove(&j).is_some() {
                        entries -= 1;
                        active[j].remove(&i);
                    }
                } else {
                    if old == 0. {
                        if entries == max_entries {
                            return Err(LinearError::StorageLimit);
                        }
                        entries += 1;
                        active[j].insert(i);
                    }
                    row.insert(j, value);
                }
            }
        }
        permutation.push(pivot);
        packed.push(source);
    }
    if packed.len() < n {
        return Ok(None);
    }
    Ok(Some(SparseLu {
        factors: CsrMatrix::from_sorted_rows(packed)?,
        permutation,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let lu = factor(&a, 8).unwrap();
        assert_eq!(lu.permutation, [1, 2, 0]);
        let f = &lu.factors;
        for (i, &row) in lu.permutation.iter().enumerate() {
            for j in 0..3 {
                let product: f64 = (0..=i.min(j))
                    .map(|k| {
                        let lower = if i == k { 1. } else { f.entry(i, k) };
                        lower * f.entry(k, j)
                    })
                    .sum();
                assert_eq!(product, a.entry(row, j));
            }
        }
    }

    #[test]
    fn storage_tracks_fill_and_cancellation() {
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
            assert!(matches!(factor(&a, limit), Err(LinearError::StorageLimit)));
        }
        let lu = factor(&a, 7).unwrap();
        assert_eq!(lu.factors.entry(1, 2), -2.);
        assert_eq!(lu.factors.entry(2, 2), 2.);

        // Cancelling (1,1) frees one slot before (1,2) becomes nonzero.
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
        let lu = factor(&a, 7).unwrap();
        assert_eq!(lu.permutation, [0, 2, 1]);
        assert_eq!(lu.factors.values.len(), 7);
    }

    #[test]
    fn singular_or_overflowing_pivots_fail() {
        let matrix = |last| {
            CsrMatrix::from_triplets(2, [(0, 0, 1.), (0, 1, last), (1, 0, -1.), (1, 1, last)])
                .unwrap()
        };
        for a in [matrix(0.), matrix(f64::MAX)] {
            assert!(matches!(
                factor(&a, 4),
                Err(LinearError::NumericalBreakdown)
            ));
        }
    }
}
