// Rust adaptation of the COLAMD algorithm and Eigen sparse Householder
// ordering conventions. The implementation stores the incidence graph
// explicitly and uses row patterns to discover reflector dependencies.
// This file is part of Eigen, a lightweight C++ template library
// for linear algebra.
//
// Copyright (C) 2012 Desire Nuentsa Wakam <desire.nuentsa_wakam@inria.fr>
//
// This Source Code Form is subject to the terms of the Mozilla
// Public License v. 2.0. If a copy of the MPL was not distributed
// with this file, You can obtain one at http://mozilla.org/MPL/2.0/.

// This file is modified from the colamd/symamd library. The copyright is below

//   The authors of the code itself are Stefan I. Larimore and Timothy A.
//   Davis (davis@cise.ufl.edu), University of Florida.  The algorithm was
//   developed in collaboration with John Gilbert, Xerox PARC, and Esmond
//   Ng, Oak Ridge National Laboratory.
//
//     Date:
//
//   September 8, 2003.  Version 2.3.
//
//     Acknowledgements:
//
//   This work was supported by the National Science Foundation, under
//   grants DMS-9504974 and DMS-9803599.
//
//     Notice:
//
//   Copyright (c) 1998-2003 by the University of Florida.
//   All Rights Reserved.
//
//   THIS MATERIAL IS PROVIDED AS IS, WITH ABSOLUTELY NO WARRANTY
//   EXPRESSED OR IMPLIED.  ANY USE IS AT YOUR OWN RISK.
//
//   Permission is hereby granted to use, copy, modify, and/or distribute
//   this program, provided that the Copyright, this License, and the
//   Availability of the original version is retained on all copies and made
//   accessible to the end-user of any code or package that includes COLAMD
//   or any modified version of COLAMD.
//
//     Availability:
//
//   The colamd/symamd library is available at
//
//       http://www.suitesparse.com
// SparseQR.h Copyright (C) 2012-2013 Desire Nuentsa <desire.nuentsa_wakam@inria.fr>
// Copyright (C) 2012-2014 Gael Guennebaud <gael.guennebaud@inria.fr>
// The same Mozilla Public License v. 2.0 notice above applies.

use super::LinearError;

/// Maximum square order for [solve_ordered_qr].
pub const ORDERED_QR_LIMIT: usize = 128;

/// Solution in input order and the original column index of each QR pivot.
#[derive(Clone, Debug)]
pub struct OrderedSolution {
    pub x: Vec<f64>,
    pub columns: Vec<usize>,
}

#[derive(Clone, Default)]
struct Column {
    rows: Vec<usize>,
    // Lower score wins. Prefer the most recently updated on ties.
    key: Option<(usize, usize)>,
    members: Vec<usize>,
}

impl Column {
    fn active(&self) -> bool {
        self.key.is_some()
    }
    fn finish(&mut self, order: &mut Vec<usize>) {
        self.key = None;
        order.append(&mut self.members);
    }
}

// Approximate minimum degree in the column intersection graph. Merge
// incident rows into one fill row, absorb redundant rows and combine
// structurally identical columns. The dense cutoff is half the rows for a
// column and half the columns for a row. `height` is the number of rows.
fn permutation(height: usize, pattern: &[Vec<usize>]) -> Vec<usize> {
    let n = pattern.len();
    let mut rows = vec![Vec::new(); height];
    let mut dense = Vec::new();
    for (j, indices) in pattern.iter().enumerate() {
        if indices.len() > height / 2 {
            dense.push(j);
        } else {
            for &i in indices {
                rows[i].push(j);
            }
        }
    }
    let mut cols = vec![Column::default(); n];
    for (i, entries) in rows.iter().enumerate() {
        if entries.len() <= n / 2 {
            for &j in entries {
                cols[j].rows.push(i);
            }
        }
    }
    // Columns with dense rows only, and those without a row.
    let (mut uncovered, mut empty) = (Vec::new(), Vec::new());
    for (j, col) in cols.iter_mut().enumerate() {
        if pattern[j].is_empty() {
            empty.push(j);
        } else if col.rows.is_empty() {
            if pattern[j].len() <= height / 2 {
                uncovered.push(j);
            }
        } else {
            let degree: usize = col.rows.iter().map(|&i| rows[i].len() - 1).sum();
            col.key = Some((n.min(degree), n * n + j));
            col.members.push(j);
        }
    }

    let mut order = Vec::with_capacity(n);
    let mut priority = n * n;
    while let Some((_, pivot)) = cols
        .iter()
        .enumerate()
        .filter_map(|(j, col)| Some((col.key?, j)))
        .min()
    {
        cols[pivot].finish(&mut order);
        let mut union = Vec::new();
        let mut neighbor = vec![false; n];
        for &i in &cols[pivot].rows {
            for &j in &rows[i] {
                if cols[j].active() && !neighbor[j] {
                    neighbor[j] = true;
                    union.push(j);
                }
            }
        }
        let outside: Vec<usize> = rows
            .iter()
            .map(|row| {
                row.iter()
                    .filter(|&&j| !neighbor[j])
                    .map(|&j| cols[j].members.len())
                    .sum()
            })
            .collect();
        for &j in &union {
            let col = &mut cols[j];
            col.rows.retain(|&i| outside[i] != 0);
            if col.rows.is_empty() {
                col.finish(&mut order);
            }
        }
        let degree: usize = union.iter().map(|&j| cols[j].members.len()).sum();
        // In each equivalence class the last column encountered is the
        // principal column. Children precede it in original index order.
        for (k, &j) in union.iter().enumerate().rev() {
            if !cols[j].active() {
                continue;
            }
            let mut group = std::mem::take(&mut cols[j].members);
            for &other in &union[..k] {
                if cols[other].active() && cols[j].rows == cols[other].rows {
                    cols[other].finish(&mut group);
                }
            }
            group.retain(|&i| i != j);
            group.sort_unstable();
            group.push(j);
            cols[j].members = group;
        }
        let fill = cols[pivot].rows[0];
        rows[fill].clear();
        for j in union {
            let col = &mut cols[j];
            if !col.active() {
                continue;
            }
            let extra: usize = col.rows.iter().map(|&r| outside[r]).sum();
            let estimate = (degree + extra).min(n - order.len()) - col.members.len();
            priority -= 1;
            col.key = Some((estimate, priority));
            col.rows.push(fill);
            rows[fill].push(j);
        }
    }
    order.extend(uncovered);
    order.extend(dense);
    order.extend(empty);
    order
}

struct Reflector {
    values: Vec<(usize, f64)>,
    scale: f64,
}

impl Reflector {
    fn apply(&self, column: &mut [f64]) {
        let dot: f64 = self.values.iter().map(|&(i, v)| v * column[i]).sum();
        let factor = dot * self.scale;
        for &(i, v) in &self.values {
            column[i] -= factor * v;
        }
    }
}

// Discover the nonzero structure of each incoming column via its row
// incidences. A reflector with no previous successor reaches this column
// first, and therefore contributes its pattern to the new reflector.
fn factor(
    pattern: &[Vec<usize>],
    order: &[usize],
    matrix: &mut [Vec<f64>],
    rhs: &mut [f64],
    threshold: f64,
) -> Result<(), LinearError> {
    let n = order.len();
    let mut first: Vec<_> = (0..n).collect();
    let mut parent = vec![None; n];
    let mut reflectors: Vec<Reflector> = Vec::with_capacity(n);
    for (k, &j) in order.iter().enumerate() {
        let col = &mut matrix[j];
        let mut seen = vec![false; n];
        seen[k] = true;
        let mut support = vec![k];
        let mut previous = Vec::new();
        // Even a missing pivot participates in the column elimination tree.
        for i in pattern[j].iter().copied().chain([k]) {
            first[i] = first[i].min(k);
            let mut node = first[i];
            let start = previous.len();
            while !seen[node] {
                previous.push(node);
                seen[node] = true;
                node = *parent[node].get_or_insert(k);
            }
            previous[start..].reverse();
            if i > k && !seen[i] {
                support.push(i);
                seen[i] = true;
            }
        }
        for index in previous.into_iter().rev() {
            let h = &reflectors[index];
            h.apply(col);
            if parent[index] == Some(k) {
                for &(i, _) in &h.values {
                    if !seen[i] {
                        seen[i] = true;
                        support.push(i);
                    }
                }
            }
        }
        let first = col[k];
        let tail: f64 = support[1..].iter().map(|&i| col[i] * col[i]).sum();
        let mut scale = 0.;
        if tail != 0. {
            let size = (first * first + tail).sqrt();
            col[k] = if first >= 0. { -size } else { size };
            scale = (col[k] - first) / col[k];
        }
        if !col[k].is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        if col[k].abs() < threshold || !col[k].is_normal() {
            return Err(LinearError::RankDeficient);
        }
        let values = support
            .into_iter()
            .map(|i| {
                (
                    i,
                    if i == k {
                        1.
                    } else if tail == 0. {
                        0.
                    } else {
                        col[i] / (first - col[k])
                    },
                )
            })
            .collect();
        let h = Reflector { values, scale };
        h.apply(rhs);
        reflectors.push(h);
    }
    Ok(())
}

/// Solve a full-rank real square system in the ordering of Chrono's
/// ChSolverSparseQR. Supply zero-based (row, column, value) entries.
/// Values at repeated coordinates add. Explicit zeros retain their
/// structural positions, as in a locked sparsity pattern.
///
/// The order is the RHS length in `1..=128`. This bounded solver uses
/// quadratic workspace and rejects a small pivot rather than returning
/// a partial or minimum-norm solution. See [super::SparseQr] for a larger
/// sparse Givens factorization with reusable right hand sides.
pub fn solve_ordered_qr(
    entries: impl IntoIterator<Item = (usize, usize, f64)>,
    rhs: &[f64],
) -> Result<OrderedSolution, LinearError> {
    let n = rhs.len();
    if !(1..=ORDERED_QR_LIMIT).contains(&n) || !rhs.iter().all(|x| x.is_finite()) {
        return Err(LinearError::InvalidInput);
    }
    let mut matrix = vec![vec![0.; n]; n];
    let mut pattern = vec![Vec::new(); n];
    let mut marked = vec![false; n * n];
    for (i, j, v) in entries {
        if i >= n || j >= n {
            return Err(LinearError::InvalidEntry);
        }
        matrix[j][i] += v;
        if !matrix[j][i].is_finite() {
            return Err(LinearError::InvalidEntry);
        }
        if !marked[j * n + i] {
            pattern[j].push(i);
            marked[j * n + i] = true;
        }
    }
    for p in &mut pattern {
        p.sort_unstable();
    }
    let columns = permutation(n, &pattern);
    let mut b = rhs.to_vec();
    let largest = matrix
        .iter()
        .map(|v| super::dot(v, v))
        .fold(0., f64::max)
        .sqrt();
    if !largest.is_finite() {
        return Err(LinearError::NumericalBreakdown);
    }
    factor(
        &pattern,
        &columns,
        &mut matrix,
        &mut b,
        40. * n as f64 * largest * f64::EPSILON,
    )?;
    let mut x = vec![0.; n];
    for (k, &j) in columns.iter().enumerate().rev() {
        x[j] = b[k] / matrix[j][k];
        if !x[j].is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        for (v, &r) in b[..k].iter_mut().zip(&matrix[j]) {
            *v -= r * x[j];
        }
    }
    Ok(OrderedSolution { x, columns })
}

/// Most columns of [rank_revealing_qr].
pub const RANK_QR_COLUMNS: usize = 4096;
/// Most entries of the reflectors of [rank_revealing_qr].
const RANK_QR_ENTRIES: usize = 1 << 21;

/// Pivots of a QR factorization of a sparse matrix of any shape and rank.
#[derive(Clone, Debug, PartialEq)]
pub struct RankRevealingQr {
    /// The original column of each pivot. The columns that depend on those before them come last, in the order in
    /// which they were met.
    pub columns: Vec<usize>,
    /// The diagonal of R in this order, one entry for each independent column.
    pub diagonal: Vec<f64>,
}

/// The rank-revealing factorization of Eigen's `SparseQR` with `COLAMDOrdering`: a column whose pivot is below
/// `20 (rows + columns) max|column| epsilon` moves to the end. `matrix` holds the `(row, value)` entries of each column,
/// at most one for each row; a stored zero counts in the ordering. A column whose pivot is at most `tolerance` moves to
/// the end too; Eigen's threshold alone holds for zero. At most [RANK_QR_COLUMNS] columns.
pub fn rank_revealing_qr(
    rows: usize,
    matrix: &[Vec<(usize, f64)>],
    tolerance: f64,
) -> Result<RankRevealingQr, LinearError> {
    let n = matrix.len();
    if n > RANK_QR_COLUMNS || rows > 6 * RANK_QR_ENTRIES || !tolerance.is_finite() || tolerance < 0.
    {
        return Err(LinearError::InvalidInput);
    }
    let mut pattern = Vec::with_capacity(n);
    let mut largest = 0_f64;
    for column in matrix {
        let mut indices: Vec<usize> = column.iter().map(|&(i, _)| i).collect();
        indices.sort_unstable();
        let norm = column.iter().map(|&(_, v)| v * v).sum::<f64>().sqrt();
        if indices.last().is_some_and(|&i| i >= rows)
            || indices.windows(2).any(|w| w[0] == w[1])
            || !norm.is_finite()
        {
            return Err(LinearError::InvalidEntry);
        }
        largest = largest.max(norm);
        pattern.push(indices);
    }
    if largest == 0. {
        largest = 1.;
    }
    let threshold = 20. * (rows + n) as f64 * largest * f64::EPSILON;
    let (mut columns, mut dependent) = (Vec::with_capacity(n), Vec::new());
    let mut diagonal = Vec::new();
    let mut reflectors: Vec<Reflector> = Vec::new();
    let mut entries = 0;
    let mut column = vec![0.; rows];
    for j in permutation(rows, &pattern) {
        column.fill(0.);
        for &(i, v) in &matrix[j] {
            column[i] = v;
        }
        for h in &reflectors {
            h.apply(&mut column);
        }
        let k = diagonal.len();
        let first = column.get(k).copied().unwrap_or(0.);
        let below: Vec<(usize, f64)> = (k + 1..rows)
            .map(|i| (i, column[i]))
            .filter(|&(_, v)| v != 0.)
            .collect();
        let tail: f64 = below.iter().map(|&(_, v)| v * v).sum();
        let mut pivot = first;
        if tail != 0. {
            let size = (first * first + tail).sqrt();
            pivot = if first >= 0. { -size } else { size };
        }
        if !pivot.is_finite() {
            return Err(LinearError::NumericalBreakdown);
        }
        if pivot.abs() < threshold || pivot.abs() <= tolerance || k == rows {
            dependent.push(j);
            continue;
        }
        entries += below.len() + 1;
        if entries > RANK_QR_ENTRIES {
            return Err(LinearError::StorageLimit);
        }
        let scaled = below.into_iter().map(|(i, v)| (i, v / (first - pivot)));
        reflectors.push(Reflector {
            values: [(k, 1.)].into_iter().chain(scaled).collect(),
            scale: (pivot - first) / pivot,
        });
        columns.push(j);
        diagonal.push(pivot);
    }
    columns.extend(dependent);
    Ok(RankRevealingQr { columns, diagonal })
}
