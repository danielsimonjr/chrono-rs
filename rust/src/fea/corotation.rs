// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChMatrixCorotation`: pre- or post-multiplication of a matrix by a block
//! diagonal C whose 3 x 3 blocks are rotations, without building C.
//!
//! The result has the shape of K. Only the rows (C K) or columns (K C^T) of
//! the first `blocks` blocks are written; the rest stay zero, as in a zeroed
//! C++ output matrix.
use crate::matrix::{DenseMatrix, StorageOrder};

/// A 3 x 3 rotation (any finite matrix is accepted).
pub type Block = [[f64; 3]; 3];

/// The largest number of rows or columns of K, and three times the
/// largest number of rotations of one list.
pub const MAX_SIZE: usize = 3 * 1024;
/// The largest number of entries of K: that of a [`DenseMatrix`] (2 MiB of
/// values).
pub const MAX_ENTRIES: usize = crate::matrix::MAX_ELEMENTS;

fn finite(blocks: &[Block]) -> bool {
    blocks.iter().flatten().flatten().all(|x| x.is_finite())
}

// `listed` blocks each need their own rotation; a shared one serves all.
fn checked(
    k: &DenseMatrix,
    rotations: &[Block],
    blocks: usize,
    size: usize,
    listed: bool,
) -> Option<()> {
    let ok = k.rows() <= MAX_SIZE
        && k.columns() <= MAX_SIZE
        && rotations.len() <= MAX_SIZE / 3
        && blocks.checked_mul(3)? <= size
        && (!listed || blocks <= rotations.len())
        && finite(rotations);
    ok.then_some(())
}

fn product(
    k: &DenseMatrix,
    rotation: impl Fn(usize) -> Block,
    blocks: usize,
    post: bool,
) -> Option<DenseMatrix> {
    let (rows, cols) = (k.rows(), k.columns());
    let a = k.values();
    let mut out = vec![0.; rows * cols];
    for b in 0..blocks {
        let r = rotation(b);
        let base = 3 * b;
        if post {
            for i in 0..rows {
                for (row, rr) in r.iter().enumerate() {
                    out[i * cols + base + row] =
                        (0..3).map(|c| a[i * cols + base + c] * rr[c]).sum();
                }
            }
        } else {
            for j in 0..cols {
                for (row, rr) in r.iter().enumerate() {
                    out[(base + row) * cols + j] =
                        (0..3).map(|c| rr[c] * a[(base + c) * cols + j]).sum();
                }
            }
        }
    }
    DenseMatrix::new(rows, cols, out, StorageOrder::RowMajor)
}

/// `ComputeCK(K, R, nblocks, CK)`: C K with the same rotation R in every
/// block. `None` when 3 `blocks` exceeds the rows of K, K is larger than
/// [MAX_SIZE], or R is not finite.
pub fn compute_ck(k: &DenseMatrix, r: &Block, blocks: usize) -> Option<DenseMatrix> {
    checked(k, std::slice::from_ref(r), blocks, k.rows(), false)?;
    product(k, |_| *r, blocks, false)
}

/// `ComputeKCt(K, R, nblocks, KC)`: K C^T with the same rotation R in every
/// block. `None` as [compute_ck], for the columns of K.
pub fn compute_kct(k: &DenseMatrix, r: &Block, blocks: usize) -> Option<DenseMatrix> {
    checked(k, std::slice::from_ref(r), blocks, k.columns(), false)?;
    product(k, |_| *r, blocks, true)
}

/// `ComputeCK(K, std::vector<R*>, nblocks, CK)`: C K with rotation
/// `rotations[b]` in block b. `None` also when there are fewer rotations
/// than blocks (C++ reads past the list).
pub fn compute_ck_blocks(
    k: &DenseMatrix,
    rotations: &[Block],
    blocks: usize,
) -> Option<DenseMatrix> {
    checked(k, rotations, blocks, k.rows(), true)?;
    product(k, |b| rotations[b], blocks, false)
}

/// `ComputeKCt(K, std::vector<R*>, nblocks, KC)`: K C^T with rotation
/// `rotations[b]` in block b. `None` as [compute_ck_blocks], for the
/// columns of K.
pub fn compute_kct_blocks(
    k: &DenseMatrix,
    rotations: &[Block],
    blocks: usize,
) -> Option<DenseMatrix> {
    checked(k, rotations, blocks, k.columns(), true)?;
    product(k, |b| rotations[b], blocks, true)
}
