// Copyright (c) 2021 projectchrono.org. BSD license, see LICENSE.
//! Compact products from chrono/multicore_math/matrix.cpp.
use super::Operation;
use std::ops::{Add, Mul};

/// Products on 3×2 matrices, packed as two XYZ columns without SIMD padding.
/// Symmetric matrices use the lower triangle packed column by column.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rectangular {
    /// A v for a two-component vector v.
    MultiplyVector,
    /// S A for a symmetric 3×3 matrix S and a 3×2 matrix A.
    SymmetricMultiply,
    /// Entries 11,21,22 of Aᵀ B. As in TransposeTimesWithSymmetricResult,
    /// the off-diagonal value comes directly from column 2 of A and 1 of B.
    TransposeProduct,
    /// Entries 11,21,22 of Aᵀ S A, evaluated as (S A)ᵀ A.
    Conjugate,
}

impl Rectangular {
    pub const ALL: [Self; 4] = [
        Self::MultiplyVector,
        Self::SymmetricMultiply,
        Self::TransposeProduct,
        Self::Conjugate,
    ];

    /// Record sizes for the left input, right input and product.
    pub const fn widths(self) -> (usize, usize, usize) {
        match self {
            Self::MultiplyVector => (6, 2, 3),
            Self::SymmetricMultiply => (6, 6, 6),
            Self::TransposeProduct | Self::Conjugate => (6, 6, 3),
        }
    }

    /// The number of records in a batch with matching lengths and finite
    /// entries.
    pub fn records<T: Copy + Into<f64>>(self, left: &[T], right: &[T]) -> Option<usize> {
        let (a, b, _) = self.widths();
        let count = left.len() / a;
        (left.len().is_multiple_of(a)
            && count.checked_mul(b)? == right.len()
            && left.iter().chain(right).all(|&x| x.into().is_finite()))
        .then_some(count)
    }

    pub fn apply(self, left: &[f64], right: &[f64]) -> Option<Vec<f64>> {
        self.products(left, right)
    }

    /// Single precision in both storage and arithmetic.
    pub fn apply_f32(self, left: &[f32], right: &[f32]) -> Option<Vec<f32>> {
        self.products(left, right)
    }

    fn products<T>(self, left: &[T], right: &[T]) -> Option<Vec<T>>
    where
        T: Copy + Into<f64> + Add<Output = T> + Mul<Output = T>,
    {
        let (a, b, c) = self.widths();
        let count = self.records(left, right)?;
        let mut result = Vec::new();
        result.try_reserve_exact(count.checked_mul(c)?).ok()?;
        for (l, r) in left.chunks(a).zip(right.chunks(b)) {
            match self {
                Self::MultiplyVector => {
                    for i in 0..3 {
                        result.push(l[i] * r[0] + l[i + 3] * r[1]);
                    }
                }
                Self::SymmetricMultiply => result.extend(product(l, r)),
                Self::TransposeProduct => result.extend(lower(l, r)),
                Self::Conjugate => result.extend(lower(&product(r, l), l)),
            }
        }
        result
            .iter()
            .all(|&x| x.into().is_finite())
            .then_some(result)
    }
}

fn product<T: Copy + Add<Output = T> + Mul<Output = T>>(s: &[T], a: &[T]) -> [T; 6] {
    // Row indices in the packed lower triangle 11,21,31,22,32,33.
    let rows = [[0, 1, 2], [1, 3, 4], [2, 4, 5]];
    std::array::from_fn(|i| {
        let [x, y, z] = rows[i % 3];
        let j = i / 3 * 3;
        s[x] * a[j] + s[y] * a[j + 1] + s[z] * a[j + 2]
    })
}

fn lower<T: Copy + Add<Output = T> + Mul<Output = T>>(a: &[T], b: &[T]) -> [T; 3] {
    [(0, 0), (3, 0), (3, 3)].map(|(i, j)| a[i] * b[j] + a[i + 1] * b[j + 1] + a[i + 2] * b[j + 2])
}

fn mixed(op: Operation, matrices: &[f32]) -> Option<Vec<f32>> {
    let mut input = Vec::new();
    input.try_reserve_exact(matrices.len()).ok()?;
    input.extend(matrices.iter().copied().map(f64::from));
    let result = op.apply(&input, &[])?;
    let mut packed = Vec::new();
    packed.try_reserve_exact(result.len()).ok()?;
    for v in result {
        let x = v as f32;
        if !x.is_finite() {
            return None;
        }
        packed.push(x);
    }
    Some(packed)
}

/// Signed SVD of column-major 3×3 matrices. Store input and output in
/// single precision, use f64 Jacobi rotations internally. Layout matches
/// [Operation::Svd]. Reject results that overflow the storage precision.
pub fn mixed_svd(matrices: &[f32]) -> Option<Vec<f32>> {
    mixed(Operation::Svd, matrices)
}

/// Right polar factors with f32 storage and f64 computation.
/// Same reflection convention and layout as [Operation::Polar].
pub fn mixed_polar(matrices: &[f32]) -> Option<Vec<f32>> {
    mixed(Operation::Polar, matrices)
}
