// Copyright (c) 2021 projectchrono.org. BSD license, see LICENSE.
//! Batched matrix and vector operations from Chrono's multicore_math.
//!
//! Matrices use the column order of the nine-argument Mat33 constructor,
//! without padding. Vector records have two to four lanes. Operations use
//! records from a flat left input and (for binary operations) a flat right
//! input. Output order is stable across worker counts. No device is required.

mod compact;
pub use compact::CompactOperation;
mod decomposition;
mod rectangular;
mod vectors;
pub use rectangular::{mixed_polar, mixed_svd, Rectangular};
pub use vectors::VectorOperation;

type Matrix = [f64; 9];
type Vector = [f64; 3];

/// Operations in Wasm opcode order. Use [Operation::widths] for record sizes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    Multiply,
    /// Aᵀ B
    TransposeMultiply,
    /// A Bᵀ
    MultiplyTranspose,
    MultiplyVector,
    Transpose,
    /// Aᵀ A packed like SymMat33: 11, 21, 31, 22, 32, 33.
    NormalEquations,
    OuterProduct,
    SkewSymmetric,
    Add,
    Subtract,
    Scale,
    Abs,
    Determinant,
    Trace,
    Adjoint,
    AdjointTranspose,
    /// Chrono returns the zero matrix for nonpositive determinants.
    Inverse,
    /// Transpose of Chrono's determinant-guarded inverse.
    InverseTranspose,
    Norm,
    NormSquared,
    /// Frobenius inner product summed by columns.
    InnerProduct,
    /// Frobenius inner product summed in flat array order.
    DoubleDot,
    /// Ties select the last column. A zero matrix cannot be normalized.
    LargestColumnNormalized,
    /// Off-diagonal entries of the skew matrix without sign flips.
    SkewSymmetricAlt,
    /// Left vector supplies the diagonal of the left matrix.
    DiagonalMultiply,
    /// A = U diag(sigma) Vᵀ. Returns U, sigma, V in 9 + 3 + 9 doubles.
    /// Both frames are proper rotations. Singular values descend by magnitude,
    /// with the last signed for reflections. Tied subspaces are nonunique.
    Svd,
    /// A = R S. Returns 9 + 9 doubles, a proper rotation and a symmetric
    /// stretch. Reflections give a negative stretch along the last SVD axis.
    Polar,
}

impl Operation {
    pub const ALL: [Self; 27] = {
        use Operation::*;
        [
            Multiply,
            TransposeMultiply,
            MultiplyTranspose,
            MultiplyVector,
            Transpose,
            NormalEquations,
            OuterProduct,
            SkewSymmetric,
            Add,
            Subtract,
            Scale,
            Abs,
            Determinant,
            Trace,
            Adjoint,
            AdjointTranspose,
            Inverse,
            InverseTranspose,
            Norm,
            NormSquared,
            InnerProduct,
            DoubleDot,
            LargestColumnNormalized,
            SkewSymmetricAlt,
            DiagonalMultiply,
            Svd,
            Polar,
        ]
    };

    /// Numbers of doubles per left, right and output record. Unary operations
    /// take an empty right slice. Scale takes one scalar per matrix.
    pub const fn widths(self) -> (usize, usize, usize) {
        use Operation::*;
        match self {
            Multiply | TransposeMultiply | MultiplyTranspose | Add | Subtract => (9, 9, 9),
            MultiplyVector => (9, 3, 3),
            Transpose | Abs | Adjoint | AdjointTranspose | Inverse | InverseTranspose => (9, 0, 9),
            NormalEquations => (9, 0, 6),
            OuterProduct => (3, 3, 9),
            SkewSymmetric | SkewSymmetricAlt => (3, 0, 9),
            Scale => (9, 1, 9),
            Determinant | Trace | Norm | NormSquared => (9, 0, 1),
            InnerProduct | DoubleDot => (9, 9, 1),
            LargestColumnNormalized => (9, 0, 3),
            DiagonalMultiply => (3, 9, 9),
            Svd => (9, 0, 21),
            Polar => (9, 0, 18),
        }
    }

    /// Evaluate a batch using up to eight CPU workers for large inputs on
    /// native platforms, falling back to the calling thread when unavailable.
    /// Returns None on invalid lengths, allocation failure or nonfinite data.
    pub fn apply(self, left: &[f64], right: &[f64]) -> Option<Vec<f64>> {
        self.run_batch(None, left, right)
    }

    /// Apply with a caller-selected worker limit. The implementation still
    /// avoids dispatching threads for small batches.
    pub fn apply_with_team(
        self,
        team: crate::parallel::ThreadTeam,
        left: &[f64],
        right: &[f64],
    ) -> Option<Vec<f64>> {
        self.run_batch(Some(team), left, right)
    }

    fn run_batch(
        self,
        team: Option<crate::parallel::ThreadTeam>,
        left: &[f64],
        right: &[f64],
    ) -> Option<Vec<f64>> {
        let mut result = self.output(left, right)?;
        #[cfg(target_family = "wasm")]
        let _ = team;
        #[cfg(not(target_family = "wasm"))]
        {
            let count = left.len() / self.widths().0;
            if count >= 2048 {
                let workers = team.unwrap_or_default().max_threads().min(count / 1024);
                if workers > 1 && self.parallel(workers, left, right, &mut result) {
                    return finite(result);
                }
            }
        }
        self.run(left, right, &mut result);
        finite(result)
    }

    /// Use only the calling thread, for example inside an existing worker pool.
    pub fn apply_serial(self, left: &[f64], right: &[f64]) -> Option<Vec<f64>> {
        let mut result = self.output(left, right)?;
        self.run(left, right, &mut result);
        finite(result)
    }

    fn output(self, left: &[f64], right: &[f64]) -> Option<Vec<f64>> {
        let (a, b, c) = self.widths();
        let count = left.len() / a;
        if !left.len().is_multiple_of(a)
            || count.checked_mul(b)? != right.len()
            || !left.iter().chain(right).all(|v| v.is_finite())
        {
            return None;
        }
        let mut result = Vec::new();
        let len = count.checked_mul(c)?;
        result.try_reserve_exact(len).ok()?;
        result.resize(len, 0.);
        Some(result)
    }

    #[cfg(not(target_family = "wasm"))]
    fn parallel(self, workers: usize, left: &[f64], right: &[f64], out: &mut [f64]) -> bool {
        let (a, b, c) = self.widths();
        let block = (left.len() / a).div_ceil(workers);
        std::thread::scope(|scope| {
            let (first, rest) = out.split_at_mut(block * c);
            for (i, chunk) in rest.chunks_mut(block * c).enumerate() {
                let start = block * (i + 1);
                let end = start + chunk.len() / c;
                let x = &left[start * a..end * a];
                let y = &right[start * b..end * b];
                // A failed spawn still joins earlier workers at scope exit.
                // The caller then overwrites all results on the current thread.
                if std::thread::Builder::new()
                    .spawn_scoped(scope, move || self.run(x, y, chunk))
                    .is_err()
                {
                    return false;
                }
            }
            self.run(&left[..block * a], &right[..block * b], first);
            true
        })
    }

    // Dispatch once per chunk. Fixed-size records allow the compiler to
    // vectorize independent entries without requiring unsafe loads or padding.
    fn run(self, x: &[f64], y: &[f64], out: &mut [f64]) {
        use Operation::*;
        match self {
            Multiply => binary(x, y, out, multiply),
            TransposeMultiply => binary(x, y, out, |a, b| multiply(&transpose(a), b)),
            MultiplyTranspose => binary(x, y, out, |a, b| multiply(a, &transpose(b))),
            MultiplyVector => binary(x, y, out, multiply_vector),
            Transpose => unary(x, out, transpose),
            NormalEquations => unary(x, out, |a: &Matrix| {
                let [u, v, w] = columns(a);
                [
                    dot(u, u),
                    dot(u, v),
                    dot(u, w),
                    dot(v, v),
                    dot(v, w),
                    dot(w, w),
                ]
            }),
            OuterProduct => binary(x, y, out, |a: &Vector, b: &Vector| {
                matrix(|i| a[i % 3] * b[i / 3])
            }),
            SkewSymmetric => unary(x, out, |&[x, y, z]| [0., z, -y, -z, 0., x, y, -x, 0.]),
            Add => binary(x, y, out, |a: &Matrix, b: &Matrix| matrix(|i| a[i] + b[i])),
            Subtract => binary(x, y, out, |a: &Matrix, b: &Matrix| matrix(|i| a[i] - b[i])),
            Scale => binary(x, y, out, |a: &Matrix, &[s]| a.map(|v| v * s)),
            Abs => unary(x, out, |a: &Matrix| a.map(f64::abs)),
            Determinant => unary(x, out, |a| [determinant(a)]),
            Trace => unary(x, out, |a: &Matrix| [a[0] + a[4] + a[8]]),
            Adjoint => unary(x, out, adjoint),
            AdjointTranspose => unary(x, out, |a| transpose(&adjoint(a))),
            Inverse => unary(x, out, inverse),
            InverseTranspose => unary(x, out, |a| transpose(&inverse(a))),
            Norm => unary(x, out, |a| [norm_squared(a).sqrt()]),
            NormSquared => unary(x, out, |a| [norm_squared(a)]),
            InnerProduct => binary(x, y, out, |a, b| {
                let [u, v, w] = columns(a);
                let [p, q, r] = columns(b);
                [dot(u, p) + dot(v, q) + dot(w, r)]
            }),
            DoubleDot => binary(x, y, out, |a: &Matrix, b: &Matrix| {
                [a.iter().zip(b).map(|(x, y)| x * y).sum()]
            }),
            LargestColumnNormalized => unary(x, out, largest),
            SkewSymmetricAlt => unary(x, out, |&[x, y, z]| [0., z, y, z, 0., x, y, x, 0.]),
            Svd => unary(x, out, decomposition::svd),
            Polar => unary(x, out, decomposition::polar),
            DiagonalMultiply => binary(x, y, out, |a: &Vector, b: &Matrix| {
                matrix(|i| a[i % 3] * b[i])
            }),
        }
    }
}

fn finite(result: Vec<f64>) -> Option<Vec<f64>> {
    result.iter().all(|x| x.is_finite()).then_some(result)
}

fn unary<const A: usize, const C: usize>(
    x: &[f64],
    out: &mut [f64],
    f: impl Fn(&[f64; A]) -> [f64; C],
) {
    for (dst, a) in out
        .as_chunks_mut::<C>()
        .0
        .iter_mut()
        .zip(x.as_chunks::<A>().0)
    {
        *dst = f(a);
    }
}

fn binary<const A: usize, const B: usize, const C: usize>(
    x: &[f64],
    y: &[f64],
    out: &mut [f64],
    f: impl Fn(&[f64; A], &[f64; B]) -> [f64; C],
) {
    for ((dst, a), b) in out
        .as_chunks_mut::<C>()
        .0
        .iter_mut()
        .zip(x.as_chunks::<A>().0)
        .zip(y.as_chunks::<B>().0)
    {
        *dst = f(a, b);
    }
}

fn matrix(f: impl Fn(usize) -> f64) -> Matrix {
    std::array::from_fn(f)
}
fn columns(&[a, b, c, d, e, f, g, h, i]: &Matrix) -> [Vector; 3] {
    [[a, b, c], [d, e, f], [g, h, i]]
}
fn dot(a: Vector, b: Vector) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn transpose(&[a, b, c, d, e, f, g, h, i]: &Matrix) -> Matrix {
    [a, d, g, b, e, h, c, f, i]
}
fn multiply_vector(a: &Matrix, &[x, y, z]: &Vector) -> Vector {
    std::array::from_fn(|i| a[i] * x + a[i + 3] * y + a[i + 6] * z)
}
fn multiply(a: &Matrix, b: &Matrix) -> Matrix {
    let [[p, q, r], [s, t, u], [v, w, x]] = columns(b).map(|col| multiply_vector(a, &col));
    [p, q, r, s, t, u, v, w, x]
}

fn determinant(&[a, b, c, d, e, f, g, h, i]: &Matrix) -> f64 {
    a * (e * i - h * f) - d * (b * i - h * c) + g * (b * f - e * c)
}

fn adjoint(&[a, b, c, d, e, f, g, h, i]: &Matrix) -> Matrix {
    [
        e * i - h * f,
        h * c - b * i,
        b * f - e * c,
        g * f - d * i,
        a * i - g * c,
        d * c - a * f,
        d * h - g * e,
        g * b - a * h,
        a * e - d * b,
    ]
}

fn inverse(a: &Matrix) -> Matrix {
    let det = determinant(a);
    if !det.is_finite() {
        return [f64::NAN; 9];
    }
    if det <= 0. {
        return [0.; 9];
    }
    let scale = det.recip();
    adjoint(a).map(|x| x * scale)
}

fn norm_squared(a: &Matrix) -> f64 {
    let [x, y, z] = columns(&transpose(a));
    dot(x, x) + dot(y, y) + dot(z, z)
}

fn largest(a: &Matrix) -> Vector {
    let cols = columns(a);
    let length = cols.map(|col| dot(col, col));
    let mut i = 0;
    for j in [1, 2] {
        if length[j] >= length[i] {
            i = j;
        }
    }
    let n = length[i].sqrt();
    if !n.is_finite() || n == 0. {
        return [f64::NAN; 3];
    }
    cols[i].map(|v| v / n)
}
