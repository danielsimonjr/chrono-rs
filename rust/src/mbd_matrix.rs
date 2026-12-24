// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Fixed-size operators from `ChMatrix33.h` and `ChMatrixMBD.h`.
//! Quaternion columns are ordered WXYZ. Multibody operators accept rates
//! and general coefficients. Rotation constructors require unit inputs
//! unless explicitly named raw.

use crate::math::{Quat, Vec3};
use core::ops::Mul;

/// A row-major matrix with dimensions checked at compile time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix<const R: usize, const C: usize>(pub [[f64; C]; R]);

pub type Matrix33 = Matrix<3, 3>;
pub type Matrix34 = Matrix<3, 4>;
/// Logical rows of Chrono's `ChMatrix43`. Its native Eigen memory layout
/// is column-major. See `Matrix43::from_column_major` for buffer exchange.
pub type Matrix43 = Matrix<4, 3>;
pub type Matrix44 = Matrix<4, 4>;

impl<const R: usize, const C: usize> Matrix<R, C> {
    #[must_use]
    pub fn transpose(self) -> Matrix<C, R> {
        Matrix(std::array::from_fn(|j| self.0.map(|row| row[j])))
    }

    /// Apply the matrix to a column vector.
    pub fn apply(self, rhs: [f64; C]) -> [f64; R] {
        self.0.map(|row| dot(row, rhs))
    }
}

fn dot<const N: usize>(a: [f64; N], b: [f64; N]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

impl<const R: usize, const K: usize, const C: usize> Mul<Matrix<K, C>> for Matrix<R, K> {
    type Output = Matrix<R, C>;

    fn mul(self, rhs: Matrix<K, C>) -> Self::Output {
        let columns = rhs.transpose().0;
        Matrix(self.0.map(|row| columns.map(|column| dot(row, column))))
    }
}

impl Matrix33 {
    /// ChMatrix33::SelfAdjointEigenSolve reads the lower triangle. Returns
    /// ascending eigenvalues and orthonormal right-handed eigenvectors as
    /// columns. Signs and bases in repeated eigenspaces are not unique.
    /// All entries must be finite, but the upper triangle need not match.
    /// For symmetry checking use `crate::eigen3::symmetric_eigen` directly.
    pub fn self_adjoint_eigen(self) -> Option<([f64; 3], Self)> {
        if !self.0.as_flattened().iter().all(|x| x.is_finite()) {
            return None;
        }
        let [[a, _, _], [b, c, _], [d, e, f]] = self.0;
        let (values, vectors) = crate::eigen3::symmetric_eigen([[a, b, d], [b, c, e], [d, e, f]])?;
        Some((values, Self(vectors)))
    }

    /// Isotropic scaling, corresponding to the scalar constructor.
    pub fn scale(value: f64) -> Self {
        Self::diagonal(Vec3::new(value, value, value))
    }

    pub fn diagonal(diag: Vec3) -> Self {
        Self::symmetric(diag, Vec3::ZERO)
    }

    /// Construct a symmetric tensor. Off-diagonal entries are the actual
    /// signed matrix coefficients in XY, XZ, YZ order.
    pub fn symmetric(diag: Vec3, off_diag: Vec3) -> Self {
        let Vec3 {
            x: xy,
            y: xz,
            z: yz,
        } = off_diag;
        Matrix([[diag.x, xy, xz], [xy, diag.y, yz], [xz, yz, diag.z]])
    }

    /// Outer product `a * b^T`, as in Chrono's `TensorProduct`.
    pub fn tensor_product(a: Vec3, b: Vec3) -> Self {
        Self::from_columns(a * b.x, a * b.y, a * b.z)
    }

    /// Preserve column lengths and directions, even for nonorthogonal axes.
    pub fn from_columns(x: Vec3, y: Vec3, z: Vec3) -> Self {
        Matrix([[x.x, y.x, z.x], [x.y, y.y, z.y], [x.z, y.z, z.z]])
    }

    /// Return the three column vectors, as in GetAxisX, GetAxisY and GetAxisZ.
    pub fn columns(self) -> [Vec3; 3] {
        self.transpose().0.map(|[x, y, z]| Vec3::new(x, y, z))
    }
}

impl Mul<Vec3> for Matrix33 {
    type Output = Vec3;

    fn mul(self, v: Vec3) -> Vec3 {
        let [x, y, z] = self.apply([v.x, v.y, v.z]);
        Vec3::new(x, y, z)
    }
}

impl Mul<Quat> for Matrix34 {
    type Output = Vec3;

    fn mul(self, q: Quat) -> Vec3 {
        let [x, y, z] = self.apply([q.w, q.x, q.y, q.z]);
        Vec3::new(x, y, z)
    }
}

impl Matrix43 {
    /// Read twelve values from `ChMatrix43::data()`, one column at a time.
    /// Unlike its 3×4 and 4×4 counterparts, this alias uses Eigen::ColMajor.
    pub fn from_column_major(data: [f64; 12]) -> Self {
        Matrix(std::array::from_fn(|i| {
            std::array::from_fn(|j| data[crate::matrix::column_index(i, j, 4)])
        }))
    }

    /// Write the same coefficient order as `ChMatrix43::data()`.
    pub fn to_column_major(self) -> [f64; 12] {
        std::array::from_fn(|k| self.0[k % 4][k / 4])
    }
}

impl Mul<Vec3> for Matrix43 {
    type Output = Quat;

    fn mul(self, v: Vec3) -> Quat {
        let [w, x, y, z] = self.apply([v.x, v.y, v.z]);
        Quat::new(w, x, y, z)
    }
}

impl Mul<Quat> for Matrix44 {
    type Output = Quat;

    fn mul(self, q: Quat) -> Quat {
        let [w, x, y, z] = self.apply([q.w, q.x, q.y, q.z]);
        Quat::new(w, x, y, z)
    }
}

/// Vector part of left multiplication. For a unit quaternion,
/// `fp(q) * fm(q).transpose()` is the active rotation matrix.
pub fn fp(Quat { w, x, y, z }: Quat) -> Matrix34 {
    Matrix([[x, w, -z, y], [y, z, w, -x], [z, -y, x, w]])
}

/// Vector part of right multiplication.
pub fn fm(Quat { w, x, y, z }: Quat) -> Matrix34 {
    Matrix([[x, w, z, -y], [y, -z, w, x], [z, y, -x, w]])
}

fn twice(q: Quat) -> Quat {
    Quat::new(2. * q.w, 2. * q.x, 2. * q.y, 2. * q.z)
}

/// Maps the quaternion derivative to local angular velocity.
pub fn gl(q: Quat) -> Matrix34 {
    fp(twice(q.conjugate()))
}

/// Maps the quaternion derivative to world angular velocity.
pub fn gw(q: Quat) -> Matrix34 {
    fm(twice(q.conjugate()))
}

/// Apply Gl without constructing its matrix.
pub fn gl_times_q(q: Quat, rate: Quat) -> Vec3 {
    // Match ChGlMatrix34's left-to-right accumulation. A Hamilton product
    // groups the last two terms, which can lose a residual on cancellation.
    let [w, x, y, z] = twice(q).components();
    let [a, b, c, d] = rate.components();
    Vec3::new(
        -x * a + w * b + z * c - y * d,
        -y * a - z * b + w * c + x * d,
        -z * a + y * b - x * c + w * d,
    )
}

/// Apply the transpose of Gl without constructing its matrix.
pub fn gl_t_times_v(q: Quat, v: Vec3) -> Quat {
    let [w, x, y, z] = twice(q).components();
    Quat::new(
        -x * v.x - y * v.y - z * v.z,
        w * v.x - z * v.y + y * v.z,
        z * v.x + w * v.y - x * v.z,
        -y * v.x + x * v.y + w * v.z,
    )
}

/// Cross-product matrix satisfying `star33(a) * b == a.cross(b)`.
pub fn star33(Vec3 { x, y, z }: Vec3) -> Matrix33 {
    Matrix([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
}

/// Matrix mapping c to a × (b × c).
pub fn double_star33(a: Vec3, b: Vec3) -> Matrix33 {
    // ChStarMatrix33(a,b) omits the structural zero products. Expanding
    // the full matrix product would change signs on some zero entries.
    Matrix([
        [-a.y * b.y - a.z * b.z, a.y * b.x, a.z * b.x],
        [a.x * b.y, -a.z * b.z - a.x * b.x, a.z * b.y],
        [a.x * b.z, a.y * b.z, -a.x * b.x - a.y * b.y],
    ])
}

/// The product of a 3 × 3 matrix and a 3 × N matrix as the compiled Eigen
/// lazy product of ChLinkLock::UpdateState sums each coefficient:
/// a0 b0 + (a1 b1 + a2 b2).
pub fn eigen_mul<const N: usize>(a: Matrix33, b: Matrix<3, N>) -> Matrix<3, N> {
    let cols = b.transpose().0;
    Matrix(a.0.map(|r| cols.map(|c| r[0] * c[0] + (r[1] * c[1] + r[2] * c[2]))))
}

/// [`eigen_mul`] as the compiled Eigen product evaluates the second term of
/// a sum of products in ChLinkLock::UpdateState: rows 0 and 1 in packets,
/// summed in column order (a0 b0 + a1 b1) + a2 b2, and row 2 with the
/// scalar rule of [`eigen_mul`].
pub fn eigen_mul_packed<const N: usize>(a: Matrix33, b: Matrix<3, N>) -> Matrix<3, N> {
    let cols = b.transpose().0;
    let mut out = eigen_mul(a, b);
    for (i, r) in a.0.iter().enumerate().take(2) {
        out.0[i] = cols.map(|c| (r[0] * c[0] + r[1] * c[1]) + r[2] * c[2]);
    }
    out
}

/// The product of two 4 × 4 matrices with the pairwise reduction of the
/// compiled Eigen product of ChLinkLock::UpdateState:
/// (a0 b0 + a1 b1) + (a2 b2 + a3 b3).
pub fn eigen_mul44(a: Matrix44, b: Matrix44) -> Matrix44 {
    let cols = b.transpose().0;
    Matrix(a.0.map(|r| cols.map(|c| (r[0] * c[0] + r[1] * c[1]) + (r[2] * c[2] + r[3] * c[3]))))
}

/// Left quaternion multiplication, with scalar component first.
pub fn star44(q: Quat) -> Matrix44 {
    let [x, y, z] = fp(q).0;
    Matrix([[q.w, -q.x, -q.y, -q.z], x, y, z])
}

impl Matrix44 {
    /// Flip the off-diagonal signs in the lower-right 3×3 block. For
    /// `star44(q)` this gives right multiplication by q.
    #[must_use]
    pub fn semi_transpose(mut self) -> Self {
        for (i, row) in self.0.iter_mut().enumerate().skip(1) {
            for (j, v) in row.iter_mut().enumerate().skip(1) {
                if i != j {
                    *v = -*v;
                }
            }
        }
        self
    }

    /// Negate the final three columns to act on the conjugate quaternion.
    #[must_use]
    pub fn semi_negate(mut self) -> Self {
        for row in &mut self.0 {
            for v in &mut row[1..] {
                *v = -*v;
            }
        }
        self
    }
}
