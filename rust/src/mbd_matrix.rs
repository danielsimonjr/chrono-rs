// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono's fixed-size multibody operators from `ChMatrixMBD.h`.
//! Quaternion columns are ordered WXYZ. Inputs may be quaternion rates
//! or general coefficients and are never normalized.

use crate::math::{Quat, Vec3};
use core::ops::Mul;

/// A row-major matrix with dimensions checked at compile time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix<const R: usize, const C: usize>(pub [[f64; C]; R]);

pub type Matrix33 = Matrix<3, 3>;
pub type Matrix34 = Matrix<3, 4>;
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
    (twice(q.conjugate()) * rate).vector()
}

/// Apply the transpose of Gl without constructing its matrix.
pub fn gl_t_times_v(q: Quat, v: Vec3) -> Quat {
    twice(q) * Quat::new(0., v.x, v.y, v.z)
}

/// Cross-product matrix satisfying `star33(a) * b == a.cross(b)`.
pub fn star33(Vec3 { x, y, z }: Vec3) -> Matrix33 {
    Matrix([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
}

/// Matrix mapping c to a × (b × c).
pub fn double_star33(a: Vec3, b: Vec3) -> Matrix33 {
    star33(a) * star33(b)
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
