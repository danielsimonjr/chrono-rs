// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Additional value operations and direct conversions from ChQuaternion.h.

use crate::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix33,
    rotation_spline::{from_rot_vec, rot_vec},
};
use std::{
    f64::consts::{PI, TAU},
    ops::{Add, AddAssign, Div, DivAssign, Mul, MulAssign, Neg, Sub, SubAssign},
};

// ChQuaternion.cpp uses the reciprocal of the rounded square root.
// FRAC_1_SQRT_2 differs by one bit in the last place.
const K: f64 = 1. / std::f64::consts::SQRT_2;

impl Quat {
    /// Chrono's QNULL. Quat::default() remains the identity rotation.
    pub const ZERO: Self = Self::new(0., 0., 0., 0.);

    pub const ROTATE_Y_TO_X: Self = Self::new(K, 0.0, 0.0, -K);
    pub const ROTATE_Y_TO_Z: Self = Self::new(K, K, 0.0, 0.0);
    pub const ROTATE_X_TO_Y: Self = Self::new(K, 0.0, 0.0, K);
    pub const ROTATE_X_TO_Z: Self = Self::new(K, 0.0, -K, 0.0);
    pub const ROTATE_Z_TO_Y: Self = Self::new(K, -K, 0.0, 0.0);
    pub const ROTATE_Z_TO_X: Self = Self::new(K, 0.0, K, 0.0);
    pub const FLIP_AROUND_X: Self = Self::new(0.0, 1.0, 0.0, 0.0);
    pub const FLIP_AROUND_Y: Self = Self::new(0.0, 0.0, 1.0, 0.0);
    pub const FLIP_AROUND_Z: Self = Self::new(0.0, 0.0, 0.0, 1.0);

    pub const fn from_scalar_vector(scalar: f64, vector: Vec3) -> Self {
        Self::new(scalar, vector.x, vector.y, vector.z)
    }

    /// WXYZ components without normalization or sign changes.
    pub const fn components(self) -> [f64; 4] {
        [self.w, self.x, self.y, self.z]
    }

    pub fn dot(self, other: Self) -> f64 {
        self.w * other.w + self.x * other.x + self.y * other.y + self.z * other.z
    }

    pub fn norm_squared(self) -> f64 {
        self.dot(self)
    }

    pub fn norm_inf(self) -> f64 {
        self.w
            .abs()
            .max(self.x.abs())
            .max(self.y.abs())
            .max(self.z.abs())
    }

    /// Chrono's tolerance test is strict on every component, including sign.
    pub fn equals_within(self, other: Self, tolerance: f64) -> bool {
        self.components()
            .into_iter()
            .zip(other.components())
            .all(|(x, y)| (x - y).abs() < tolerance)
    }

    /// True when each coefficient is strictly less than its counterpart.
    pub fn all_less(self, other: Self) -> bool {
        self.components()
            .into_iter()
            .zip(other.components())
            .all(|(x, y)| x < y)
    }

    /// True when each coefficient is less than or equal to its counterpart.
    pub fn all_less_equal(self, other: Self) -> bool {
        self.components()
            .into_iter()
            .zip(other.components())
            .all(|(x, y)| x <= y)
    }

    /// Apply this rotation first and the next one second (Chrono's `a >> b`).
    #[must_use]
    pub fn then(self, next: Self) -> Self {
        next * self
    }

    /// Chrono's quaternion division is componentwise. A zero divisor
    /// component or nonfinite input or result gives None.
    pub fn component_div(self, other: Self) -> Option<Self> {
        let q = Self::new(
            self.w / other.w,
            self.x / other.x,
            self.y / other.y,
            self.z / other.z,
        );
        (other.is_finite() && q.is_finite()).then_some(q)
    }

    /// Multiplicative inverse. Scale first so the squared norm of a very
    /// large or very small quaternion need not be representable.
    pub fn inverse(self) -> Option<Self> {
        let scale = self.norm_inf();
        if scale == 0. || !self.is_finite() {
            return None;
        }
        let q = self / scale;
        let inv = q.conjugate() / q.norm_squared() / scale;
        inv.is_finite().then_some(inv)
    }

    fn unit(self) -> bool {
        self.is_finite() && (self.norm() - 1.).abs() <= 1e-10
    }

    /// Parent directions of the three local axes from a unit rotation.
    pub fn axes(self) -> Option<[Vec3; 3]> {
        Some(Matrix33::from_quaternion(self)?.columns())
    }

    /// Apply the inverse of this unit rotation to a direction.
    pub fn rotate_back(self, direction: Vec3) -> Vec3 {
        self.conjugate().rotate(direction)
    }

    /// Rotation vector in radians. Retains rotations over pi when w < 0.
    /// At either scalar pole Chrono approximates the vector as 2 Im(q).
    pub fn rotation_vector(self) -> Option<Vec3> {
        self.unit().then(|| rot_vec(self))
    }

    pub fn from_rotation_vector(v: Vec3) -> Option<Self> {
        v.norm_squared().is_finite().then(|| from_rot_vec(v))
    }

    /// Return the signed principal angle in `[-pi, pi]` and its unit axis.
    /// At either scalar pole the axis defaults to +X.
    pub fn angle_axis(self) -> Option<(f64, Vec3)> {
        if !self.unit() {
            return None;
        }
        let v = self.vector();
        let s = v.norm_squared().sqrt();
        if s == 0. {
            return Some((0., Vec3::X));
        }
        let mut angle = 2. * s.atan2(self.w);
        if angle > PI {
            angle -= TAU;
        }
        Some((angle, (v / s).normalized()))
    }

    /// Direct ChQuaternion Cardan XYZ constructor, in radians (roll, pitch, yaw).
    /// Unlike conversion through a matrix, preserves the half-angle sign.
    pub fn from_cardan_xyz(angles: Vec3) -> Option<Self> {
        if !angles.is_finite() {
            return None;
        }
        let (sr, cr) = crate::math::half_sin_cos(angles.x);
        let (sp, cp) = crate::math::half_sin_cos(angles.y);
        let (sy, cy) = crate::math::half_sin_cos(angles.z);
        Some(Self::new(
            cy * cr * cp + sy * sr * sp,
            cy * sr * cp - sy * cr * sp,
            cy * cr * sp + sy * sr * cp,
            sy * cr * cp - cy * sr * sp,
        ))
    }

    /// Direct ChQuaternion Cardan ZYX constructor (pitch, roll, yaw).
    pub fn from_cardan_zyx(angles: Vec3) -> Option<Self> {
        if !angles.is_finite() {
            return None;
        }
        let (sp, cp) = crate::math::half_sin_cos(angles.x);
        let (sr, cr) = crate::math::half_sin_cos(angles.y);
        let (sy, cy) = crate::math::half_sin_cos(angles.z);
        Some(Self::new(
            cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr,
        ))
    }

    // Preserve the distinct summation orders of Chrono's two getters at
    // gimbal lock. Permit a few ulps of roundoff at the asin endpoints.
    fn cardan(self, xyz: bool) -> Option<Vec3> {
        if !self.unit() {
            return None;
        }
        let Self { w, x, y, z } = self;
        let (ww, xx, yy, zz) = (w * w, x * x, y * y, z * z);
        // Both getters write the pitch as the negated arcsine of 2 (x z - w y), which
        // fixes the sign of a zero pitch: -asin(2 (x z - w y)) in XYZ and
        // asin(-2 (x z - y w)) in ZYX.
        let minus_sin = 2. * (x * z - w * y);
        if minus_sin.abs() > 1. + 8. * f64::EPSILON {
            return None;
        }
        let sine = minus_sin.clamp(-1., 1.);
        let roll_y = 2. * (y * z + w * x);
        let yaw_y = 2. * (x * y + z * w);
        Some(if xyz {
            Vec3::new(
                crate::math::cardan_atan2(roll_y, zz - yy - xx + ww),
                -crate::math::cardan_asin(sine),
                crate::math::cardan_atan2(yaw_y, xx + ww - zz - yy),
            )
        } else {
            Vec3::new(
                -sine.asin(),
                roll_y.atan2(-xx - yy + zz + ww),
                yaw_y.atan2(xx - yy - zz + ww),
            )
        })
    }

    /// Direct ChQuaternion roll, pitch, yaw using atan2 for the outer angles.
    pub fn cardan_xyz(self) -> Option<Vec3> {
        self.cardan(true)
    }
    /// Direct ChQuaternion pitch, roll, yaw using atan2 for the outer angles.
    pub fn cardan_zyx(self) -> Option<Vec3> {
        self.cardan(false)
    }
}

impl Neg for Quat {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.w, -self.x, -self.y, -self.z)
    }
}
impl Add for Quat {
    type Output = Self;
    fn add(self, b: Self) -> Self {
        Self::from_scalar_vector(self.w + b.w, self.vector() + b.vector())
    }
}
impl Sub for Quat {
    type Output = Self;
    fn sub(self, b: Self) -> Self {
        Self::from_scalar_vector(self.w - b.w, self.vector() - b.vector())
    }
}
impl Mul<f64> for Quat {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        Self::from_scalar_vector(self.w * s, self.vector() * s)
    }
}
impl Div<f64> for Quat {
    type Output = Self;
    fn div(self, s: f64) -> Self {
        Self::new(self.w / s, self.x / s, self.y / s, self.z / s)
    }
}
impl AddAssign for Quat {
    fn add_assign(&mut self, b: Self) {
        *self = *self + b;
    }
}
impl SubAssign for Quat {
    fn sub_assign(&mut self, b: Self) {
        *self = *self - b;
    }
}
impl MulAssign<f64> for Quat {
    fn mul_assign(&mut self, s: f64) {
        *self = *self * s;
    }
}
impl DivAssign<f64> for Quat {
    fn div_assign(&mut self, s: f64) {
        *self = *self / s;
    }
}

impl std::ops::Index<usize> for Quat {
    type Output = f64;
    fn index(&self, i: usize) -> &f64 {
        [&self.w, &self.x, &self.y, &self.z][i]
    }
}

impl std::ops::IndexMut<usize> for Quat {
    fn index_mut(&mut self, i: usize) -> &mut f64 {
        match i {
            0 => &mut self.w,
            1 => &mut self.x,
            2 => &mut self.y,
            3 => &mut self.z,
            _ => panic!("Quaternion component index {i} out of bounds"),
        }
    }
}
