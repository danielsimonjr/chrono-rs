// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Single-precision ChVector3, ChQuaternion and ChMatrix33. Retain the
//! operation order of the C++ float specializations, including normalization.
use super::{Quat, Vec3};
use core::ops::{Add, Mul, Sub};

/// Three Cartesian components. Conversion from Vec3 rounds each component.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3f(pub [f32; 3]);

/// Scalar-first quaternion. Rotation methods assume a unit quaternion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quatf(pub [f32; 4]);

/// A row-major 3 by 3 matrix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3f(pub [[f32; 3]; 3]);

impl From<Vec3> for Vec3f {
    fn from(v: Vec3) -> Self {
        Self([v.x as f32, v.y as f32, v.z as f32])
    }
}
impl From<Vec3f> for Vec3 {
    fn from(v: Vec3f) -> Self {
        let [x, y, z] = v.0.map(f64::from);
        Self::new(x, y, z)
    }
}
impl From<Quat> for Quatf {
    fn from(q: Quat) -> Self {
        Self([q.w as f32, q.x as f32, q.y as f32, q.z as f32])
    }
}
impl From<Quatf> for Quat {
    fn from(q: Quatf) -> Self {
        let [w, x, y, z] = q.0.map(f64::from);
        Self::new(w, x, y, z)
    }
}

fn normalize<const N: usize>(components: &mut [f32; N], length: f32) -> bool {
    if length < f32::MIN_POSITIVE {
        components.fill(0.);
        components[0] = 1.;
        false
    } else {
        let inverse = length.recip();
        for v in components {
            *v *= inverse;
        }
        true
    }
}

impl Vec3f {
    pub fn dot(self, rhs: Self) -> f32 {
        let [x, y, z] = self.0;
        let [a, b, c] = rhs.0;
        x * a + y * b + z * c
    }
    pub fn cross(self, rhs: Self) -> Self {
        let [x, y, z] = self.0;
        let [a, b, c] = rhs.0;
        Self([y * c - z * b, z * a - x * c, x * b - y * a])
    }
    pub fn norm(self) -> f32 {
        self.dot(self).sqrt()
    }
    /// Normalize in place. A length below the minimum positive normal
    /// float resets to the X axis and returns false.
    pub fn normalize(&mut self) -> bool {
        let length = self.norm();
        normalize(&mut self.0, length)
    }
}

impl Add for Vec3f {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] + rhs.0[i]))
    }
}
impl Sub for Vec3f {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self(core::array::from_fn(|i| self.0[i] - rhs.0[i]))
    }
}

impl Quatf {
    pub const IDENTITY: Self = Self([1., 0., 0., 0.]);
    pub fn dot(self, rhs: Self) -> f32 {
        let [w, x, y, z] = self.0;
        let [s, a, b, c] = rhs.0;
        w * s + x * a + y * b + z * c
    }
    pub fn norm(self) -> f32 {
        self.dot(self).sqrt()
    }
    /// A length below the minimum positive normal float resets to identity.
    pub fn normalize(&mut self) -> bool {
        let length = self.norm();
        normalize(&mut self.0, length)
    }
    pub fn rotate(self, v: Vec3f) -> Vec3f {
        Mat3f::from(self) * v
    }
    pub fn rotate_back(self, v: Vec3f) -> Vec3f {
        Mat3f::from(self).transpose() * v
    }
}

impl Mul for Quatf {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        let [w, x, y, z] = self.0;
        let [s, a, b, c] = rhs.0;
        Self([
            w * s - x * a - y * b - z * c,
            w * a + x * s - z * b + y * c,
            w * b + y * s + z * a - x * c,
            w * c + z * s - y * a + x * b,
        ])
    }
}

impl From<Quatf> for Mat3f {
    fn from(q: Quatf) -> Self {
        let [w, x, y, z] = q.0;
        Self([
            [
                (w * w + x * x) * 2. - 1.,
                (x * y - w * z) * 2.,
                (x * z + w * y) * 2.,
            ],
            [
                (x * y + w * z) * 2.,
                (w * w + y * y) * 2. - 1.,
                (y * z - w * x) * 2.,
            ],
            [
                (x * z - w * y) * 2.,
                (y * z + w * x) * 2.,
                (w * w + z * z) * 2. - 1.,
            ],
        ])
    }
}
impl Mat3f {
    pub fn transpose(self) -> Self {
        Self(core::array::from_fn(|i| {
            core::array::from_fn(|j| self.0[j][i])
        }))
    }
}
impl Mul<Vec3f> for Mat3f {
    type Output = Vec3f;
    fn mul(self, rhs: Vec3f) -> Vec3f {
        Vec3f(self.0.map(|row| Vec3f(row).dot(rhs)))
    }
}
