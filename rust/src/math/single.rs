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

/// Little-endian bytes of consecutive parts, the layout of a GPU buffer.
pub fn f32_to_bytes(parts: impl IntoIterator<Item = impl AsRef<[f32]>>) -> Vec<u8> {
    let mut bytes = Vec::new();
    for part in parts {
        bytes.extend(part.as_ref().iter().flat_map(|v| v.to_le_bytes()));
    }
    bytes
}

/// Inverse of [f32_to_bytes]. Ignores an incomplete last value.
pub fn f32_from_bytes(bytes: &[u8]) -> Vec<f32> {
    let (values, _) = bytes.as_chunks();
    values.iter().map(|&b| f32::from_le_bytes(b)).collect()
}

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

/// Planar ChVector2 with float components.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2f(pub [f32; 2]);
impl From<super::Vec2> for Vec2f {
    fn from(v: super::Vec2) -> Self {
        Self([v.x as f32, v.y as f32])
    }
}
impl From<Vec2f> for super::Vec2 {
    fn from(v: Vec2f) -> Self {
        Self::new(v.0[0] as f64, v.0[1] as f64)
    }
}
impl Vec2f {
    pub fn dot(self, rhs: Self) -> f32 {
        self.0[0] * rhs.0[0] + self.0[1] * rhs.0[1]
    }
    pub fn norm(self) -> f32 {
        self.dot(self).sqrt()
    }
    pub fn normalize(&mut self) -> bool {
        let length = self.norm();
        normalize(&mut self.0, length)
    }
}
impl Add for Vec2f {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self([self.0[0] + rhs.0[0], self.0[1] + rhs.0[1]])
    }
}
impl Sub for Vec2f {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self([self.0[0] - rhs.0[0], self.0[1] - rhs.0[1]])
    }
}
impl Mul for Vec2f {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self([self.0[0] * rhs.0[0], self.0[1] * rhs.0[1]])
    }
}

/// Signed 32-bit coordinates and their nonzero-component masks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IntVector<const N: usize>(pub [i32; N]);
pub type Vec2i = IntVector<2>;
pub type Vec3i = IntVector<3>;
pub type Vec2b = [bool; 2];
pub type Vec3b = [bool; 3];

impl<const N: usize> IntVector<N> {
    pub fn mask(self) -> [bool; N] {
        self.0.map(|x| x != 0)
    }
}
impl Mul<Vec3i> for f64 {
    type Output = Vec3;
    fn mul(self, rhs: Vec3i) -> Vec3 {
        let [x, y, z] = rhs.0.map(f64::from);
        Vec3::new(self * x, self * y, self * z)
    }
}
impl core::ops::Neg for Vec3f {
    type Output = Self;
    fn neg(self) -> Self {
        Self(self.0.map(|x| -x))
    }
}
impl Quatf {
    pub fn conjugate(self) -> Self {
        let [w, x, y, z] = self.0;
        Self([w, -x, -y, -z])
    }
}

/// Single-precision force and moment about the current coordinate origin.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Wrenchf {
    pub force: Vec3f,
    pub torque: Vec3f,
}

/// A single-precision frame. The unit quaternion is supplied by the caller.
/// The rotation matrix is computed on demand, so there is no mutable cache.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Framef {
    pub position: Vec3f,
    pub rotation: Quatf,
}
/// Single-precision coordinates use the same seven coefficients as Framef.
pub type Coordsysf = Framef;

impl From<super::Coordsys> for Framef {
    fn from(c: super::Coordsys) -> Self {
        Self::new(c.position.into(), c.rotation.into())
    }
}
impl From<Framef> for super::Coordsys {
    fn from(c: Framef) -> Self {
        Self::new(c.position.into(), c.rotation.into())
    }
}
impl Default for Framef {
    fn default() -> Self {
        Self::IDENTITY
    }
}
impl Framef {
    pub const IDENTITY: Self = Self::new(Vec3f([0.; 3]), Quatf::IDENTITY);
    pub const fn new(position: Vec3f, rotation: Quatf) -> Self {
        Self { position, rotation }
    }
    pub fn from_components([x, y, z, w, i, j, k]: [f32; 7]) -> Self {
        Self::new(Vec3f([x, y, z]), Quatf([w, i, j, k]))
    }
    pub fn components(self) -> [f32; 7] {
        let [x, y, z] = self.position.0;
        let [w, i, j, k] = self.rotation.0;
        [x, y, z, w, i, j, k]
    }
    pub fn transform_direction(self, local: Vec3f) -> Vec3f {
        self.rotation.rotate(local)
    }
    pub fn inverse_transform_direction(self, parent: Vec3f) -> Vec3f {
        self.rotation.rotate_back(parent)
    }
    pub fn transform_point(self, local: Vec3f) -> Vec3f {
        self.position + self.transform_direction(local)
    }
    pub fn inverse_transform_point(self, parent: Vec3f) -> Vec3f {
        self.inverse_transform_direction(parent - self.position)
    }
    pub fn transform_wrench(self, local: Wrenchf) -> Wrenchf {
        let force = self.transform_direction(local.force);
        Wrenchf {
            force,
            torque: self.position.cross(force) + self.transform_direction(local.torque),
        }
    }
    pub fn inverse_transform_wrench(self, parent: Wrenchf) -> Wrenchf {
        let force = self.inverse_transform_direction(parent.force);
        let arm = self.inverse_transform_direction(-self.position);
        Wrenchf {
            force,
            torque: arm.cross(force) + self.inverse_transform_direction(parent.torque),
        }
    }
    pub fn inverse_transform_coordsys(self, parent: Coordsysf) -> Coordsysf {
        Self::new(
            self.inverse_transform_point(parent.position),
            self.rotation.conjugate() * parent.rotation,
        )
    }
    #[must_use]
    pub fn inverse(self) -> Self {
        Self::new(
            -self.inverse_transform_direction(self.position),
            self.rotation.conjugate(),
        )
    }
}
impl Mul for Framef {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        Self::new(
            self.transform_point(rhs.position),
            self.rotation * rhs.rotation,
        )
    }
}
