// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChCoordsys transformations without implicit quaternion normalization.
use super::{Frame, Quat, Vec3, Wrench};
use crate::{
    mbd_matrix::{Matrix, Matrix33},
    rotation::raw_quat_matrix,
};
use core::ops::Mul;

/// Seven raw coefficients, ordered XYZ and WXYZ. Unlike `Frame::new`,
/// construction and composition preserve zero and non-unit rotations.
/// Inverse transformations are true inverses only for unit rotations.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coordsys {
    pub position: Vec3,
    pub rotation: Quat,
}

impl Coordsys {
    /// Chrono CSYSNORM (the default value).
    pub const IDENTITY: Self = Self::new(Vec3::ZERO, Quat::IDENTITY);
    /// Chrono CSYSNULL. The all-zero rotation is not the identity.
    pub const NULL: Self = Self::new(Vec3::ZERO, Quat::ZERO);

    pub const fn new(position: Vec3, rotation: Quat) -> Self {
        Self { position, rotation }
    }

    /// Construct from an angle in radians and a unit axis.
    pub fn from_angle_axis(position: Vec3, angle: f64, axis: Vec3) -> Option<Self> {
        if !position.is_finite()
            || !angle.is_finite()
            || !axis.is_finite()
            || (axis.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        let (s, c) = (angle * 0.5).sin_cos();
        Some(Self::new(position, Quat::from_scalar_vector(c, axis * s)))
    }

    /// Flat coordinate order used by the Chrono Eigen vector constructor.
    pub const fn from_components([x, y, z, w, i, j, k]: [f64; 7]) -> Self {
        Self::new(Vec3::new(x, y, z), Quat::new(w, i, j, k))
    }

    pub const fn components(self) -> [f64; 7] {
        let Vec3 { x, y, z } = self.position;
        let [w, i, j, k] = self.rotation.components();
        [x, y, z, w, i, j, k]
    }

    /// Return a frame only if this already describes a finite rigid pose.
    pub fn to_frame(self) -> Option<Frame> {
        (self.position.is_finite() && (self.rotation.norm() - 1.).abs() <= 1e-10).then_some(Frame {
            position: self.position,
            rotation: self.rotation,
        })
    }

    /// ChCoordsys::Force2D clears Z and the quaternion X and Y entries.
    /// This does not renormalize the remaining W and Z coefficients.
    #[must_use]
    pub fn force_2d(self) -> Self {
        Self::new(
            Vec3::new(self.position.x, self.position.y, 0.),
            Quat::new(self.rotation.w, 0., 0., self.rotation.z),
        )
    }

    /// All seven components must satisfy the inequality.
    pub fn all_less_equal(self, other: Self) -> bool {
        self.position.x <= other.position.x
            && self.position.y <= other.position.y
            && self.position.z <= other.position.z
            && self.rotation.all_less_equal(other.rotation)
    }

    /// Strict componentwise tolerance including the quaternion sign.
    pub fn equals_within(self, other: Self, tolerance: f64) -> bool {
        self.components()
            .into_iter()
            .zip(other.components())
            .all(|(a, b)| (a - b).abs() < tolerance)
    }

    fn coefficients(self) -> Matrix33 {
        Matrix(raw_quat_matrix(self.rotation))
    }

    pub fn transform_point(self, local: Vec3) -> Vec3 {
        self.position + self.transform_direction(local)
    }

    pub fn inverse_transform_point(self, parent: Vec3) -> Vec3 {
        self.inverse_transform_direction(parent - self.position)
    }

    pub fn transform_direction(self, local: Vec3) -> Vec3 {
        self.coefficients() * local
    }

    pub fn inverse_transform_direction(self, parent: Vec3) -> Vec3 {
        self.coefficients().transpose() * parent
    }

    pub fn transform_wrench(self, local: Wrench) -> Wrench {
        let matrix = self.coefficients();
        local.transformed(self.position, |v| matrix * v)
    }

    pub fn inverse_transform_wrench(self, parent: Wrench) -> Wrench {
        let back = self.coefficients().transpose();
        parent.transformed(back * (-self.position), |v| back * v)
    }

    /// ChCoordsys::TransformParentToLocal uses the conjugate even for
    /// non-unit coefficients. No inverse-length correction is applied.
    #[must_use]
    pub fn inverse_transform_coordsys(self, parent: Self) -> Self {
        Self::new(
            self.inverse_transform_point(parent.position),
            self.rotation.conjugate() * parent.rotation,
        )
    }

    /// Apply this transform first and the outer transform second.
    #[must_use]
    pub fn then(self, outer: Self) -> Self {
        outer * self
    }

    /// Compose two rigid poses, rejecting non-unit input to the Frame path.
    pub fn transform_frame(self, local: Frame) -> Option<Frame> {
        let a = self.to_frame()?;
        let b = Self::from(local).to_frame()?;
        let result = a * b;
        result.position.is_finite().then_some(result)
    }

    #[must_use]
    pub fn translated(self, offset: Vec3) -> Self {
        Self {
            position: self.position + offset,
            ..self
        }
    }

    /// Rotate both position and orientation around the parent origin.
    #[must_use]
    pub fn rotated(self, q: Quat) -> Self {
        Self::new(
            Matrix(raw_quat_matrix(q)) * self.position,
            q * self.rotation,
        )
    }
}

impl From<Frame> for Coordsys {
    fn from(frame: Frame) -> Self {
        Self::new(frame.position, frame.rotation)
    }
}

impl Mul for Coordsys {
    type Output = Self;
    fn mul(self, local: Self) -> Self {
        Self::new(
            self.transform_point(local.position),
            self.rotation * local.rotation,
        )
    }
}

impl Mul<Coordsys> for Frame {
    type Output = Coordsys;
    fn mul(self, local: Coordsys) -> Coordsys {
        Coordsys::from(self) * local
    }
}

impl Mul<Vec3> for Coordsys {
    type Output = Vec3;
    fn mul(self, local: Vec3) -> Vec3 {
        self.transform_point(local)
    }
}

impl Mul<Coordsys> for Vec3 {
    type Output = Coordsys;
    fn mul(self, local: Coordsys) -> Coordsys {
        local.translated(self)
    }
}

impl Mul<Quat> for Coordsys {
    type Output = Quat;
    fn mul(self, local: Quat) -> Quat {
        self.rotation * local
    }
}

impl Mul<Coordsys> for Quat {
    type Output = Coordsys;
    fn mul(self, local: Coordsys) -> Coordsys {
        local.rotated(self)
    }
}
