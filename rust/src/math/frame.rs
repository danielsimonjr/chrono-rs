// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Static ChFrame transformations. All rotations are active unit quaternions.
use super::{Frame, Quat, Vec3};
use crate::mbd_matrix::Matrix33;
use core::ops::Mul;

/// Force and its total moment about the origin of the expressing frame.
/// Both vectors use that frame's axes, as in Chrono's `ChWrench`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wrench {
    pub force: Vec3,
    pub torque: Vec3,
}

impl Wrench {
    // The arm must be expressed in the destination axes.
    pub(super) fn transformed(self, arm: Vec3, rotate: impl Fn(Vec3) -> Vec3) -> Self {
        let force = rotate(self.force);
        Self {
            force,
            torque: arm.cross(force) + rotate(self.torque),
        }
    }
}

impl Frame {
    /// Construct from a position and a proper rotation matrix, using
    /// ChMatrix33's signed quaternion convention.
    pub fn from_rotation_matrix(position: Vec3, rotation: Matrix33) -> Option<Self> {
        let q = rotation.quaternion()?;
        position.is_finite().then(|| Self::new(position, q))
    }

    /// Construct from a position, angle in radians and unit axis.
    pub fn from_angle_axis(position: Vec3, angle: f64, axis: Vec3) -> Option<Self> {
        if !position.is_finite()
            || !angle.is_finite()
            || !axis.is_finite()
            || (axis.norm() - 1.).abs() > 1e-10
        {
            return None;
        }
        Some(Self::new(position, Quat::from_axis_angle(axis, angle)))
    }

    /// The columns of this rotation are the local axes in the parent.
    pub fn rotation_matrix(self) -> Option<Matrix33> {
        Matrix33::from_quaternion(self.rotation)
    }

    /// Rotate a local direction into the parent axes, ignoring translation.
    pub fn transform_direction(self, local: Vec3) -> Vec3 {
        self.rotation.rotate(local)
    }

    /// Express a parent direction in the local axes.
    pub fn inverse_transform_direction(self, parent: Vec3) -> Vec3 {
        self.rotation.rotate_back(parent)
    }

    /// Rotate the force and shift the moment from the local to the parent origin.
    pub fn transform_wrench(self, local: Wrench) -> Wrench {
        local.transformed(self.position, |v| self.transform_direction(v))
    }

    /// Shift a parent-origin moment to the local origin and express both
    /// vectors in local axes. The lever arm points from local to parent.
    pub fn inverse_transform_wrench(self, parent: Wrench) -> Wrench {
        let arm = self.inverse_transform_direction(-self.position);
        parent.transformed(arm, |v| self.inverse_transform_direction(v))
    }

    /// Express another pose relative to this one. Subtract origins before
    /// rotation to preserve small relative offsets far from the origin.
    #[must_use]
    pub fn inverse_transform_frame(self, parent: Self) -> Self {
        Self::new(
            self.inverse_transform_point(parent.position),
            self.rotation.conjugate() * parent.rotation,
        )
    }

    /// Apply this transformation first, followed by the outer one.
    /// Equivalent to `outer * self` and to Chrono's `self >> outer`.
    #[must_use]
    pub fn then(self, outer: Self) -> Self {
        outer * self
    }

    /// Translate the origin by an offset in the parent coordinates.
    #[must_use]
    pub fn translated(self, offset: Vec3) -> Self {
        Self {
            position: self.position + offset,
            ..self
        }
    }

    /// Rotate both the position and orientation about the parent origin.
    /// The supplied quaternion must have unit length.
    #[must_use]
    pub fn rotated(self, rotation: Quat) -> Self {
        Self::new(rotation.rotate(self.position), rotation * self.rotation)
    }

    /// Strict coefficient comparisons, so opposite quaternion signs differ
    /// even when they describe the same orientation.
    pub fn equals_within(self, other: Self, tolerance: f64) -> bool {
        let d = self.position - other.position;
        d.x.abs() < tolerance
            && d.y.abs() < tolerance
            && d.z.abs() < tolerance
            && self.rotation.equals_within(other.rotation, tolerance)
    }
}

/// A frame times a point includes translation.
impl Mul<Vec3> for Frame {
    type Output = Vec3;
    fn mul(self, point: Vec3) -> Vec3 {
        self.transform_point(point)
    }
}

/// A parent offset times a frame translates its origin.
impl Mul<Frame> for Vec3 {
    type Output = Frame;
    fn mul(self, frame: Frame) -> Frame {
        frame.translated(self)
    }
}

/// A frame times a quaternion transforms just the orientation.
impl Mul<Quat> for Frame {
    type Output = Quat;
    fn mul(self, rotation: Quat) -> Quat {
        self.rotation * rotation
    }
}

/// A parent rotation times a frame rotates its origin and orientation.
impl Mul<Frame> for Quat {
    type Output = Frame;
    fn mul(self, frame: Frame) -> Frame {
        frame.rotated(self)
    }
}
