// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Right-handed frame construction from ChMatrix33 and ChVector3 direction axes.

use crate::math::{Quat, Vec3};

const UNIT: [Vec3; 3] = [Vec3::X, Vec3::Y, Vec3::Z];

/// Orthonormal column vectors. The primary axis is given a direction and
/// the next cyclic axis (X→Y, Y→Z, Z→X) a suggested direction.
/// Non-finite inputs and results with a squared length error or absolute
/// pairwise dot product above `1e-12` are rejected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Basis3([Vec3; 3]);

impl Basis3 {
    /// Construct along X with a suggested Y direction (default +Y).
    pub fn from_axis_x(direction: Vec3, suggestion: Option<Vec3>) -> Option<Self> {
        Self::from_direction(0, direction, suggestion)
    }

    /// Construct along Y with a suggested Z direction (default +Z).
    pub fn from_axis_y(direction: Vec3, suggestion: Option<Vec3>) -> Option<Self> {
        Self::from_direction(1, direction, suggestion)
    }

    /// Construct along Z with a suggested X direction (default +X).
    pub fn from_axis_z(direction: Vec3, suggestion: Option<Vec3>) -> Option<Self> {
        Self::from_direction(2, direction, suggestion)
    }

    fn from_direction(index: usize, direction: Vec3, suggestion: Option<Vec3>) -> Option<Self> {
        let next = (index + 1) % 3;
        let last = (index + 2) % 3;
        let mut hint = suggestion.unwrap_or(UNIT[next]);
        if !direction.is_finite() || !hint.is_finite() {
            return None;
        }
        // Match ChVector3::Normalize, including underflow of the squared norm.
        // Scaling by the reciprocal matters for parallel-vector cancellation.
        let length = direction.norm_squared().sqrt();
        if !length.is_finite() {
            return None;
        }
        let primary = if length < f64::MIN_POSITIVE {
            UNIT[index]
        } else {
            direction * length.recip()
        };
        // On failure Chrono cumulatively adds one to components X, Y then Z.
        for delta in [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z] {
            hint += delta;
            let cross = primary.cross(hint);
            let norm = cross.norm_squared().sqrt();
            if !norm.is_finite() {
                return None;
            }
            if norm < f64::MIN_POSITIVE {
                continue;
            }
            let mut axes = UNIT;
            axes[index] = primary;
            axes[last] = cross * norm.recip();
            axes[next] = axes[last].cross(primary);
            // A severely cancelled cross product can normalize yet fail to
            // be orthogonal. A transpose is not an inverse in that case.
            let valid = (0..3).all(|i| {
                (axes[i].norm_squared() - 1.).abs() <= 1e-12
                    && axes[i].dot(axes[(i + 1) % 3]).abs() <= 1e-12
            });
            return valid.then_some(Self(axes));
        }
        Some(Self(UNIT))
    }

    /// X, Y and Z columns in parent coordinates.
    pub fn axes(self) -> [Vec3; 3] {
        self.0
    }

    pub fn quaternion(self) -> Quat {
        let [x, y, z] = self.0;
        Quat::from_axes(x, y, z)
    }

    /// Local coordinates to parent coordinates.
    pub fn transform(self, vector: Vec3) -> Option<Vec3> {
        let [x, y, z] = self.0;
        let p = x * vector.x + y * vector.y + z * vector.z;
        p.is_finite().then_some(p)
    }

    /// Parent coordinates to local coordinates by the transpose.
    pub fn inverse_transform(self, vector: Vec3) -> Option<Vec3> {
        let [x, y, z] = self.0;
        let p = Vec3::new(x.dot(vector), y.dot(vector), z.dot(vector));
        p.is_finite().then_some(p)
    }
}

impl Vec3 {
    /// X, Y and Z columns with this direction along X.
    pub fn direction_axes_as_x(self, y_hint: Option<Self>) -> Option<[Self; 3]> {
        Basis3::from_axis_x(self, y_hint).map(Basis3::axes)
    }

    /// X, Y and Z columns with this direction along Y.
    pub fn direction_axes_as_y(self, z_hint: Option<Self>) -> Option<[Self; 3]> {
        Basis3::from_axis_y(self, z_hint).map(Basis3::axes)
    }

    /// X, Y and Z columns with this direction along Z.
    pub fn direction_axes_as_z(self, x_hint: Option<Self>) -> Option<[Self; 3]> {
        Basis3::from_axis_z(self, x_hint).map(Basis3::axes)
    }
}
