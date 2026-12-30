// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Right-handed frame construction from ChMatrix33 and ChVector3 direction axes.

use crate::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix33,
};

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
        let axes = Self::direction_axes(index, direction, suggestion)?;
        // A severely cancelled cross product can normalize yet fail to
        // be orthogonal. A transpose is not an inverse in that case.
        let valid = (0..3).all(|i| {
            (axes[i].norm_squared() - 1.).abs() <= 1e-12
                && axes[i].dot(axes[(i + 1) % 3]).abs() <= 1e-12
        });
        valid.then_some(Self(axes))
    }

    fn direction_axes(
        index: usize,
        direction: Vec3,
        suggestion: Option<Vec3>,
    ) -> Option<[Vec3; 3]> {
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
            let normal = cross * norm.recip();
            if (normal.norm_squared() - 1.).abs() <= 1e-12 && normal.dot(primary).abs() <= 1e-12 {
                let mut axes = UNIT;
                axes[index] = primary;
                axes[last] = normal;
                axes[next] = normal.cross(primary);
                return Some(axes);
            }
        }
        // A unit increment can round away on a large parallel suggestion.
        // Retain the requested axis and select a well-separated reference.
        let reference = if primary.x.abs() <= primary.y.abs() {
            Vec3::X
        } else {
            Vec3::Y
        };
        let cross = primary.cross(reference);
        let mut axes = UNIT;
        axes[index] = primary;
        axes[last] = cross * cross.norm_squared().sqrt().recip();
        axes[next] = axes[last].cross(primary);
        Some(axes)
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

impl Matrix33 {
    /// Chrono's direction-axis construction with X, Y or Z as the primary
    /// axis (index 0, 1 or 2). The optional suggestion is for the next
    /// cyclic axis. Uses the same recovered transverse axes as [Basis3].
    pub fn from_raw_axis(index: usize, direction: Vec3, suggestion: Option<Vec3>) -> Option<Self> {
        if index >= 3 {
            return None;
        }
        let [x, y, z] = Basis3::direction_axes(index, direction, suggestion)?;
        Some(Self::from_columns(x, y, z))
    }
}
