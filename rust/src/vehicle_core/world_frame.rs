// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChWorldFrame` from `src/chrono_vehicle/ChWorldFrame.cpp`: the rotation
//! that aligns the ISO frame (X forward, Y left, Z up) with the world frame
//! of a scene. C++ keeps one global instance; here each simulation holds a
//! value, which the vehicle code takes as a parameter.

use crate::{
    math::{Quat, Vec3},
    mbd_matrix::Matrix33,
};

/// One world frame. The default is ISO: identity rotation, vertical +Z,
/// forward +X.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WorldFrame {
    rotation: Matrix33,
    quaternion: Quat,
    vertical: Vec3,
    forward: Vec3,
    iso: bool,
}

impl Default for WorldFrame {
    fn default() -> Self {
        Self::iso()
    }
}

impl WorldFrame {
    /// The private `ChWorldFrame` constructor: the ISO frame.
    pub fn iso() -> Self {
        Self {
            rotation: Matrix33::scale(1.),
            quaternion: Quat::IDENTITY,
            vertical: Vec3::Z,
            forward: Vec3::X,
            iso: true,
        }
    }

    /// `ChWorldFrame::SetYUP`: a rotation of 90° about X. As in C++, the
    /// vertical is exactly +Y and the forward direction exactly +X, while
    /// the matrix and quaternion carry the rounding of `cos(π/2)`.
    pub fn y_up() -> Self {
        // ChWorldFrame::SetYUP uses QuatFromAngleX(CH_PI_2). Keep the
        // one-ulp difference between its half-angle sine and cosine even
        // when the host math library returns equal values (#364).
        let q = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
        let rotation = Matrix33::from_quaternion(q).unwrap_or(Matrix33::scale(1.));
        Self {
            rotation,
            quaternion: rotation.quaternion().unwrap_or(q),
            vertical: Vec3::Y,
            forward: Vec3::X,
            iso: false,
        }
    }

    /// `ChWorldFrame::Set`: the world frame as a rotation from the ISO frame.
    /// Vertical and forward are `R^T Z` and `R^T X`. The result is never ISO,
    /// even for the identity, as in C++. Returns `None` unless `rotation` is
    /// a proper rotation (`R^T R` within 1e-8 of the identity, positive
    /// determinant), which C++ does not check.
    pub fn from_rotation(rotation: Matrix33) -> Option<Self> {
        let quaternion = rotation.quaternion()?;
        let transpose = rotation.transpose();
        Some(Self {
            rotation,
            quaternion,
            vertical: transpose * Vec3::Z,
            forward: transpose * Vec3::X,
            iso: false,
        })
    }

    /// `ChWorldFrame::IsISO`.
    pub fn is_iso(&self) -> bool {
        self.iso
    }

    /// `ChWorldFrame::Rotation`.
    pub fn rotation(&self) -> Matrix33 {
        self.rotation
    }

    /// `ChWorldFrame::Quaternion`.
    pub fn quaternion(&self) -> Quat {
        self.quaternion
    }

    /// `ChWorldFrame::Vertical`: the unit up direction in world coordinates.
    pub fn vertical(&self) -> Vec3 {
        self.vertical
    }

    /// `ChWorldFrame::Forward`.
    pub fn forward(&self) -> Vec3 {
        self.forward
    }

    /// `ChWorldFrame::ToISO`: `R v`.
    pub fn to_iso(&self, v: Vec3) -> Vec3 {
        self.rotation * v
    }

    /// `ChWorldFrame::FromISO`: `R^T v`.
    pub fn from_iso(&self, v: Vec3) -> Vec3 {
        self.rotation.transpose() * v
    }

    /// `ChWorldFrame::Height`: the component of `v` along the vertical, in m.
    pub fn height(&self, v: Vec3) -> f64 {
        self.vertical.dot(v)
    }

    /// `ChWorldFrame::Project`: remove the vertical component of `v`.
    pub fn project(&self, v: Vec3) -> Vec3 {
        v - self.height(v) * self.vertical
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn y_up_maps_iso_up_to_world_y() {
        let w = WorldFrame::y_up();
        assert!(!w.is_iso());
        let h = std::f64::consts::FRAC_1_SQRT_2;
        assert_eq!(w.quaternion(), Quat::new(h, h.next_down(), 0., 0.));
        let up = w.from_iso(Vec3::Z);
        assert!((up - Vec3::Y).norm() < 1e-15);
        assert!((w.to_iso(Vec3::Y) - Vec3::Z).norm() < 1e-15);
        assert_eq!(w.height(Vec3::new(1., 2., 3.)), 2.);
        assert_eq!(w.project(Vec3::new(1., 2., 3.)), Vec3::new(1., 0., 3.));
        let identity = WorldFrame::from_rotation(Matrix33::scale(1.)).unwrap();
        assert!(!identity.is_iso());
        assert_eq!(identity.vertical(), Vec3::Z);
        assert!(WorldFrame::from_rotation(Matrix33::scale(2.)).is_none());
        assert!(WorldFrame::from_rotation(Matrix33::diagonal(Vec3::new(1., 1., -1.))).is_none());
    }
}
