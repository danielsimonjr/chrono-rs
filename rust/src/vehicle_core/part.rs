// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Inertia composition of `ChPart` (`src/chrono_vehicle/ChPart.cpp`):
//! `TransformInertiaMatrix`, `AddMass` and `AddInertiaProperties`.

use crate::{
    composite::shift,
    math::{Frame, Vec3},
    mbd_matrix::Matrix33,
};

fn finite(m: &Matrix33) -> bool {
    m.0.as_flattened().iter().all(|x| x.is_finite())
}

fn finite_frame(f: &Frame) -> bool {
    f.position.is_finite() && f.rotation.is_finite() && f.rotation.norm() >= f64::MIN_POSITIVE
}

/// `ChPart::TransformInertiaMatrix`: re-express an inertia tensor given in a
/// centroidal frame aligned with the vehicle as a tensor in the centroidal
/// body frame, `R^T J R` with `R = vehicle_rot^T body_rot`. `moments` are the
/// diagonal and `products` the signed XY, XZ, YZ entries of `J`, in kg m².
/// Returns `None` for a non-finite input. As in C++, the rotations are not
/// checked for orthogonality.
pub fn transform_inertia_matrix(
    moments: Vec3,
    products: Vec3,
    vehicle_rot: Matrix33,
    body_rot: Matrix33,
) -> Option<Matrix33> {
    if !moments.is_finite() || !products.is_finite() || !finite(&vehicle_rot) || !finite(&body_rot)
    {
        return None;
    }
    let r = vehicle_rot.transpose() * body_rot;
    let result = r.transpose() * Matrix33::symmetric(moments, products) * r;
    finite(&result).then_some(result)
}

/// The inertia properties of one `ChPart`, as its `InitializeInertiaProperties`
/// and `UpdateInertiaProperties` set them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartInertia {
    /// `m_mass`, in kg. Zero for a massless part (engine, transmission, driveline).
    pub mass: f64,
    /// `m_com`: the COM frame relative to the part reference frame.
    pub com: Frame,
    /// `m_inertia`: the tensor about the COM in COM axes, in kg m².
    pub inertia: Matrix33,
    /// `m_xform`: the part reference frame in the global frame.
    pub transform: Frame,
}

impl PartInertia {
    /// The `ChPart` constructor and the base `InitializeInertiaProperties` of
    /// `ChEngine`, `ChTransmission`, `ChDriveline` and `ChChassisConnector`:
    /// zero mass and inertia, identity frames.
    pub const ZERO: Self = Self {
        mass: 0.,
        com: Frame::IDENTITY,
        inertia: crate::mbd_matrix::Matrix([[0.; 3]; 3]),
        transform: Frame::IDENTITY,
    };

    /// Finite nonnegative mass, finite tensor and frames with a nonzero quaternion.
    pub fn is_valid(&self) -> bool {
        self.mass.is_finite()
            && self.mass >= 0.
            && finite(&self.inertia)
            && finite_frame(&self.com)
            && finite_frame(&self.transform)
    }
}

/// Running totals of `ChPart::AddMass` and `ChPart::AddInertiaProperties`
/// over the parts of a vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InertiaSum {
    /// Total mass in kg.
    pub mass: f64,
    /// Sum of mass times global COM position, in kg m.
    pub weighted_com: Vec3,
    /// Sum of the part tensors about the global origin in global axes, in kg m².
    pub inertia: Matrix33,
}

impl Default for InertiaSum {
    fn default() -> Self {
        Self {
            mass: 0.,
            weighted_com: Vec3::ZERO,
            inertia: Matrix33::scale(0.),
        }
    }
}

impl InertiaSum {
    /// Add one part: the mass, the COM scaled by the mass, and the tensor
    /// `R J R^T + m S(c)` of the COM frame `(c, R)` in the global frame, with
    /// `S` the parallel axis shift. Rejects an invalid part or a non-finite
    /// total and keeps the totals unchanged.
    pub fn add(&mut self, part: &PartInertia) -> Option<()> {
        if !part.is_valid() {
            return None;
        }
        let com = part.transform * part.com;
        let rotation = Matrix33::from_quaternion(com.rotation)?;
        let shift = shift(part.mass, com.position);
        let mut inertia = self.inertia;
        let local = rotation * part.inertia * rotation.transpose();
        for i in 0..3 {
            for j in 0..3 {
                inertia.0[i][j] += local.0[i][j] + shift[i][j];
            }
        }
        let mass = self.mass + part.mass;
        let weighted_com = self.weighted_com + part.mass * com.position;
        if !mass.is_finite() || !weighted_com.is_finite() || !finite(&inertia) {
            return None;
        }
        *self = Self {
            mass,
            weighted_com,
            inertia,
        };
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    #[test]
    fn identity_rotations_keep_tensor_and_reject_nan() {
        let i = Matrix33::scale(1.);
        let m =
            transform_inertia_matrix(Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.), i, i).unwrap();
        assert_eq!(
            m,
            Matrix33::symmetric(Vec3::new(1., 2., 3.), Vec3::new(4., 5., 6.))
        );
        assert!(transform_inertia_matrix(Vec3::new(f64::NAN, 0., 0.), Vec3::ZERO, i, i).is_none());
    }

    #[test]
    fn rejected_part_keeps_totals() {
        let mut sum = InertiaSum::default();
        let part = PartInertia {
            mass: 2.,
            com: Frame::new(Vec3::X, Quat::IDENTITY),
            inertia: Matrix33::scale(1.),
            transform: Frame::IDENTITY,
        };
        sum.add(&part).unwrap();
        let before = sum;
        for bad in [
            PartInertia { mass: -1., ..part },
            PartInertia {
                mass: f64::INFINITY,
                ..part
            },
            PartInertia {
                com: Frame {
                    position: Vec3::ZERO,
                    rotation: Quat::new(0., 0., 0., 0.),
                },
                ..part
            },
        ] {
            assert!(sum.add(&bad).is_none());
            assert_eq!(sum, before);
        }
        assert_eq!(sum.mass, 2.);
        assert_eq!(sum.weighted_com, 2. * Vec3::X);
        // 1 + m (y² + z²) about X, 1 + m x² about Y and Z.
        assert_eq!(sum.inertia.0[0][0], 1.);
        assert_eq!(sum.inertia.0[1][1], 3.);
    }
}
