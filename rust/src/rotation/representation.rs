// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Conversion and finite difference conventions of ChRotation.cpp.
use super::{
    angles_from_quat, quat_from_angles, quat_from_rodrigues, rodrigues_from_quat, AngleSequence,
};
use crate::{
    math::{Quat, Vec3},
    quaternion_rate::QuaternionRate,
};

/// Angle in radians and a unit direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngleAxis {
    pub angle: f64,
    pub axis: Vec3,
}

/// ChRotation's free AngleAxisFromQuat uses the full interval `[0, 2π]`.
/// The scalar poles return zero and +X when `abs(w) >= 0.99999999`.
/// Use the ChQuaternion member convention for a signed principal angle.
pub fn angle_axis_from_quat(q: Quat) -> Option<AngleAxis> {
    if !q.is_finite() || (q.norm() - 1.).abs() > 1e-9 {
        return None;
    }
    if q.w.abs() >= 0.99999999 {
        return Some(AngleAxis {
            angle: 0.,
            axis: Vec3::X,
        });
    }
    let half = q.w.acos();
    let axis = (q.vector() * half.sin().recip()).normalized();
    Some(AngleAxis {
        angle: 2. * half,
        axis,
    })
}

/// Build a WXYZ rotation about a fixed unit axis. Pass Vec3::X, Y or Z
/// for Chrono's QuatFromAngleX, QuatFromAngleY and QuatFromAngleZ.
pub fn quat_from_angle_axis(angle: f64, axis: Vec3) -> Option<Quat> {
    if !angle.is_finite() || !axis.is_finite() || (axis.norm() - 1.).abs() > 1e-10 {
        return None;
    }
    let (s, c) = (0.5 * angle).sin_cos();
    Some(Quat::from_scalar_vector(c, axis * s))
}

/// Quaternion derivative for rotation at a scalar speed about a parent axis.
pub fn quat_dt_from_angle_axis(q: Quat, speed: f64, axis: Vec3) -> Option<Quat> {
    if !q.is_finite()
        || (q.norm() - 1.).abs() > 1e-10
        || !axis.is_finite()
        || (axis.norm() - 1.).abs() > 1e-10
    {
        return None;
    }
    // This API only requests the linear term. Computing a full rate
    // here would also square the speed, which can overflow unnecessarily.
    let first = Quat::from_scalar_vector(0., axis * (0.5 * speed)) * q;
    first.is_finite().then_some(first)
}

/// Quaternion second derivative using the supplied tangent derivative.
/// A change of angular velocity along `axis` can accompany spin about
/// another axis. The radial term depends on the actual first derivative.
pub fn quat_dt2_from_angle_axis(acceleration: f64, axis: Vec3, q: Quat, dt: Quat) -> Option<Quat> {
    let linear = quat_dt_from_angle_axis(q, acceleration, axis)?;
    let second = linear + (dt * q.conjugate()) * dt;
    Some(QuaternionRate::from_derivatives(q, dt, second)?.dt2())
}

/// Rotate one nonzero direction onto another. For nearly opposite inputs
/// Chrono uses a half turn around the sum of its two orthogonal vectors.
/// The squared input lengths and their length product must be representable.
pub fn quat_from_vectors(start: Vec3, end: Vec3) -> Option<Quat> {
    let lengths = start.norm_squared().sqrt() * end.norm_squared().sqrt();
    if !lengths.is_normal() {
        return None;
    }
    let axis = start.cross(end);
    let sine = (axis.norm() / lengths).clamp(-1., 1.);
    // In the C++ expression "start ^ end / lengths" the scalar division
    // precedes the overloaded dot product.
    let cosine = start.dot(end / lengths).clamp(-1., 1.);
    if sine == 0. && cosine > 0. {
        return Some(Quat::IDENTITY);
    }
    if sine < 1e-6 && cosine < 0. {
        let orthogonal = (start.chrono_orthogonal() + (-end).chrono_orthogonal()).normalized();
        return Some(Quat::from_scalar_vector(0., orthogonal));
    }
    quat_from_angle_axis(sine.atan2(cosine), axis.normalized())
}

// Both ChRotation.cpp stencils divide by h, even the centered second
// difference. Preserve signs and branch jumps on conversion through the
// principal angles. These raw differences need not be tangent derivatives.
fn difference(
    q: Quat,
    parameters: Vec3,
    increment: Vec3,
    second: bool,
    convert: impl Fn(Vec3) -> Option<Quat>,
) -> Option<Quat> {
    const H: f64 = 1e-4;
    let step = increment * H;
    let plus = convert(parameters + step)?;
    let delta = if second {
        convert(parameters - step)? + plus + q * -2.
    } else {
        plus - q
    };
    let result = delta * H.recip();
    result.is_finite().then_some(result)
}

/// Forward ChRotation difference for Euler or Cardan angle rates.
pub fn quat_dt_from_angles(seq: AngleSequence, rates: Vec3, q: Quat) -> Option<Quat> {
    difference(q, angles_from_quat(seq, q)?, rates, false, |a| {
        quat_from_angles(seq, a)
    })
}

/// Chrono's centered QuatDt2FromAngleSet, scaled by `1/h` with `h=1e-4`.
pub fn quat_dt2_from_angles(seq: AngleSequence, rates: Vec3, q: Quat) -> Option<Quat> {
    difference(q, angles_from_quat(seq, q)?, rates, true, |a| {
        quat_from_angles(seq, a)
    })
}

/// Forward ChRotation difference for Rodrigues rates. Undefined at half turns.
pub fn quat_dt_from_rodrigues(rates: Vec3, q: Quat) -> Option<Quat> {
    difference(
        q,
        rodrigues_from_quat(q)?,
        rates,
        false,
        quat_from_rodrigues,
    )
}

/// Chrono's centered QuatDt2FromRodrigues, scaled by `1/h` with `h=1e-4`.
pub fn quat_dt2_from_rodrigues(rates: Vec3, q: Quat) -> Option<Quat> {
    difference(q, rodrigues_from_quat(q)?, rates, true, quat_from_rodrigues)
}
