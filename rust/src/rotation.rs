//! Euler, Cardan and Rodrigues conversions from Chrono's ChRotation.cpp.
//!
//! Angles are in radians, ordered as in ChMatrix33. Inverse conversions
//! preserve Chrono's principal branches. In particular, the first and last
//! angles of ZXZ, ZXY and ZYX are nonnegative, while XYZ uses three arcsines.
//! Converting to angles and back can therefore lose quadrant information.
//!
//! Quaternion inputs are scalar-first and must be unit length within 1e-9
//! except in the explicitly raw matrix operations.
//! Nonfinite values, overflowing Rodrigues norms and singular divisions
//! return `None`.

use crate::math::{Quat, Vec3};
use crate::mbd_matrix::Matrix33;

/// Angle sets supported by ChRotation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AngleSequence {
    EulerZxz,
    CardanZxy,
    CardanZyx,
    CardanXyz,
}

mod representation;
pub use representation::{
    angle_axis_from_quat, quat_dt2_from_angle_axis, quat_dt2_from_angles, quat_dt2_from_rodrigues,
    quat_dt_from_angle_axis, quat_dt_from_angles, quat_dt_from_rodrigues, quat_from_angle_axis,
    quat_from_vectors, AngleAxis,
};

/// Convert directly through the rotation matrix, as in AngleSetFromAngleSet.
pub fn convert_angles(from: AngleSequence, angles: Vec3, to: AngleSequence) -> Option<Vec3> {
    extract(to, angle_matrix(from, angles, f64::sin_cos)?)
}

/// Convert an angle set to a scalar-first quaternion.
pub fn quat_from_angles(sequence: AngleSequence, angles: Vec3) -> Option<Quat> {
    quat_from_angles_with(sequence, angles, f64::sin_cos)
}

pub(crate) fn quat_from_angles_with(
    sequence: AngleSequence,
    angles: Vec3,
    sin_cos: fn(f64) -> (f64, f64),
) -> Option<Quat> {
    Some(quaternion(angle_matrix(sequence, angles, sin_cos)?))
}

/// Extract Chrono's principal angles from a unit quaternion.
pub fn angles_from_quat(sequence: AngleSequence, q: Quat) -> Option<Vec3> {
    extract(sequence, quat_matrix(q)?)
}

/// Extract Chrono's principal angles from Rodrigues parameters.
pub fn angles_from_rodrigues(sequence: AngleSequence, params: Vec3) -> Option<Vec3> {
    extract(sequence, rodrigues_matrix(params)?)
}

/// Convert Rodrigues parameters to a scalar-first quaternion.
pub fn quat_from_rodrigues(params: Vec3) -> Option<Quat> {
    Some(quaternion(rodrigues_matrix(params)?))
}

/// Rodrigues parameters are the quaternion vector divided by its scalar.
pub fn rodrigues_from_angles(sequence: AngleSequence, angles: Vec3) -> Option<Vec3> {
    rodrigues(quat_from_angles(sequence, angles)?)
}

/// Return Rodrigues parameters, undefined for a half turn.
pub fn rodrigues_from_quat(q: Quat) -> Option<Vec3> {
    rodrigues(quaternion(quat_matrix(q)?))
}

fn rodrigues(q: Quat) -> Option<Vec3> {
    let r = q.vector() / q.w;
    r.is_finite().then_some(r)
}

type Matrix = [[f64; 3]; 3];

fn angle_matrix(
    sequence: AngleSequence,
    angles: Vec3,
    sin_cos: fn(f64) -> (f64, f64),
) -> Option<Matrix> {
    if !angles.is_finite() {
        return None;
    }
    let (sx, cx) = sin_cos(angles.x);
    let (sy, cy) = sin_cos(angles.y);
    let (sz, cz) = sin_cos(angles.z);
    Some(match sequence {
        AngleSequence::EulerZxz => [
            [cz * cx - cy * sx * sz, -sz * cx - cy * sx * cz, sy * sx],
            [cz * sx + cy * cx * sz, -sz * sx + cy * cx * cz, -sy * cx],
            [sy * sz, sy * cz, cy],
        ],
        AngleSequence::CardanZxy => [
            [cx * cz - sz * sx * sy, -sx * cy, cx * sz + sx * sy * cz],
            [sx * cz + cx * sy * sz, cy * cx, sx * sz - cx * sy * cz],
            [-sz * cy, sy, cy * cz],
        ],
        // ChMatrix33 names its first ZYX argument y and its second x.
        AngleSequence::CardanZyx => [
            [cz * cx - sz * sy * sx, -sz * cx - cz * sy * sx, -cy * sx],
            [sz * cy, cz * cy, -sy],
            [cz * sx + sz * sy * cx, -sz * sx + cz * sy * cx, cy * cx],
        ],
        AngleSequence::CardanXyz => [
            [cy * cz, cy * sz, -sy],
            [sx * sy * cz - cx * sz, sx * sy * sz + cx * cz, sx * cy],
            [cx * sy * cz + sx * sz, cx * sy * sz - sx * cz, cx * cy],
        ],
    })
}

fn quat_matrix(q: Quat) -> Option<Matrix> {
    if !q.is_finite() || (q.norm() - 1.).abs() > 1e-9 {
        return None;
    }
    Some(raw_quat_matrix(q))
}

// ChCoordsys keeps raw coefficients (including Force2D and CSYSNULL).
// Its ChQuaternion::Rotate uses the same polynomial as ChMatrix33.
pub(crate) fn raw_quat_matrix(q: Quat) -> Matrix {
    let Quat { w, x, y, z } = q;
    [
        [
            2. * (w * w + x * x) - 1.,
            2. * (x * y - w * z),
            2. * (x * z + w * y),
        ],
        [
            2. * (x * y + w * z),
            2. * (w * w + y * y) - 1.,
            2. * (y * z - w * x),
        ],
        [
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            2. * (w * w + z * z) - 1.,
        ],
    ]
}

fn rodrigues_matrix(r: Vec3) -> Option<Matrix> {
    let scale = (1. + r.norm_squared()).recip();
    if !scale.is_finite() || scale == 0. {
        return None;
    }
    let Vec3 { x, y, z } = r;
    Some(
        [
            [
                1. + x * x - y * y - z * z,
                2. * (x * y - z),
                2. * (x * z + y),
            ],
            [
                2. * (x * y + z),
                1. - x * x + y * y - z * z,
                2. * (y * z - x),
            ],
            [
                2. * (x * z - y),
                2. * (y * z + x),
                1. - x * x - y * y + z * z,
            ],
        ]
        .map(|row| row.map(|v| v * scale)),
    )
}

fn extract(sequence: AngleSequence, m: Matrix) -> Option<Vec3> {
    extract_angles(sequence, m, true)
}

fn extract_angles(sequence: AngleSequence, m: Matrix, clamp_zxz: bool) -> Option<Vec3> {
    let asin = |x: f64| x.clamp(-1., 1.).asin();
    let acos = |x: f64| x.clamp(-1., 1.).acos();
    let angles = match sequence {
        AngleSequence::EulerZxz => {
            // Preserve raw C++ domain errors except for checked rotations,
            // which tolerate roundoff at the edge of acos.
            let acos = |x: f64| if clamp_zxz { acos(x) } else { x.acos() };
            let y = acos(m[2][2]);
            if y == 0. {
                return Some(Vec3::ZERO);
            }
            let s = y.sin();
            Vec3::new(acos(-m[1][2] / s), y, acos(m[2][1] / s))
        }
        AngleSequence::CardanZxy => {
            let y = asin(m[2][1]);
            let c = y.cos();
            Vec3::new(acos(m[1][1] / c), y, acos(m[2][2] / c))
        }
        AngleSequence::CardanZyx => {
            let y = asin(-m[1][2]);
            let c = y.cos();
            Vec3::new(acos(m[2][2] / c), y, acos(m[1][1] / c))
        }
        AngleSequence::CardanXyz => {
            let y = asin(-m[0][2]);
            let c = y.cos();
            Vec3::new(asin(m[1][2] / c), y, asin(m[0][1] / c))
        }
    };
    angles.is_finite().then_some(angles)
}

// Match ChMatrix33::GetQuaternion, including its sign choice at zero trace.
fn quaternion(m: Matrix) -> Quat {
    let [[a, b, c], [d, e, f], [g, h, i]] = m;
    let trace = a + e + i;
    if trace >= 0. {
        let s = (trace + 1.).sqrt();
        let t = 0.5 / s;
        Quat::new(0.5 * s, (h - f) * t, (c - g) * t, (d - b) * t)
    } else if a >= e && a >= i {
        let s = (a - e - i + 1.).sqrt();
        let t = 0.5 / s;
        Quat::new((h - f) * t, 0.5 * s, (b + d) * t, (g + c) * t)
    } else if e >= i {
        let s = (e - i - a + 1.).sqrt();
        let t = 0.5 / s;
        Quat::new((c - g) * t, (b + d) * t, 0.5 * s, (f + h) * t)
    } else {
        let s = (i - a - e + 1.).sqrt();
        let t = 0.5 / s;
        Quat::new((d - b) * t, (g + c) * t, (f + h) * t, 0.5 * s)
    }
}

impl Matrix33 {
    /// ChMatrix33::SetFromQuaternion on arbitrary WXYZ coefficients.
    /// No normalization. A zero quaternion yields minus the identity.
    pub fn from_raw_quaternion(q: Quat) -> Option<Self> {
        let m = raw_quat_matrix(q);
        m.as_flattened()
            .iter()
            .all(|x| x.is_finite())
            .then_some(Self(m))
    }

    /// Angle in radians and an arbitrary axis. Preserves Chrono's polynomial
    /// result even when the input axis is zero or non-unit.
    pub fn from_raw_angle_axis(angle: f64, axis: Vec3) -> Option<Self> {
        let (s, c) = crate::math::half_sin_cos(angle);
        Self::from_raw_quaternion(Quat::from_scalar_vector(c, axis * s))
    }

    /// Apply Chrono's trace and largest-diagonal branches without requiring
    /// a proper rotation. The result need not be unit length.
    pub fn raw_quaternion(self) -> Option<Quat> {
        let q = quaternion(self.0);
        q.is_finite().then_some(q)
    }

    /// Rodrigues parameters of the raw quaternion. Undefined at zero W.
    pub fn raw_rodrigues(self) -> Option<Vec3> {
        rodrigues(self.raw_quaternion()?)
    }

    /// Extract angles without requiring orthogonal columns. Chrono clamps
    /// Cardan arguments but not ZXZ. Undefined results return `None`.
    pub fn raw_angles(self, sequence: AngleSequence) -> Option<Vec3> {
        let m = self.0;
        if !m.as_flattened().iter().all(|x| x.is_finite()) {
            return None;
        }
        extract_angles(sequence, m, false)
    }

    /// Rotation from a unit WXYZ quaternion. Preserve Chrono's coefficients
    /// without normalizing or changing the input.
    pub fn from_quaternion(q: Quat) -> Option<Self> {
        Some(Self(quat_matrix(q)?))
    }

    /// Rotation through an angle in radians about a unit axis.
    pub fn from_angle_axis(angle: f64, axis: Vec3) -> Option<Self> {
        if !angle.is_finite() || !axis.is_finite() || (axis.norm() - 1.).abs() > 1e-9 {
            return None;
        }
        let (s, c) = crate::math::half_sin_cos(angle);
        Self::from_quaternion(Quat::new(c, axis.x * s, axis.y * s, axis.z * s))
    }

    /// Direct Euler or Cardan rotation in the requested sequence.
    pub fn from_angles(sequence: AngleSequence, angles: Vec3) -> Option<Self> {
        Some(Self(angle_matrix(sequence, angles, f64::sin_cos)?))
    }

    pub fn from_rodrigues(params: Vec3) -> Option<Self> {
        Some(Self(rodrigues_matrix(params)?))
    }

    // GetQuaternion and angle extraction assume a proper rotation. Allow
    // roundoff from the 1e-9 input norm tolerance of SetFromQuaternion.
    fn rotation_rows(self) -> Option<Matrix> {
        let [x, y, z] = self.columns();
        let gram = (self.transpose() * self).0;
        let orthogonal = gram
            .iter()
            .flatten()
            .zip(Self::scale(1.).0.into_iter().flatten())
            .all(|(v, target)| (v - target).abs() <= 1e-8);
        (orthogonal && x.cross(y).dot(z) > 0.).then_some(self.0)
    }

    /// Signed quaternion using Chrono's trace and largest-diagonal branches.
    /// Inverse rotation methods reject reflections and require `R^T R` to
    /// match the identity within 1e-8 per entry.
    pub fn quaternion(self) -> Option<Quat> {
        Some(quaternion(self.rotation_rows()?))
    }

    /// Extract Chrono's principal Euler or Cardan angles in radians.
    pub fn angles(self, sequence: AngleSequence) -> Option<Vec3> {
        extract(sequence, self.rotation_rows()?)
    }

    /// Return None at an exact half turn, where the ratio is undefined.
    pub fn rodrigues(self) -> Option<Vec3> {
        rodrigues(self.quaternion()?)
    }
}
