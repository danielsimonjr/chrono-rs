//! Scalar-driven rotations from ChFunctionRotationABCFunctions and
//! ChFunctionRotationAxis. Angles are in radians and angular derivatives
//! are expressed in the moving frame.

pub use crate::rotation_spline::RotationSample;
use crate::{
    functions::Sample,
    math::{turn_sin_cos, Quat, Vec3},
    rotation::{quat_from_angles_with, AngleSequence},
};

/// Three scalar angle functions in Chrono's Euler or Cardan order.
#[derive(Clone, Copy, Debug)]
pub struct RotationAngles<A, B, C> {
    sequence: AngleSequence,
    a: A,
    b: B,
    c: C,
}

impl Default for RotationAngles<fn(f64) -> f64, fn(f64) -> f64, fn(f64) -> f64> {
    fn default() -> Self {
        Self::new(AngleSequence::CardanXyz, |_| 0., |_| 0., |_| 0.)
    }
}

impl<A, B, C> RotationAngles<A, B, C>
where
    A: Fn(f64) -> f64,
    B: Fn(f64) -> f64,
    C: Fn(f64) -> f64,
{
    pub fn new(sequence: AngleSequence, a: A, b: B, c: C) -> Self {
        Self { sequence, a, b, c }
    }

    /// Signed quaternion at t. Each function is evaluated once.
    pub fn orientation(&self, t: f64) -> Option<Quat> {
        if !t.is_finite() {
            return None;
        }
        // The forward difference divides neighboring orientations by 1e-4.
        // A one-bit change to a sine can move a mate constraint rate by 1e-12.
        quat_from_angles_with(
            self.sequence,
            Vec3::new((self.a)(t), (self.b)(t), (self.c)(t)),
            turn_sin_cos,
        )
    }

    /// Chrono uses a forward velocity and a central acceleration at step
    /// 1e-4. Only velocity compensates for quaternion sign changes.
    pub fn evaluate(&self, t: f64) -> Option<RotationSample> {
        RotationSample::from_neighbors(
            self.orientation(t - RotationSample::H)?,
            self.orientation(t)?,
            self.orientation(t + RotationSample::H)?,
        )
    }
}

/// Fixed unit axis and a scalar angle law with its own derivatives.
#[derive(Clone, Copy, Debug)]
pub struct RotationAxis<F> {
    axis: Vec3,
    angle: F,
}

impl Default for RotationAxis<fn(f64) -> Sample> {
    fn default() -> Self {
        Self {
            axis: Vec3::Z,
            angle: |_| [0.; 4],
        }
    }
}

impl<F: Fn(f64) -> Sample> RotationAxis<F> {
    /// The supplied axis must have unit length within 1e-10.
    pub fn new(axis: Vec3, angle: F) -> Option<Self> {
        (axis.is_finite() && (axis.norm() - 1.).abs() <= 1e-10).then_some(Self { axis, angle })
    }

    pub fn orientation(&self, t: f64) -> Option<Quat> {
        Some(self.evaluate(t)?.rotation)
    }

    /// Evaluate the law once. Use its value, rate and acceleration directly
    /// (the third derivative of a scalar [Sample] is unused).
    pub fn evaluate(&self, t: f64) -> Option<RotationSample> {
        if !t.is_finite() {
            return None;
        }
        let [angle, speed, acceleration, _] = (self.angle)(t);
        let (s, c) = (0.5 * angle).sin_cos();
        let v = self.axis * s;
        let rotation = Quat::new(c, v.x, v.y, v.z);
        let angular_velocity = self.axis * speed;
        let angular_acceleration = self.axis * acceleration;
        (rotation.is_finite() && angular_velocity.is_finite() && angular_acceleration.is_finite())
            .then_some(RotationSample {
                rotation,
                angular_velocity,
                angular_acceleration,
            })
    }
}
