// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! ChQuaternion arithmetic, rotation conversions and ChFrameMoving angular rates.
//! Use signed unit quaternions in WXYZ order. Reversing the quaternion
//! sign also reverses both derivatives, preserving angular motion.
use crate::{
    kinematics::MovingFrame,
    math::{Quat, Vec3},
};

mod ops;

/// A rotation with its first and second time derivatives.
/// Only the rotation itself has unit length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct QuaternionRate {
    q: Quat,
    dt: Quat,
    dt2: Quat,
}

fn dot(a: Quat, b: Quat) -> f64 {
    a.w * b.w + a.vector().dot(b.vector())
}

impl Quat {
    /// Complete the imaginary part with the nonnegative real root, as in
    /// QuatFromImaginary. Both signs represent valid real roots in general.
    pub fn from_imaginary(v: Vec3) -> Option<Self> {
        let w = (1. - v.norm_squared()).sqrt();
        w.is_finite().then_some(Quat::from_scalar_vector(w, v))
    }
}

impl QuaternionRate {
    /// Derivatives about a fixed unit axis expressed in the parent frame.
    /// Speed and acceleration are scalar rates in rad/s and rad/s².
    pub fn from_angle_axis(q: Quat, axis: Vec3, speed: f64, acceleration: f64) -> Option<Self> {
        if !axis.is_finite() || (axis.norm() - 1.).abs() > 1e-10 {
            return None;
        }
        Self::from_parent(q, axis * speed, axis * acceleration)
    }

    /// Angular velocity (rad/s) and acceleration (rad/s²) in parent axes.
    /// For a fixed unit axis, multiply it by the two scalar angular rates.
    pub fn from_parent(q: Quat, velocity: Vec3, acceleration: Vec3) -> Option<Self> {
        let dt = Quat::from_scalar_vector(0., velocity * 0.5) * q;
        let linear = Quat::from_scalar_vector(0., acceleration * 0.5) * q;
        let quadratic = (dt * q.conjugate()) * dt;
        Self::from_derivatives(
            q,
            dt,
            Quat::from_scalar_vector(linear.w + quadratic.w, linear.vector() + quadratic.vector()),
        )
    }

    /// Angular velocity (rad/s) and acceleration (rad/s²) in local axes.
    pub fn from_local(q: Quat, velocity: Vec3, acceleration: Vec3) -> Option<Self> {
        let dt = q * Quat::from_scalar_vector(0., velocity * 0.5);
        let linear = q * Quat::from_scalar_vector(0., acceleration * 0.5);
        let quadratic = dt * (q.conjugate() * dt);
        Self::from_derivatives(
            q,
            dt,
            Quat::from_scalar_vector(linear.w + quadratic.w, linear.vector() + quadratic.vector()),
        )
    }

    /// Validate the unit norm and both differentiated constraints:
    /// `dot(q, dt) = 0` and `dot(q, dt2) = -dot(dt, dt)`.
    /// Tolerance is 1e-10 relative to each constraint's scale.
    pub fn from_derivatives(q: Quat, dt: Quat, dt2: Quat) -> Option<Self> {
        let speed2 = dot(dt, dt);
        let scale = dt2.norm().max(speed2);
        const TOL: f64 = 1e-10;
        if !q.is_finite()
            || (q.norm() - 1.).abs() > TOL
            || !dt.is_finite()
            || !dt2.is_finite()
            || !speed2.is_finite()
            || !scale.is_finite()
            || dot(q, dt).abs() > TOL * dt.norm()
            || (dot(q, dt2) + speed2).abs() > TOL * scale
        {
            return None;
        }
        let state = Self { q, dt, dt2 };
        let (p, a) = state.parent();
        let (v, b) = state.local();
        (p.is_finite() && a.is_finite() && v.is_finite() && b.is_finite()).then_some(state)
    }

    /// Reconstruct both derivative scalars from the normalization constraints.
    /// This parametrization is singular for a half-turn (q.w = 0), where
    /// full derivatives or angular vectors can still be used.
    pub fn from_imaginary(q: Quat, first: Vec3, second: Vec3) -> Option<Self> {
        if q.w == 0. {
            return None;
        }
        let dt = Quat::from_scalar_vector(-q.vector().dot(first) / q.w, first);
        let dt2 = Quat::from_scalar_vector((-q.vector().dot(second) - dot(dt, dt)) / q.w, second);
        Self::from_derivatives(q, dt, dt2)
    }

    pub fn rotation(self) -> Quat {
        self.q
    }
    pub fn dt(self) -> Quat {
        self.dt
    }
    pub fn dt2(self) -> Quat {
        self.dt2
    }

    /// Angular velocity and acceleration in parent axes.
    pub fn parent(self) -> (Vec3, Vec3) {
        let convert = |d: Quat| (d * self.q.conjugate()).vector() * 2.;
        (convert(self.dt), convert(self.dt2))
    }
    /// Angular velocity and acceleration in local axes.
    pub fn local(self) -> (Vec3, Vec3) {
        let convert = |d: Quat| (self.q.conjugate() * d).vector() * 2.;
        (convert(self.dt), convert(self.dt2))
    }
}

impl MovingFrame {
    /// Convert the angular motion of this frame to quaternion derivatives.
    pub fn quaternion_rate(&self) -> Option<QuaternionRate> {
        QuaternionRate::from_parent(
            self.frame.rotation,
            self.angular_velocity,
            self.angular_acceleration,
        )
    }
}
