//! Stateful motion functions following Chrono's three setpoint classes.
//!
//! Setters return false without changing the history on invalid inputs or
//! numerical overflow. Sampling never advances the history. Copy a setpoint
//! to save both its current state and its backward-difference history.

use crate::math::{Quat, Vec3};

/// The backward difference of ChFunctionSetpoint::SetSetpoint (ChFunctionSetpoint.cpp:42-46): `(value - last) /
/// (x - last_x)` when `x` grew past `last_x`, None otherwise (the call keeps the derivatives). Every setpoint function
/// of the crate takes its rates here: [Setpoint] and the motors' [crate::shaft::SetpointState], whose `x` is the system
/// time summed step by step, as ChSystem sums it.
pub(crate) fn backward_difference(value: f64, last: f64, x: f64, last_x: f64) -> Option<f64> {
    (x > last_x).then(|| (value - last) / (x - last_x))
}

/// Scalar zero-order hold with backward first and second derivatives.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Setpoint {
    held: [f64; 3],
    last: [f64; 3],
}

impl Setpoint {
    /// The value and derivatives that every sample returns: `Y`, `Y_dx` and `Y_dxdx`.
    pub fn held(&self) -> [f64; 3] {
        self.held
    }

    /// Set the value. On repeated or decreasing x, retain the derivatives
    /// but use this call as the reference for the next increasing sample.
    pub fn set(&mut self, value: f64, x: f64) -> bool {
        if !x.is_finite() || !value.is_finite() {
            return false;
        }
        let [last_x, last_value, last_velocity] = self.last;
        if let Some(velocity) = backward_difference(value, last_value, x, last_x) {
            let acceleration =
                backward_difference(velocity, last_velocity, x, last_x).unwrap_or_default();
            if !(x - last_x).is_finite() || !velocity.is_finite() || !acceleration.is_finite() {
                return false;
            }
            self.held = [value, velocity, acceleration];
        } else {
            self.held[0] = value;
        }
        self.last = [x, value, self.held[1]];
        true
    }

    /// Update through a callback, like ChFunctionSetpointCallback.
    pub fn update(&mut self, x: f64, callback: impl FnOnce(f64) -> f64) -> bool {
        x.is_finite() && self.set(callback(x), x)
    }

    /// Override the held sample without changing the difference history.
    pub fn set_with_derivatives(&mut self, value: f64, velocity: f64, acceleration: f64) -> bool {
        if !value.is_finite() || !velocity.is_finite() || !acceleration.is_finite() {
            return false;
        }
        self.held = [value, velocity, acceleration];
        true
    }

    /// Return value, velocity and acceleration at any finite argument.
    pub fn sample(&self, x: f64) -> Option<[f64; 3]> {
        x.is_finite().then_some(self.held)
    }

    /// Start a new history with zero value and derivatives at x.
    pub fn reset(&mut self, x: f64) -> bool {
        if !x.is_finite() {
            return false;
        }
        *self = Self {
            held: [0.; 3],
            last: [x, 0., 0.],
        };
        true
    }
}

/// Extrapolation rules for position and rotation setpoints.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum SetpointMode {
    ZeroOrderHold,
    #[default]
    FirstOrderHold,
    /// Position only. Chrono has no second-order rotation rule.
    SecondOrderHold,
    /// Hold the supplied value and both derivatives until the next update.
    Override,
}

/// Shared sample history for position and rotation.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionSetpoint<T> {
    /// Position only: sample the position as the compiled
    /// `ChFunctionPositionSetpoint::GetPos`, `P + V ds + A ds²`. By default the position
    /// is `P + V ds + A ds² / 2`, whose derivatives are the velocity `V + A ds` and the
    /// acceleration `A` that GetLinVel and GetLinAcc return. A reset keeps the option.
    pub compiled_quirks: bool,
    mode: SetpointMode,
    time: f64,
    value: T,
    velocity: Vec3,
    acceleration: Vec3,
    previous: (f64, T, Vec3),
}

/// Three-dimensional position, linear velocity and linear acceleration.
pub type PositionSetpoint = MotionSetpoint<Vec3>;
/// Unit quaternion, local angular velocity and local angular acceleration.
pub type RotationSetpoint = MotionSetpoint<Quat>;

impl<T: Copy + Default> MotionSetpoint<T> {
    pub fn mode(&self) -> SetpointMode {
        self.mode
    }

    /// The stored value, velocity and acceleration: `P`, `P_ds` and `P_dsds`, or `Q`, `W`
    /// and `A`.
    pub fn stored(&self) -> (T, Vec3, Vec3) {
        (self.value, self.velocity, self.acceleration)
    }

    /// Reset motion and history at s, preserving the current mode.
    pub fn reset(&mut self, s: f64) -> bool {
        if !s.is_finite() {
            return false;
        }
        *self = Self {
            compiled_quirks: self.compiled_quirks,
            mode: self.mode,
            time: s,
            ..Self::default()
        };
        true
    }

    fn override_with(&mut self, value: T, velocity: Vec3, acceleration: Vec3) -> bool {
        if !velocity.is_finite() || !acceleration.is_finite() {
            return false;
        }
        self.mode = SetpointMode::Override;
        self.value = value;
        self.velocity = velocity;
        self.acceleration = acceleration;
        true
    }

    // Scroll only for a later time. Repeated calls replace the current
    // sample and recompute derivatives from the same previous sample.
    fn candidate(&self, value: T, s: f64) -> Self {
        let previous = if s > self.time {
            (self.time, self.value, self.velocity)
        } else {
            self.previous
        };
        Self {
            time: s,
            value,
            compiled_quirks: self.compiled_quirks,
            mode: self.mode,
            previous,
            ..Self::default()
        }
    }
}

impl PositionSetpoint {
    /// Changes how future samples are computed. Existing rates are retained.
    pub fn set_mode(&mut self, mode: SetpointMode) -> bool {
        self.mode = mode;
        true
    }

    pub fn set(&mut self, value: Vec3, s: f64) -> bool {
        if !s.is_finite() || !value.is_finite() {
            return false;
        }
        let mut next = self.candidate(value, s);
        let (time, old, velocity) = next.previous;
        if s > time
            && matches!(
                self.mode,
                SetpointMode::FirstOrderHold | SetpointMode::SecondOrderHold
            )
        {
            let dt = s - time;
            next.velocity = (value - old) / dt;
            if self.mode == SetpointMode::SecondOrderHold {
                next.acceleration = (next.velocity - velocity) / dt;
            }
            if !dt.is_finite() || !next.velocity.is_finite() || !next.acceleration.is_finite() {
                return false;
            }
        }
        *self = next;
        true
    }

    pub fn set_with_derivatives(
        &mut self,
        value: Vec3,
        velocity: Vec3,
        acceleration: Vec3,
    ) -> bool {
        value.is_finite() && self.override_with(value, velocity, acceleration)
    }

    /// Returns position (m), velocity (m/s) and acceleration (m/s²) at s. The quadratic
    /// term is `A ds² / 2`, or `A ds²` with [`MotionSetpoint::compiled_quirks`] as the
    /// C++ GetPos writes it (`ChFunctionPositionSetpoint.cpp`, GetPos).
    pub fn sample(&self, s: f64) -> Option<(Vec3, Vec3, Vec3)> {
        if !s.is_finite() {
            return None;
        }
        let mut p = self.value;
        let mut v = self.velocity;
        let a = self.acceleration;
        if self.mode != SetpointMode::Override {
            let dt = s - self.time;
            p += v * dt;
            let half = if self.compiled_quirks { 1. } else { 0.5 };
            p += a * (half * (dt * dt));
            v += a * dt;
        }
        (p.is_finite() && v.is_finite()).then_some((p, v, a))
    }
}

fn unit(q: Quat) -> bool {
    (q.norm() - 1.).abs() <= 1e-9
}

impl RotationSetpoint {
    pub fn set_mode(&mut self, mode: SetpointMode) -> bool {
        if mode == SetpointMode::SecondOrderHold {
            return false;
        }
        self.mode = mode;
        true
    }

    /// Use ChQuaternion::GetRotVec on the local relative rotation. Quaternion
    /// signs are significant because the rotation can exceed a half turn.
    pub fn set(&mut self, value: Quat, s: f64) -> bool {
        if !s.is_finite() || !unit(value) {
            return false;
        }
        let mut next = self.candidate(value, s);
        let (time, old, _) = next.previous;
        if s > time && self.mode == SetpointMode::FirstOrderHold {
            let dt = s - time;
            let q = old.conjugate() * value;
            let sin2 = q.vector().norm_squared();
            let scale = if sin2 > 1e-30 {
                let sin = sin2.sqrt();
                2. * sin.atan2(q.w) / sin
            } else {
                2.
            };
            next.velocity = q.vector() * scale / dt;
            if !dt.is_finite() || !next.velocity.is_finite() {
                return false;
            }
        }
        *self = next;
        true
    }

    /// Supply a unit quaternion and both angular derivatives in local axes.
    pub fn set_with_derivatives(
        &mut self,
        value: Quat,
        velocity: Vec3,
        acceleration: Vec3,
    ) -> bool {
        unit(value) && self.override_with(value, velocity, acceleration)
    }

    /// Return orientation, local angular velocity and local angular acceleration.
    pub fn sample(&self, s: f64) -> Option<(Quat, Vec3, Vec3)> {
        if !s.is_finite() {
            return None;
        }
        let mut q = self.value;
        if self.mode != SetpointMode::Override {
            let v = self.velocity * (s - self.time);
            let theta2 = v.norm_squared();
            let (w, scale) = if theta2 > 1e-30 {
                let theta = theta2.sqrt();
                let (sin, cos) = (theta / 2.).sin_cos();
                (cos, sin / theta)
            } else {
                (1., 0.5)
            };
            let d = v * scale;
            q = q * Quat::new(w, d.x, d.y, d.z);
        }
        q.is_finite()
            .then_some((q, self.velocity, self.acceleration))
    }
}
