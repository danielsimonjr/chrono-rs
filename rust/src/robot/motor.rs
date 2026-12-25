//! Angle and angle rate of a `ChLinkMotorRotation` (`GetMotorAngle`,
//! `GetMotorAngleDt`), shared by the robot models that step their motors.
//!
//! `ChLinkMotorRotation::Update` takes the rotation of the motor frame on
//! body 1 relative to the frame on body 2 (`aframe12`), reads its Z
//! component as a rotation vector and counts whole turns against the angle
//! of the previous update. The rate is the angular velocity of body 1
//! relative to body 2 in the axes of the frame on body 1. Angles are in
//! radians and rates in rad/s.

use crate::drive::Drive;
use crate::kinematics::MovingFrame;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::Body;
use crate::shaft::SetpointState;
use std::f64::consts::{PI, TAU};

/// Reach of one angle drive in rad. Whole turns are taken off the setpoint, so
/// this only has to exceed half a turn and stay below a whole one.
pub(crate) const MOTOR_TRAVEL: f64 = 1.75 * PI;

/// The motor row of a `ChLinkMotorRotationAngle` for any number of turns.
///
/// The residual of the C++ motor is half the turn read from a quaternion, which
/// has a period of two turns, while one [`Drive`] covers less than one turn. The
/// negated quaternion of body 2 shifts the neutral angle of a drive by one turn,
/// so a pair of drives covers the even and the odd turns.
#[derive(Clone, Copy, Debug)]
pub(crate) struct AngleDrive([Drive; 2]);

impl AngleDrive {
    /// Motor of C++ body 1 and body 2 about the world axis `axis`, at zero.
    pub fn new(a: usize, b: usize, axis: Vec3, bodies: &[Body]) -> Option<AngleDrive> {
        let drive = |bodies: &[Body]| Drive::angular_steering(a, b, axis, MOTOR_TRAVEL, bodies);
        let mut turned = bodies.to_vec();
        let q = turned.get(b)?.orientation;
        turned[b].orientation = Quat::new(-q.w, -q.x, -q.y, -q.z);
        Some(AngleDrive([drive(bodies)?, drive(&turned)?]))
    }

    /// The drive of one step that corrects toward the setpoint `held` in rad with
    /// the rate `rate` in rad/s, at the simulation time `time`. `None` for a value
    /// that is not finite.
    pub fn command(&self, held: f64, rate: f64, time: f64) -> Option<Drive> {
        let (mut drive, held) = self.reduced(held);
        // The motor turns frame 1 back by the setpoint about Z, so the turn of body 2
        // relative to body 1 is the negated setpoint.
        let state = held_setpoint(held, -rate, time);
        drive.set_setpoint(state).then_some(drive)
    }

    /// Scalar part of the residual quaternion of the motor at the poses of `bodies`, for the
    /// setpoint `held` in rad.
    pub fn residual_scalar(&self, held: f64, bodies: &[Body]) -> Option<f64> {
        let (drive, held) = self.reduced(held);
        drive.residual_scalar(held, bodies)
    }

    /// The drive that covers the turn of the setpoint `held`, and the turn of body 2 relative
    /// to body 1 that it holds.
    fn reduced(&self, held: f64) -> (Drive, f64) {
        let turns = (held / TAU).round();
        let odd = usize::from(turns.rem_euclid(2.) == 1.);
        (self.0[odd], turns * TAU - held)
    }
}

/// State of a `ChFunctionSetpoint` that holds `value` with the rate `rate` at `time`.
pub(crate) fn held_setpoint(value: f64, rate: f64, time: f64) -> SetpointState {
    SetpointState {
        value,
        rate,
        clock: time,
        last_x: time,
        updated: Some(value),
    }
}

/// Bodies and joint frames of one rotation motor, with the angle that the
/// last update counted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct MotorGauge {
    /// C++ body 1 and body 2.
    pub bodies: (usize, usize),
    /// Motor frame in the center of mass frame of body 1.
    pub first: Frame,
    /// Motor frame in the center of mass frame of body 2.
    pub second: Frame,
    /// Angle of the last update in rad, counted over whole turns.
    pub angle: f64,
    /// True for a motor that travels along the axis instead of turning.
    pub travel: bool,
}

impl Default for MotorGauge {
    fn default() -> Self {
        MotorGauge {
            bodies: (0, 0),
            first: Frame::IDENTITY,
            second: Frame::IDENTITY,
            angle: 0.,
            travel: false,
        }
    }
}

impl MotorGauge {
    /// Gauge of a motor between bodies `a` (C++ body 1) and `b` (body 2)
    /// with both frames at the world frame `frame`, as `Initialize` places
    /// them. The angle starts at zero. `None` for a missing body.
    pub fn new(a: usize, b: usize, frame: Frame, bodies: &[Body]) -> Option<MotorGauge> {
        Some(MotorGauge {
            bodies: (a, b),
            first: bodies.get(a)?.frame().inverse() * frame,
            second: bodies.get(b)?.frame().inverse() * frame,
            angle: 0.,
            travel: false,
        })
    }

    /// Rotation of the frame on body 1 relative to the frame on body 2.
    pub fn relative(&self, bodies: &[Body]) -> Option<Quat> {
        let [a, b] = [self.bodies.0, self.bodies.1].map(|i| bodies.get(i).map(Body::frame));
        self.relative_turn(a?, b?)
    }

    fn relative_turn(&self, a: Frame, b: Frame) -> Option<Quat> {
        let q =
            (b.rotation * self.second.rotation).conjugate() * (a.rotation * self.first.rotation);
        q.is_finite().then_some(q)
    }

    /// [`Self::counted`] at the center of mass frames `poses` of all bodies.
    pub fn turn(&self, poses: &[Frame]) -> Option<f64> {
        let (a, b) = (poses.get(self.bodies.0)?, poses.get(self.bodies.1)?);
        let rotation = self.relative_turn(*a, *b)?;
        Some(self.count(rotation))
    }

    fn count(&self, rotation: Quat) -> f64 {
        unwrap_turns(self.angle, rotation.rotation_vector().map_or(0., |r| r.z))
    }

    /// The angle that `Update` counts at the current poses, from the angle
    /// of the last update. `None` when a pose is not finite.
    pub fn counted(&self, bodies: &[Body]) -> Option<f64> {
        Some(self.count(self.relative(bodies)?))
    }

    /// Motion of the frame on body 1 in the frame on body 2 (`aframe12`), with the
    /// velocities and accelerations of the last step. A fixed body does not move.
    pub fn relative_motion(&self, bodies: &[Body]) -> Option<MovingFrame> {
        let frame = |i: usize, local: Frame| {
            let body = bodies.get(i)?;
            let motion = if body.fixed {
                body.frame().into()
            } else {
                body.moving_frame()
            };
            Some(motion.to_world(local.into()))
        };
        let first = frame(self.bodies.0, self.first)?;
        let motion = frame(self.bodies.1, self.second)?.to_local(first);
        motion.is_finite().then_some(motion)
    }

    /// `GetMotorAngleDt2`: the angular acceleration of the relative motion about the Z
    /// axis of the frame on body 1, in rad/s^2.
    pub fn angular_acceleration(&self, bodies: &[Body]) -> Option<f64> {
        let motion = self.relative_motion(bodies)?;
        let to_local = motion.frame.rotation.conjugate();
        Some(to_local.rotate(motion.angular_acceleration).z)
    }

    /// `GetMotorAngleDt` at the current state: the angular velocity of body
    /// 1 relative to body 2 about the Z axis of the frame on body 1. A fixed
    /// body does not turn. `None` when a state is not finite.
    pub fn rate(&self, bodies: &[Body]) -> Option<f64> {
        let spin = |i: usize| {
            bodies.get(i).map(|body| {
                if body.fixed {
                    Vec3::ZERO
                } else {
                    body.angular_velocity
                }
            })
        };
        let q1 = bodies.get(self.bodies.0)?.frame().rotation * self.first.rotation;
        let omega = q1
            .conjugate()
            .rotate(spin(self.bodies.0)? - spin(self.bodies.1)?)
            .z;
        omega.is_finite().then_some(omega)
    }
}

/// Turn counting of `ChLinkMotorRotation::Update`: the new rotation in
/// (-pi, pi] placed on the turn of the last angle, or on the neighbouring
/// turn when that is closer.
pub(crate) fn unwrap_turns(last: f64, rotation: f64) -> f64 {
    let last_rot = libm_remainder(last, TAU);
    let turns = last - last_rot;
    let new_rot = libm_remainder(rotation, TAU);
    let mut angle = turns + new_rot;
    if (new_rot + TAU - last_rot).abs() < (new_rot - last_rot).abs() {
        angle = turns + new_rot + TAU;
    }
    if (new_rot - TAU - last_rot).abs() < (new_rot - last_rot).abs() {
        angle = turns + new_rot - TAU;
    }
    angle
}

/// IEEE `remainder(x, y)` for a positive `y`: `x - n y` with `n` the
/// integer nearest to `x / y`, ties to even. The truncated remainder is
/// exact, and so is the shift by `y` (Sterbenz).
pub(crate) fn libm_remainder(x: f64, y: f64) -> f64 {
    let r = x % y;
    let half = 0.5 * y;
    let odd = |r: f64| ((x - r) / y).rem_euclid(2.) == 1.;
    if r > half || (r == half && odd(r)) {
        r - y
    } else if r < -half || (r == -half && odd(r)) {
        r + y
    } else {
        r
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn remainder_rounds_to_even_and_turns_are_counted() {
        assert_eq!(libm_remainder(3.5 * TAU, TAU), -0.5 * TAU);
        assert_eq!(libm_remainder(2.5 * TAU, TAU), 0.5 * TAU);
        assert_eq!(libm_remainder(-0.75 * TAU, TAU), 0.25 * TAU);
        assert_eq!(libm_remainder(0.25, TAU), 0.25);
        let past = unwrap_turns(PI - 0.1, -PI + 0.1);
        assert!((past - (PI + 0.1)).abs() < 1e-15);
        let back = unwrap_turns(past, PI - 0.1);
        assert!((back - (PI - 0.1)).abs() < 1e-15);
        let turns = unwrap_turns(3. * TAU + 0.2, 0.3);
        assert!((turns - (3. * TAU + 0.3)).abs() < 1e-14);
        let below = unwrap_turns(-PI + 0.05, PI - 0.05);
        assert!((below - (-PI - 0.05)).abs() < 1e-15);
    }

    #[test]
    fn gauge_reads_the_relative_turn_and_rate() {
        let mut a = Body::new(1., Vec3::ZERO).unwrap();
        let mut b = Body::new(1., Vec3::new(1., 0., 0.)).unwrap();
        b.orientation = Quat::from_axis_angle(Vec3::X, 0.5);
        let frame = Frame::new(Vec3::new(0.5, 0., 0.), Quat::from_axis_angle(Vec3::X, 0.25));
        let mut bodies = vec![a.clone(), b.clone()];
        let gauge = MotorGauge::new(0, 1, frame, &bodies).unwrap();
        assert!(gauge.counted(&bodies).unwrap().abs() < 1e-15);
        // Body 1 turns 0.75 about the frame Z axis and spins at 2 rad/s about it.
        let axis = frame.rotation.rotate(Vec3::Z);
        a.orientation = Quat::from_axis_angle(axis, 0.75);
        a.angular_velocity = 2. * axis;
        b.fixed = true;
        b.angular_velocity = Vec3::new(5., 5., 5.);
        bodies = vec![a, b];
        assert!((gauge.counted(&bodies).unwrap() - 0.75).abs() < 1e-14);
        assert!((gauge.rate(&bodies).unwrap() - 2.).abs() < 1e-14);
        assert!(gauge.relative(&bodies[..1]).is_none());
    }
}
