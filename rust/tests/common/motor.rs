//! Closed form of a ChLinkMotorRotationAngle that follows a ChFunctionSetpoint: the angle and the angular speed of a body
//! that the motor holds to a single hinge, one step at a time. The speed of a step is the backward difference of the
//! setpoint, minus twice the residual per second clamped at 0.6, all divided by the scalar part of the residual. With a
//! ChFunctionSetpoint the residual is the one of the last Update, which holds the setpoint of the previous step (the
//! first step updates afresh), as DoStepDynamics alone does without contacts (`Drive::set_stale_residual`).
#![allow(dead_code)]
pub struct Motor {
    pub angle: f64,
    pub speed: f64,
    dt: f64,
    target: Option<f64>,
    feed_forward: bool,
}

impl Motor {
    pub fn new(dt: f64) -> Self {
        Self {
            angle: 0.,
            speed: 0.,
            dt,
            target: None,
            feed_forward: true,
        }
    }

    /// The same motor with a ChFunctionConst: the command has no rate.
    pub fn constant(dt: f64) -> Self {
        Self {
            feed_forward: false,
            ..Self::new(dt)
        }
    }

    /// Advance one step towards the signed target angle in radians and return the new angle.
    pub fn step(&mut self, target: f64) -> f64 {
        let rate = self
            .target
            .filter(|_| self.feed_forward)
            .map_or(0., |t| (target - t) / self.dt);
        let held = self.target.filter(|_| self.feed_forward).unwrap_or(target);
        let half = 0.5 * (self.angle - held);
        self.speed = (rate - 2. * (half.sin() / self.dt).clamp(-0.6, 0.6)) / half.cos();
        self.angle += self.speed * self.dt;
        self.target = Some(target);
        self.angle
    }
}
