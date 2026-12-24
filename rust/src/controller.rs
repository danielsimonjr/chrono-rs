// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Time-based PID controller from `src/chrono/utils/ChControllers.cpp`.
//! The input is the signed tracking error. The caller supplies absolute
//! simulation time in seconds. Path steering follows Chrono::Vehicle's
//! step-based controller with an independent tracking history.

mod monitor;
mod path;
mod steering;
pub use monitor::{LaneChangeMonitor, LaneChangeSample};
pub(crate) use path::Polyline;
pub use path::{
    PathSteeringPp, PathSteeringSr, PathSteeringStanley, PathSteeringXt, RecordedSteering,
    SteeringController,
};
pub use steering::{PathSteering, SteeringSample};

#[derive(Clone, Copy, Debug)]
pub struct Pid {
    gains: [f64; 3],
    time: f64,
    error: f64,
    integral: f64,
    terms: [f64; 3],
}

impl Default for Pid {
    fn default() -> Self {
        Self {
            gains: [1., 0., 0.],
            time: 0.,
            error: 0.,
            integral: 0.,
            terms: [0.; 3],
        }
    }
}

impl Pid {
    pub fn new(kp: f64, ki: f64, kd: f64) -> Option<Self> {
        let mut pid = Self::default();
        pid.set_gains(kp, ki, kd).then_some(pid)
    }

    /// Retune without clearing the integral or changing the last output.
    /// Invalid gains are rejected together.
    pub fn set_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        let gains = [kp, ki, kd];
        if !gains.into_iter().all(f64::is_finite) {
            return false;
        }
        self.gains = gains;
        true
    }

    /// Return to time zero with zero error history, retaining all gains.
    pub fn reset(&mut self) {
        *self = Self {
            gains: self.gains,
            ..Self::default()
        };
    }

    /// Weighted proportional, integral and derivative contributions from
    /// the most recent update, in that order.
    pub fn terms(&self) -> [f64; 3] {
        self.terms
    }

    pub fn output(&self) -> f64 {
        self.terms.iter().sum()
    }

    /// Apply finite actuator limits after the PID update. Saturation
    /// leaves the raw output, derivative and integral history intact.
    pub fn update_limited(&mut self, error: f64, time: f64, lower: f64, upper: f64) -> Option<f64> {
        if !lower.is_finite() || !upper.is_finite() || lower > upper {
            return None;
        }
        Some(self.update(error, time)?.clamp(lower, upper))
    }

    /// Advance to an absolute timestamp using trapezoidal integration and a
    /// backward difference. Repeated timestamps, including the initial time
    /// zero, return the cached output. A time reversal resets and returns zero.
    /// Nonfinite inputs or arithmetic overflow return None without advancing.
    pub fn update(&mut self, error: f64, time: f64) -> Option<f64> {
        if !time.is_finite() || !error.is_finite() {
            return None;
        }
        if time < self.time {
            self.reset();
            return Some(0.);
        }
        if time == self.time {
            return Some(self.output());
        }

        let dt = time - self.time;
        let derivative = (error - self.error) / dt;
        let integral = self.integral + (error + self.error) * 0.5 * dt;
        let [kp, ki, kd] = self.gains;
        let terms = [kp * error, ki * integral, kd * derivative];
        let output: f64 = terms.iter().sum();
        if !output.is_finite() {
            return None;
        }
        self.time = time;
        self.error = error;
        self.integral = integral;
        self.terms = terms;
        Some(output)
    }
}

mod checkpoint;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn irregular_timestamps_and_weighted_terms() {
        let mut pid = Pid::new(2., 3., 4.).unwrap();
        assert_eq!(pid.update(2., 0.5), Some(21.5));
        assert_eq!(pid.terms(), [4., 1.5, 16.]);
        assert_eq!(pid.update(-1., 2.), Some(-6.25));
        assert_eq!(pid.terms(), [-2., 3.75, -8.]);
    }

    #[test]
    fn repeated_time_does_not_consume_error() {
        let mut pid = Pid::new(0., 1., 1.).unwrap();
        assert_eq!(pid.update(5., 0.), Some(0.));
        assert_eq!(pid.update(2., 1.), Some(3.));
        assert_eq!(pid.update(20., 1.), Some(3.));
        assert_eq!(pid.update(2., 2.), Some(3.));
        assert_eq!(pid.terms(), [0., 3., 0.]);
    }

    #[test]
    fn backwards_time_and_explicit_reset_preserve_gains() {
        let mut pid = Pid::new(3., 2., 1.).unwrap();
        assert_eq!(pid.update(1., 1.), Some(5.));
        assert_eq!(pid.update(10., 0.5), Some(0.));
        assert_eq!(pid.terms(), [0.; 3]);
        assert_eq!(pid.update(1., 1.), Some(5.));
        pid.reset();
        assert_eq!(pid.output(), 0.);
        assert_eq!(pid.update(1., 1.), Some(5.));
    }

    #[test]
    fn invalid_steps_and_retuning_preserve_history() {
        assert!(Pid::new(f64::NAN, 0., 1.).is_none());
        let mut pid = Pid::default();
        assert_eq!(pid.update(2., 1.), Some(2.));
        assert!(pid.set_gains(0., 2., 0.));
        assert!(!pid.set_gains(0., f64::INFINITY, 1.));
        assert_eq!(pid.update(1., f64::NAN), None);
        assert_eq!(pid.update(f64::MAX, 4.), None);
        assert_eq!(pid.output(), 2.);
        assert_eq!(pid.update(2., 2.), Some(6.));
    }
}
