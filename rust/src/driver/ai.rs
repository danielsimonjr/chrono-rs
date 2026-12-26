//! `ChAIDriver`: pedals from a commanded longitudinal acceleration, steering
//! from the wheel angles that an autonomy stack reports.

use super::{DriverInputs, SpeedController};
use crate::{functions::Interpolator, kinematics::MovingFrame, vehicle_json::Object};

/// Longitudinal acceleration in m/s², wheel angles in radians, speeds in m/s
/// and times in seconds.
///
/// The target speed integrates the commanded acceleration from the previous
/// call. A time that does not exceed the previous one restarts the integration
/// interval at time zero, as in Chrono. The pedals come from a speed PID: a
/// positive output is throttle, a negative output reduces the throttle while it
/// exceeds the threshold, and brakes otherwise.
#[derive(Clone, Debug)]
pub struct AiDriver {
    pid: SpeedController,
    target_speed: f64,
    last_time: f64,
    last_speed: f64,
    steering: f64,
    throttle: f64,
    brake: f64,
    throttle_threshold: f64,
    steering_map: Option<SteeringMap>,
}

/// `CalculateSteering` of the drivers that the port has: the steering input for a front wheel angle in radians.
#[derive(Clone, Debug)]
enum SteeringMap {
    /// `AIDriver`: the table of its file.
    Table(Interpolator),
    /// `Sedan_AIDriver`: the angle over this one, without a limit.
    Linear(f64),
}

impl AiDriver {
    /// Speed PID gains in P, I, D order. Chrono starts with zero gains.
    pub fn new(gains: [f64; 3]) -> Option<Self> {
        Some(Self {
            pid: SpeedController::new(gains)?,
            target_speed: 0.,
            last_time: 0.,
            last_speed: 0.,
            steering: 0.,
            throttle: 0.,
            brake: 0.,
            throttle_threshold: 0.2,
            steering_map: None,
        })
    }

    /// `sedan::Sedan_AIDriver`: a proportional speed gain of 0.8, a throttle threshold of 0.2 and a steering input of
    /// the front wheel angle over 0.63 rad; the rear angle is not used and the input can exceed 1.
    pub fn sedan() -> Self {
        Self {
            pid: SpeedController::new([0.8, 0., 0.]).expect("finite gains"),
            target_speed: 0.,
            last_time: 0.,
            last_speed: 0.,
            steering: 0.,
            throttle: 0.,
            brake: 0.,
            throttle_threshold: 0.2,
            steering_map: Some(SteeringMap::Linear(0.63)),
        }
    }

    /// Read the file of `AIDriver`: `Speed Controller` (`Kp`, `Ki`, `Kd`,
    /// `Threshold Throttle`) and the `Steering Map` from front wheel angle
    /// in radians to steering input. The map is piecewise linear and holds its
    /// end values outside the table, like a `ChFunctionInterp` without
    /// extrapolation.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let speed = root.object("Speed Controller")?;
        let mut driver = Self::new([
            speed.number("Kp")?,
            speed.number("Ki")?,
            speed.number("Kd")?,
        ])?;
        if !driver.set_throttle_threshold(speed.number("Threshold Throttle")?) {
            return None;
        }
        let points: Vec<(f64, f64)> = match root.pairs("Steering Map") {
            Some(pairs) => pairs.iter().map(|p| (p[0], p[1])).collect(),
            None => root
                .table("Steering Map")?
                .iter()
                .map(|row| match row.as_slice() {
                    [angle, value] => Some((*angle, *value)),
                    _ => None,
                })
                .collect::<Option<_>>()?,
        };
        driver.steering_map = Some(SteeringMap::Table(Interpolator::new(points, false)?));
        Some(driver)
    }

    /// Steering input that the steering map gives for a front wheel angle, or
    /// `None` for a driver that has no map.
    pub fn steering_for(&self, front_axle_angle: f64) -> Option<f64> {
        let value = match self.steering_map.as_ref()? {
            SteeringMap::Table(map) => map.value_slope(front_axle_angle).0,
            SteeringMap::Linear(largest) => front_axle_angle / largest,
        };
        value.is_finite().then_some(value)
    }

    pub fn set_speed_controller_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        self.pid.set_gains(kp, ki, kd)
    }

    pub fn set_throttle_threshold(&mut self, threshold: f64) -> bool {
        if !threshold.is_finite() {
            return false;
        }
        self.throttle_threshold = threshold;
        true
    }

    pub fn target_speed(&self) -> f64 {
        self.target_speed
    }

    /// Clear the speed PID history.
    pub fn reset(&mut self) {
        self.pid.clear();
    }

    /// Update the target speed and the steering. `steering` receives the front
    /// and rear wheel angles and returns the normalized steering input, as the
    /// virtual `CalculateSteering` does. A nonfinite argument or result leaves
    /// the driver unchanged.
    pub fn synchronize(
        &mut self,
        time: f64,
        long_acc: f64,
        front_axle_angle: f64,
        rear_axle_angle: f64,
        steering: impl FnOnce(f64, f64) -> f64,
    ) -> Option<()> {
        if ![time, long_acc, front_axle_angle, rear_axle_angle]
            .into_iter()
            .all(f64::is_finite)
        {
            return None;
        }
        let from = if time <= self.last_time {
            0.
        } else {
            self.last_time
        };
        let target = self.last_speed + long_acc * (time - from);
        let angle = steering(front_axle_angle, rear_axle_angle);
        if !(target.is_finite() && angle.is_finite()) {
            return None;
        }
        self.target_speed = target;
        self.last_time = time;
        self.last_speed = target;
        self.steering = angle;
        Some(())
    }

    /// One pedal update from the forward speed of the reference frame.
    /// The steering is the value from the last [Self::synchronize].
    pub fn advance(&mut self, reference: MovingFrame, step: f64) -> Option<DriverInputs> {
        if !reference.is_finite() || !step.is_finite() || step <= 0. {
            return None;
        }
        // The time only labels data collection, which this driver keeps off.
        let mut pid = self.pid.clone();
        let out = pid
            .advance(&reference, self.target_speed, self.last_time, step)?
            .clamp(-1., 1.);
        if out > 0. {
            (self.brake, self.throttle) = (0., out);
        } else if self.throttle > self.throttle_threshold {
            (self.brake, self.throttle) = (0., 1. + out);
        } else {
            (self.brake, self.throttle) = (-out, 0.);
        }
        self.pid = pid;
        Some(self.inputs())
    }

    pub fn inputs(&self) -> DriverInputs {
        DriverInputs {
            steering: self.steering,
            throttle: self.throttle,
            brake: self.brake,
            clutch: 0.,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    fn moving(speed: f64) -> MovingFrame {
        MovingFrame {
            velocity: Vec3::X * speed,
            ..MovingFrame::default()
        }
    }

    #[test]
    fn target_speed_integrates_acceleration_and_restarts_on_time_reversal() {
        let mut d = AiDriver::new([1., 0., 0.]).unwrap();
        d.synchronize(0., 2., 0.1, 0.2, |f, r| f - r).unwrap();
        assert_eq!(d.target_speed(), 0.);
        d.synchronize(0.5, 2., 0.1, 0.2, |f, r| f - r).unwrap();
        d.synchronize(1., 2., 0.1, 0.25, |f, r| f - r).unwrap();
        assert_eq!(d.target_speed(), 2.);
        assert!((d.inputs().steering + 0.15).abs() < 1e-15);
        // The interval restarts at time zero: 2 + 2 * 0.25.
        d.synchronize(0.25, 2., 0., 0., |_, _| 0.).unwrap();
        assert_eq!(d.target_speed(), 2.5);
    }

    #[test]
    fn pedals_follow_the_pid_output_sign() {
        let mut d = AiDriver::new([0.5, 0., 0.]).unwrap();
        d.synchronize(1., 4., 0., 0., |_, _| 0.).unwrap();
        // Target 4, speed 2, output 1 after clamping: full throttle.
        let u = d.advance(moving(2.), 0.1).unwrap();
        assert_eq!((u.throttle, u.brake), (1., 0.));
        // Output -1.5 clamps to -1: throttle falls to 1 + (-1) = 0 while above 0.2.
        let u = d.advance(moving(7.), 0.1).unwrap();
        assert_eq!((u.throttle, u.brake), (0., 0.));
        // Now the throttle is below the threshold, so the brake engages.
        let u = d.advance(moving(5.), 0.1).unwrap();
        assert!((u.brake - 0.5).abs() < 1e-12 && u.throttle == 0.);
    }

    #[test]
    fn invalid_input_leaves_the_driver_unchanged() {
        let mut d = AiDriver::new([1., 0., 0.]).unwrap();
        d.synchronize(1., 1., 0., 0., |_, _| 0.25).unwrap();
        assert!(d.synchronize(2., f64::NAN, 0., 0., |_, _| 0.).is_none());
        assert!(d.synchronize(2., 1., 0., 0., |_, _| f64::NAN).is_none());
        assert_eq!((d.target_speed(), d.inputs().steering), (1., 0.25));
        assert!(d.advance(moving(f64::NAN), 0.1).is_none());
        assert!(d.advance(moving(0.), 0.).is_none());
        assert!(AiDriver::new([f64::NAN, 0., 0.]).is_none());
    }
}
