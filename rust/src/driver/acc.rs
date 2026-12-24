//! `ChAdaptiveSpeedController` and `ChPathFollowerACCDriver`: cruise control
//! that slows the vehicle to keep a time gap to the vehicle ahead.

use super::{log::DataLog, pedals, speed::forward_speed, DriverFeedback};
use crate::{controller::PathSteering, kinematics::MovingFrame, vehicle_json::Object};

/// Speed controller with a following-distance limit. Speeds are in m/s,
/// distances in metres and times in seconds.
///
/// The equivalent speed that the distance allows is `d_scaled / time_gap`
/// with the distance scaled so that it is 0 at the minimum distance and equals
/// the desired gap at the desired gap `target_speed / time_gap`. The C++ code
/// evaluates `(gap * d - d_min) / (gap - d_min)`, which does not have those
/// two values. This port evaluates `gap * (d - d_min) / (gap - d_min)`. A
/// distance not above the minimum distance applies full braking, as the C++
/// comment says. The C++ code compares the scaled distance instead.
/// [Self::set_compiled_quirks] gives both C++ results
/// (ChAdaptiveSpeedController.cpp:89 and :115).
#[derive(Clone, Debug)]
pub struct AdaptiveSpeedController {
    gains: [f64; 3],
    compiled_quirks: bool,
    speed: f64,
    err: f64,
    integral: f64,
    /// Data collection: time, target speed and measured speed of each advance.
    pub log: DataLog,
}

/// The state of [AdaptiveSpeedController] after a step that is not yet taken.
struct SpeedStep {
    output: f64,
    speed: f64,
    err: f64,
    integral: f64,
}

impl AdaptiveSpeedController {
    /// Gains in P, I, D order.
    pub fn new(gains: [f64; 3]) -> Option<Self> {
        gains.into_iter().all(f64::is_finite).then_some(Self {
            gains,
            compiled_quirks: false,
            speed: 0.,
            err: 0.,
            integral: 0.,
            log: DataLog::default(),
        })
    }

    /// Read `Gains` with `Kp`, `Ki` and `Kd`.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let g = root.object("Gains")?;
        Self::new([g.number("Kp")?, g.number("Ki")?, g.number("Kd")?])
    }

    pub fn set_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        match Self::new([kp, ki, kd]) {
            Some(fresh) => {
                self.gains = fresh.gains;
                true
            }
            None => false,
        }
    }

    /// With `true`, the distance scaling `(gap * d - d_min) / (gap - d_min)`
    /// and the braking test on the scaled distance of the compiled C++ code;
    /// with `false` (the default), the documented scaling and the test on
    /// the measured distance.
    pub fn set_compiled_quirks(&mut self, compiled_quirks: bool) {
        self.compiled_quirks = compiled_quirks;
    }

    /// Whether the compiled C++ scaling is used.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// Forward speed at the last reset or advance.
    pub fn current_speed(&self) -> f64 {
        self.speed
    }

    /// Take the current forward speed and clear the error history.
    pub fn reset(&mut self, frame: &MovingFrame) -> Option<()> {
        let speed = forward_speed(frame);
        if !frame.is_finite() || !speed.is_finite() {
            return None;
        }
        (self.speed, self.err, self.integral) = (speed, 0., 0.);
        Some(())
    }

    /// Return the unclamped controller output, or -1 when the following
    /// distance is not above the minimum. `time_gap` and `step` must be
    /// positive. `time` is the simulation time for the data log. A rejected
    /// call leaves the controller unchanged.
    #[allow(clippy::too_many_arguments)]
    pub fn advance(
        &mut self,
        frame: &MovingFrame,
        target_speed: f64,
        time_gap: f64,
        min_distance: f64,
        distance: f64,
        time: f64,
        step: f64,
    ) -> Option<f64> {
        if !time.is_finite() {
            return None;
        }
        let next = self.evaluate(frame, target_speed, time_gap, min_distance, distance, step)?;
        self.commit(&next, target_speed, time);
        Some(next.output)
    }

    fn commit(&mut self, next: &SpeedStep, target_speed: f64, time: f64) {
        self.log.record(&[time, target_speed, next.speed]);
        (self.speed, self.err, self.integral) = (next.speed, next.err, next.integral);
    }

    fn evaluate(
        &self,
        frame: &MovingFrame,
        target_speed: f64,
        time_gap: f64,
        min_distance: f64,
        distance: f64,
        step: f64,
    ) -> Option<SpeedStep> {
        let speed = forward_speed(frame);
        let inputs = [target_speed, time_gap, min_distance, distance, step];
        if !frame.is_finite()
            || !speed.is_finite()
            || !inputs.into_iter().all(f64::is_finite)
            || time_gap <= 0.
            || step <= 0.
        {
            return None;
        }
        let desired_gap = target_speed / time_gap;
        let scaled = if desired_gap > min_distance && self.compiled_quirks {
            (desired_gap * distance - min_distance) / (desired_gap - min_distance)
        } else if desired_gap > min_distance {
            desired_gap * (distance - min_distance) / (desired_gap - min_distance)
        } else {
            distance
        };
        let mut equivalent = scaled / time_gap;
        if equivalent < 0. {
            equivalent = 0.;
        }
        if equivalent > target_speed {
            equivalent = target_speed;
        }
        let err = equivalent - speed;
        let derivative = (err - self.err) / step;
        let integral = self.integral + (err + self.err) * step / 2.;
        let [kp, ki, kd] = self.gains;
        let compared = if self.compiled_quirks {
            scaled
        } else {
            distance
        };
        let output = if compared > min_distance {
            kp * err + ki * integral + kd * derivative
        } else {
            -1.
        };
        if !output.is_finite() {
            return None;
        }
        Some(SpeedStep {
            output,
            speed,
            err,
            integral,
        })
    }
}

/// `ChPathFollowerACCDriver`: PID path steering and adaptive speed control.
#[derive(Clone, Debug)]
pub struct AccDriver {
    steering: PathSteering,
    speed: AdaptiveSpeedController,
    target_speed: f64,
    time_gap: f64,
    min_distance: f64,
    distance: f64,
    throttle: f64,
    throttle_threshold: f64,
}

impl AccDriver {
    /// Speed in m/s, time gap in seconds and distances in metres. The time
    /// gap must be positive.
    pub fn new(
        steering: PathSteering,
        speed: AdaptiveSpeedController,
        target_speed: f64,
        time_gap: f64,
        min_distance: f64,
        distance: f64,
    ) -> Option<Self> {
        let mut driver = Self {
            steering,
            speed,
            target_speed: 0.,
            time_gap: 1.,
            min_distance: 0.,
            distance: 0.,
            throttle: 0.,
            throttle_threshold: 0.2,
        };
        (driver.set_target_speed(target_speed)
            && driver.set_following(time_gap, min_distance)
            && driver.set_distance(distance))
        .then_some(driver)
    }

    pub fn set_target_speed(&mut self, speed: f64) -> bool {
        if !speed.is_finite() {
            return false;
        }
        self.target_speed = speed;
        true
    }

    /// Desired time gap in seconds, positive, and minimum distance in metres.
    pub fn set_following(&mut self, time_gap: f64, min_distance: f64) -> bool {
        if !(time_gap.is_finite() && time_gap > 0. && min_distance.is_finite()) {
            return false;
        }
        (self.time_gap, self.min_distance) = (time_gap, min_distance);
        true
    }

    /// Current distance to the vehicle ahead, in metres.
    pub fn set_distance(&mut self, distance: f64) -> bool {
        if !distance.is_finite() {
            return false;
        }
        self.distance = distance;
        true
    }

    /// Throttle above which a slow-down reduces the throttle instead of braking.
    pub fn set_throttle_threshold(&mut self, threshold: f64) -> bool {
        if !threshold.is_finite() {
            return false;
        }
        self.throttle_threshold = threshold;
        true
    }

    pub fn speed_controller(&self) -> &AdaptiveSpeedController {
        &self.speed
    }

    /// `GetSpeedController`, for its gains and its data log.
    pub fn speed_controller_mut(&mut self) -> &mut AdaptiveSpeedController {
        &mut self.speed
    }

    /// `GetSteeringController`.
    pub fn steering_controller(&self) -> &PathSteering {
        &self.steering
    }

    /// `GetSteeringController`, for its gains and look-ahead distance.
    pub fn steering_controller_mut(&mut self) -> &mut PathSteering {
        &mut self.steering
    }

    /// Reseed the path tracker and clear both controllers. The last
    /// throttle command is kept, as in Chrono.
    pub fn reset(&mut self, reference: MovingFrame) -> Option<()> {
        if !reference.is_finite() || !forward_speed(&reference).is_finite() {
            return None;
        }
        self.steering.reset(reference.frame)?;
        self.speed.reset(&reference)
    }

    /// Evaluate one step at absolute time `time`. Rejected samples leave
    /// the driver unchanged.
    pub fn advance(
        &mut self,
        reference: MovingFrame,
        time: f64,
        step: f64,
    ) -> Option<DriverFeedback> {
        if !time.is_finite() || !reference.is_finite() || !step.is_finite() || step <= 0. {
            return None;
        }
        let next = self.speed.evaluate(
            &reference,
            self.target_speed,
            self.time_gap,
            self.min_distance,
            self.distance,
            step,
        )?;
        let command = next.output.clamp(-1., 1.);
        let tracking = self.steering.advance(reference.frame, step)?;
        let inputs = pedals(
            self.target_speed,
            self.throttle,
            command,
            tracking.steering,
            1.,
            self.throttle_threshold,
        );
        self.speed.commit(&next, self.target_speed, time);
        self.throttle = inputs.throttle;
        Some(DriverFeedback {
            inputs,
            forward_speed: next.speed,
            tracking: Some(tracking),
        })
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
    fn distance_scaling_has_the_documented_end_points() {
        // gap = 20 / 2 = 10 m, minimum 4 m. The scaled distance must be 0 at 4 m
        // and 10 m at 10 m, so the allowed speed is 0 and 5 m/s.
        let mut c = AdaptiveSpeedController::new([1., 0., 0.]).unwrap();
        let v = moving(0.);
        assert_eq!(c.advance(&v, 20., 2., 4., 10., 0., 0.1), Some(5.));
        c.reset(&v).unwrap();
        // 5 m above the minimum is 5/6 of the way to the gap: 10 * 1 / 6 / 2 = 5/6 m/s.
        let out = c.advance(&v, 20., 2., 4., 5., 0., 0.1).unwrap();
        assert!((out - 10. * 1. / 6. / 2.).abs() < 1e-14);
        c.reset(&v).unwrap();
        // At the minimum distance the controller brakes at full effort.
        assert_eq!(c.advance(&v, 20., 2., 4., 4., 0., 0.1), Some(-1.));
        // A far vehicle leaves cruise control: the speed limit is the target.
        c.reset(&v).unwrap();
        assert_eq!(c.advance(&v, 20., 2., 4., 1000., 0., 0.1), Some(20.));
    }

    #[test]
    fn small_gap_uses_the_raw_distance_and_integrates_like_a_pid() {
        let mut c = AdaptiveSpeedController::new([0.5, 0.25, 0.125]).unwrap();
        let v = moving(1.);
        // gap = 3 / 2 = 1.5 m is below the 2 m minimum: no scaling.
        let a = c.advance(&v, 3., 2., 2., 3., 0., 0.5).unwrap();
        // err = min(3 / 2, 3) - 1 = 0.5, integral 0.125, derivative 1.
        assert!((a - (0.25 + 0.03125 + 0.125)).abs() < 1e-15);
        let b = c.advance(&v, 3., 2., 2., 3., 0., 0.5).unwrap();
        assert!((b - (0.25 + 0.25 * 0.375)).abs() < 1e-15);
        assert_eq!(c.current_speed(), 1.);
    }

    #[test]
    fn invalid_input_is_rejected_without_changing_state() {
        let mut c = AdaptiveSpeedController::new([1., 1., 1.]).unwrap();
        let v = moving(2.);
        let first = c.advance(&v, 10., 2., 1., 20., 0., 0.1).unwrap();
        let mut copy = c.clone();
        assert!(c.advance(&v, 10., 0., 1., 20., 0., 0.1).is_none());
        assert!(c.advance(&v, 10., 2., 1., 20., 0., 0.).is_none());
        assert!(c.advance(&v, f64::NAN, 2., 1., 20., 0., 0.1).is_none());
        assert_eq!(
            c.advance(&v, 10., 2., 1., 20., 0., 0.1),
            copy.advance(&v, 10., 2., 1., 20., 0., 0.1)
        );
        assert!(first.is_finite());
        assert!(AdaptiveSpeedController::new([f64::NAN, 0., 0.]).is_none());
    }

    #[test]
    fn gains_are_read_from_the_json_description() {
        let text = include_str!("../../../data/vehicle/generic/driver/SpeedController.json");
        assert!(AdaptiveSpeedController::from_json(text).is_some());
        assert!(AdaptiveSpeedController::from_json("{}").is_none());
    }
}
