//! `ChSpeedController` and `ChSpeedControllerPID` of
//! `src/chrono_vehicle/utils/ChSpeedController.cpp`: a PID loop on the error
//! between a target speed and the forward speed of the vehicle reference frame.

use crate::{
    cxx_text::scientific_point, kinematics::MovingFrame, math::Vec3, vehicle_json::Object,
};

/// ChSpeedControllerPID. Speeds are in m/s, times in seconds. The output is
/// the unclamped PID value `Kp e + Ki ∫e + Kd ė`, with a backward-difference
/// derivative and a trapezoidal integral of `e = target - speed`; the drivers
/// clamp it to [-1, 1]. Chrono starts with zero gains (no control).
///
/// Data collection appends `time`, `target_speed` and the measured speed of
/// each advance, as the C++ ChWriterCSV does: tab after every value,
/// `std::scientific` and `std::showpos` with 6 digits. Unlike the C++ log,
/// which grows without limit, the log keeps the first
/// [SpeedController::MAX_LOG_LINES] rows and drops later ones.
#[derive(Clone, Debug, Default)]
pub struct SpeedController {
    gains: [f64; 3],
    speed: f64,
    err: f64,
    errd: f64,
    erri: f64,
    log: Option<String>,
    lines: usize,
    collect: bool,
}

/// Velocity of the reference origin along the local +X axis.
pub(crate) fn forward_speed(frame: &MovingFrame) -> f64 {
    frame
        .velocity
        .dot(frame.frame.rotation.normalized().rotate(Vec3::X))
}

impl SpeedController {
    /// Largest row count of the data log (at most 46 bytes a row, 6 MiB).
    pub const MAX_LOG_LINES: usize = 1 << 17;

    /// Gains in P, I, D order.
    pub fn new(gains: [f64; 3]) -> Option<Self> {
        gains.into_iter().all(f64::is_finite).then(|| Self {
            gains,
            ..Self::default()
        })
    }

    /// Read `Gains` with `Kp`, `Ki` and `Kd`, as the file constructor does.
    pub fn from_json(text: &str) -> Option<Self> {
        let root = Object::parse_tabulated(text)?;
        let g = root.object("Gains")?;
        Self::new([g.number("Kp")?, g.number("Ki")?, g.number("Kd")?])
    }

    /// SetGains; non-finite gains are rejected and leave the gains unchanged.
    pub fn set_gains(&mut self, kp: f64, ki: f64, kd: f64) -> bool {
        let gains = [kp, ki, kd];
        if !gains.into_iter().all(f64::is_finite) {
            return false;
        }
        self.gains = gains;
        true
    }

    pub fn gains(&self) -> [f64; 3] {
        self.gains
    }

    /// GetCurrentSpeed: the forward speed at the last reset or advance.
    pub fn current_speed(&self) -> f64 {
        self.speed
    }

    /// Error, its derivative and its integral after the last advance.
    pub fn error_terms(&self) -> [f64; 3] {
        [self.err, self.errd, self.erri]
    }

    /// Reset: take the forward speed of the frame and clear the error history.
    pub fn reset(&mut self, frame: &MovingFrame) -> Option<()> {
        let speed = forward_speed(frame);
        if !frame.is_finite() || !speed.is_finite() {
            return None;
        }
        self.speed = speed;
        self.clear();
        Some(())
    }

    /// Clear the error history without measuring a speed.
    pub(crate) fn clear(&mut self) {
        (self.err, self.errd, self.erri) = (0., 0., 0.);
    }

    /// Advance: measure the forward speed of the frame and return the PID
    /// output. `step` must be positive (the C++ code divides by it). A
    /// rejected call leaves the controller unchanged.
    pub fn advance(
        &mut self,
        frame: &MovingFrame,
        target_speed: f64,
        time: f64,
        step: f64,
    ) -> Option<f64> {
        if !frame.is_finite() {
            return None;
        }
        self.advance_speed(forward_speed(frame), target_speed, time, step)
    }

    /// The same step with a speed measured by the caller.
    pub(crate) fn advance_speed(
        &mut self,
        speed: f64,
        target_speed: f64,
        time: f64,
        step: f64,
    ) -> Option<f64> {
        if ![speed, target_speed, time, step]
            .into_iter()
            .all(f64::is_finite)
            || step <= 0.
        {
            return None;
        }
        let err = target_speed - speed;
        let errd = (err - self.err) / step;
        let erri = self.erri + (err + self.err) * step / 2.;
        let [kp, ki, kd] = self.gains;
        let output = kp * err + ki * erri + kd * errd;
        if !output.is_finite() {
            return None;
        }
        if self.collect && self.lines < Self::MAX_LOG_LINES {
            if let Some(log) = self.log.as_mut() {
                self.lines += 1;
                for value in [time, target_speed, speed] {
                    let text = scientific_point(value, 6);
                    if !text.starts_with('-') {
                        log.push('+');
                    }
                    log.push_str(&text);
                    log.push('\t');
                }
                log.push('\n');
            }
        }
        (self.speed, self.err, self.errd, self.erri) = (speed, err, errd, erri);
        Some(output)
    }

    /// StartDataCollection: create the log on the first call, then append.
    pub fn start_data_collection(&mut self) {
        self.log.get_or_insert_with(String::new);
        self.collect = true;
    }

    /// StopDataCollection: suspend appending; the rows stay available.
    pub fn stop_data_collection(&mut self) {
        self.collect = false;
    }

    pub fn is_data_collection_enabled(&self) -> bool {
        self.collect
    }

    pub fn is_data_available(&self) -> bool {
        self.log.is_some()
    }

    /// The text that WriteOutputFile writes, or `None` when data collection
    /// was never started (the C++ function then writes no file).
    pub fn output_text(&self) -> Option<&str> {
        self.log.as_deref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{Frame, Quat};

    #[test]
    fn backward_difference_trapezoid_and_rejection() {
        let mut pid = SpeedController::new([0.1, 0.2, 0.05]).unwrap();
        assert!((pid.advance_speed(0., 1., 0., 0.5).unwrap() - 0.25).abs() < 1e-14);
        assert!((pid.advance_speed(0.5, 1., 0.5, 0.5).unwrap() - 0.125).abs() < 1e-14);
        let before = pid.error_terms();
        assert!(pid.advance_speed(0., 1., 1., 0.).is_none());
        assert!(pid.advance_speed(f64::NAN, 1., 1., 0.1).is_none());
        assert_eq!(pid.error_terms(), before);
        assert!(!pid.set_gains(f64::INFINITY, 0., 0.));
        assert_eq!(pid.gains(), [0.1, 0.2, 0.05]);
        assert!(SpeedController::new([0., f64::NAN, 0.]).is_none());
    }

    #[test]
    fn speed_is_measured_along_the_frame_x_axis_and_logged() {
        let mut pid = SpeedController::new([1., 0., 0.]).unwrap();
        let frame = MovingFrame {
            velocity: Vec3::new(3., 4., 0.),
            ..MovingFrame::from(Frame::new(
                Vec3::ZERO,
                Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
            ))
        };
        assert!(pid.output_text().is_none());
        pid.reset(&frame).unwrap();
        assert!((pid.current_speed() - 4.).abs() < 1e-14);
        pid.start_data_collection();
        assert!((pid.advance(&frame, 5., 0.25, 0.1).unwrap() - 1.).abs() < 1e-14);
        pid.stop_data_collection();
        pid.advance(&frame, 5., 0.5, 0.1).unwrap();
        assert_eq!(
            pid.output_text().unwrap(),
            "+2.500000e-01\t+5.000000e+00\t+4.000000e+00\t\n"
        );
        assert!(pid.is_data_available() && !pid.is_data_collection_enabled());
    }
}
