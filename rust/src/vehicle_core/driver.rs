// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! The input state of the `ChDriver` base class (`src/chrono_vehicle/ChDriver.cpp`):
//! clamped setters, the log file lines and the ASCII checkpoint.

use crate::{
    cxx_text::stream,
    driver::{istream_double, DriverInputs},
};

/// The first line that `ChDriver::LogInit` writes.
pub const LOG_HEADER: &str = "Time\tSteering\tThrottle\tBraking\tClutch\n";

/// Steering in [-1, 1], throttle, braking and clutch in [0, 1].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriverCommands {
    inputs: DriverInputs,
}

fn clamp(value: f64, low: f64, high: f64) -> Option<f64> {
    // ChClamp passes NaN through; it is rejected here.
    (!value.is_nan()).then(|| value.clamp(low, high))
}

impl DriverCommands {
    /// `GetInputs`.
    pub fn inputs(&self) -> DriverInputs {
        self.inputs
    }

    /// `SetSteering`: clamped to [-1, 1]. `false` for NaN, with the value kept.
    pub fn set_steering(&mut self, steering: f64) -> bool {
        clamp(steering, -1., 1.)
            .map(|v| self.inputs.steering = v)
            .is_some()
    }

    /// `SetThrottle`: clamped to [0, 1].
    pub fn set_throttle(&mut self, throttle: f64) -> bool {
        clamp(throttle, 0., 1.)
            .map(|v| self.inputs.throttle = v)
            .is_some()
    }

    /// `SetBraking`: clamped to [0, 1].
    pub fn set_braking(&mut self, braking: f64) -> bool {
        clamp(braking, 0., 1.)
            .map(|v| self.inputs.brake = v)
            .is_some()
    }

    /// `SetClutch`: clamped to [0, 1].
    pub fn set_clutch(&mut self, clutch: f64) -> bool {
        clamp(clutch, 0., 1.)
            .map(|v| self.inputs.clutch = v)
            .is_some()
    }

    /// The line that `ChDriver::Log` appends: time, steering, throttle,
    /// braking and clutch, tab separated, six significant digits.
    pub fn log_line(&self, time: f64) -> String {
        let i = self.inputs;
        format!(
            "{}\t{}\t{}\t{}\t{}\n",
            stream(time),
            stream(i.steering),
            stream(i.throttle),
            stream(i.brake),
            stream(i.clutch)
        )
    }

    /// `WriteCheckpoint` in ASCII: throttle first, then steering, braking
    /// and clutch, space separated, six significant digits.
    pub fn checkpoint_text(&self) -> String {
        let i = self.inputs;
        format!(
            "{} {} {} {}\n",
            stream(i.throttle),
            stream(i.steering),
            stream(i.brake),
            stream(i.clutch)
        )
    }

    /// `ReadCheckpoint` in ASCII: four numbers on the first line, in the
    /// order of [Self::checkpoint_text], each read as `std::istream >> double`
    /// reads it (the reader of [crate::driver::DataDriver]), and stored
    /// without clamping as in C++. Text after the fourth number is ignored.
    /// C++ assigns the numbers before the first unreadable one and zero to
    /// that one; here a line without four finite numbers is rejected and the
    /// state kept. At most 4096 bytes of the first line are read.
    pub fn read_checkpoint(&mut self, text: &str) -> bool {
        let line = text.lines().next().unwrap_or("");
        if line.len() > 4096 {
            return false;
        }
        let mut values = [0.; 4];
        let mut rest = line;
        for v in &mut values {
            let Some((x, tail)) = istream_double(rest) else {
                return false;
            };
            (*v, rest) = (x, tail);
        }
        let [throttle, steering, brake, clutch] = values;
        self.inputs = DriverInputs {
            steering,
            throttle,
            brake,
            clutch,
        };
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clamps_and_formats() {
        let mut d = DriverCommands::default();
        assert!(d.set_steering(-3.) && d.set_throttle(0.123456789));
        assert!(!d.set_braking(f64::NAN));
        assert_eq!(d.log_line(1.5), "1.5\t-1\t0.123457\t0\t0\n");
        assert_eq!(d.checkpoint_text(), "0.123457 -1 0 0\n");
        let before = d;
        assert!(!d.read_checkpoint("0.5 0.25"));
        assert_eq!(d, before);
        assert!(d.read_checkpoint("2 -3 4 5\nignored"));
        assert_eq!(d.inputs().steering, -3.);
    }
}
