//! Middleware-independent, little-endian ROS 2 messages.
//!
//! [VehicleBridge] publishes LaserScan packets locally and applies decoded
//! driver commands. Each subscriber owns a separate bounded queue.
//!
//! Reproduce ChROSHandler's rate clock and ChROSIMUHandler's field layout
//! from simultaneous accelerometer and gyroscope samples. The caller owns
//! sensor sampling, frame transforms and transport. The magnetometer has no
//! fields in sensor_msgs/msg/Imu.

use crate::math::Vec3;

mod vehicle;
pub use vehicle::{BridgeError, BridgeUpdate, ScanConfig, VehicleBridge};

fn valid_frame(frame: &str) -> bool {
    !frame.is_empty() && frame.len() <= 4096 && !frame.contains('\0')
}

fn stamp(time: f64) -> Option<[u32; 2]> {
    if !(0. ..i32::MAX as f64 + 1.).contains(&time) {
        return None;
    }
    let nanos = (time.fract() * 1e9).round() as u32;
    let sec = (time as i32).checked_add((nanos / 1_000_000_000) as i32)?;
    Some([sec as u32, nanos % 1_000_000_000])
}

// Alignment is relative to the start of the payload after encapsulation.
fn header(frame: &str, stamp: [u32; 2], alignment: usize, body_bytes: usize) -> Vec<u8> {
    let padded = (12 + frame.len() + 1).next_multiple_of(alignment);
    let mut out = Vec::with_capacity(4 + padded + body_bytes);
    out.extend([0, 1, 0, 0]);
    for value in [stamp[0], stamp[1], (frame.len() + 1) as u32] {
        out.extend(value.to_le_bytes());
    }
    out.extend(frame.as_bytes());
    out.resize(4 + padded, 0);
    out
}

#[derive(Debug, Clone, Copy)]
struct Clock {
    period: f64,
    elapsed: f64,
    ticks: u64,
}

impl Clock {
    fn new(rate: f64) -> Option<Self> {
        let period = if rate == 0. { 0. } else { 1. / rate };
        (rate >= 0. && rate.is_finite() && period.is_finite()).then_some(Self {
            period,
            elapsed: 0.,
            ticks: 0,
        })
    }

    // ChROSHandler::Advance emits at most once and carries excess time.
    fn advance(&mut self, dt: f64) -> Option<bool> {
        if self.period > 0. {
            self.elapsed += dt;
        }
        if !self.elapsed.is_finite() {
            return None;
        }
        if self.elapsed < self.period {
            return Some(false);
        }
        self.elapsed -= self.period;
        self.ticks = self.ticks.checked_add(1)?;
        Some(true)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImuError {
    InvalidSample,
    InvalidTime,
    Overflow,
}

#[derive(Clone, Copy, Default, Debug)]
struct Reading {
    mean: [f64; 3],
}

impl Reading {
    // The two C++ sensor handlers report this sample's outer product
    // about the updated mean, divided by max(previous_tick_count - 1, 1).
    // It is deliberately not a cumulative covariance estimator.
    fn write(&mut self, value: Vec3, previous: u64, out: &mut Vec<u8>) -> Result<(), ImuError> {
        let sample = [value.x, value.y, value.z];
        for (m, x) in self.mean.iter_mut().zip(sample) {
            *m += (x - *m) / (previous + 1) as f64;
            out.extend(x.to_le_bytes());
        }
        let denominator = previous.saturating_sub(1).max(1) as f64;
        for (i, &x) in sample.iter().enumerate() {
            for (j, &y) in sample.iter().enumerate() {
                let covariance = (x - self.mean[i]) * (y - self.mean[j]) / denominator;
                if !covariance.is_finite() {
                    return Err(ImuError::Overflow);
                }
                out.extend(covariance.to_le_bytes());
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone)]
pub struct ImuHandler {
    frame_id: String,
    clock: Clock,
    acceleration: Reading,
    gyro: Reading,
}

impl ImuHandler {
    /// Rate in Hz (zero for every step). Frame IDs are 1 to 4096 bytes of
    /// UTF-8 without NUL. Set the sensor sampling rate at least this high.
    pub fn new(rate: f64, frame_id: &str) -> Option<Self> {
        if !valid_frame(frame_id) {
            return None;
        }
        Some(Self {
            frame_id: frame_id.to_owned(),
            clock: Clock::new(rate)?,
            acceleration: Reading::default(),
            gyro: Reading::default(),
        })
    }

    pub fn tick_count(&self) -> u64 {
        self.clock.ticks
    }

    /// Supply simulation time and elapsed seconds, then sensor-frame
    /// acceleration (m/s²) and angular rate (rad/s). Returns at most one
    /// encapsulated CDR packet per step. Late steps carry the remainder to
    /// the next call. A rejected input leaves the clock and averages intact.
    pub fn advance(
        &mut self,
        time: f64,
        dt: f64,
        acceleration: Vec3,
        gyro: Vec3,
    ) -> Result<Option<Vec<u8>>, ImuError> {
        let stamp = stamp(time).ok_or(ImuError::InvalidTime)?;
        if !dt.is_finite() || dt < 0. {
            return Err(ImuError::InvalidTime);
        }
        if !acceleration.is_finite() || !gyro.is_finite() {
            return Err(ImuError::InvalidSample);
        }
        let mut clock = self.clock;
        if !clock.advance(dt).ok_or(ImuError::Overflow)? {
            self.clock = clock;
            return Ok(None);
        }
        let mut out = header(&self.frame_id, stamp, 8, 37 * 8);
        // Unset orientation and its covariance.
        out.resize(out.len() + 13 * 8, 0);
        let mut g = self.gyro;
        let mut a = self.acceleration;
        g.write(gyro, self.clock.ticks, &mut out)?;
        a.write(acceleration, self.clock.ticks, &mut out)?;
        self.clock = clock;
        self.gyro = g;
        self.acceleration = a;
        Ok(Some(out))
    }
}
