//! Middleware-independent, little-endian ROS 2 message output.
//!
//! Reproduce ChROSHandler's rate clock and ChROSIMUHandler's field layout
//! from simultaneous accelerometer and gyroscope samples. The caller owns
//! sensor sampling, frame transforms and transport. The magnetometer has no
//! fields in sensor_msgs/msg/Imu.

use crate::math::Vec3;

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
    period: f64,
    elapsed: f64,
    ticks: u64,
    acceleration: Reading,
    gyro: Reading,
}

impl ImuHandler {
    /// Rate in Hz (zero for every step). Frame IDs are 1 to 4096 bytes of
    /// UTF-8 without NUL. Set the sensor sampling rate at least this high.
    pub fn new(rate: f64, frame_id: &str) -> Option<Self> {
        let period = if rate == 0. { 0. } else { 1. / rate };
        if !rate.is_finite()
            || rate < 0.
            || !period.is_finite()
            || frame_id.is_empty()
            || frame_id.len() > 4096
            || frame_id.contains('\0')
        {
            return None;
        }
        Some(Self {
            frame_id: frame_id.to_owned(),
            period,
            elapsed: 0.,
            ticks: 0,
            acceleration: Reading::default(),
            gyro: Reading::default(),
        })
    }

    pub fn tick_count(&self) -> u64 {
        self.ticks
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
        if !time.is_finite()
            || time < 0.
            || !dt.is_finite()
            || dt < 0.
            || time >= i32::MAX as f64 + 1.
        {
            return Err(ImuError::InvalidTime);
        }
        let nanos = (time.fract() * 1e9).round() as u32;
        let sec = (time as i32)
            .checked_add((nanos / 1_000_000_000) as i32)
            .ok_or(ImuError::InvalidTime)?;
        if !acceleration.is_finite() || !gyro.is_finite() {
            return Err(ImuError::InvalidSample);
        }
        let elapsed = if self.period == 0. {
            0.
        } else {
            self.elapsed + dt
        };
        if !elapsed.is_finite() {
            return Err(ImuError::Overflow);
        }
        if elapsed < self.period {
            self.elapsed = elapsed;
            return Ok(None);
        }
        let ticks = self.ticks.checked_add(1).ok_or(ImuError::Overflow)?;
        // CDR alignment is relative to the first byte after encapsulation.
        let padded = (12 + self.frame_id.len() + 1).next_multiple_of(8);
        let mut out = Vec::with_capacity(4 + padded + 37 * 8);
        out.extend([0, 1, 0, 0]);
        out.extend(sec.to_le_bytes());
        out.extend((nanos % 1_000_000_000).to_le_bytes());
        out.extend(((self.frame_id.len() + 1) as u32).to_le_bytes());
        out.extend(self.frame_id.as_bytes());
        // String terminator, alignment, unset orientation and its covariance.
        out.resize(4 + padded + 13 * 8, 0);
        let mut g = self.gyro;
        let mut a = self.acceleration;
        g.write(gyro, self.ticks, &mut out)?;
        a.write(acceleration, self.ticks, &mut out)?;
        self.elapsed = elapsed - self.period;
        self.ticks = ticks;
        self.gyro = g;
        self.acceleration = a;
        Ok(Some(out))
    }
}
