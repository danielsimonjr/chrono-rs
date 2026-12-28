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

mod cdr;
mod handlers;
mod interfaces;
mod manager;
mod message;
mod reader;
mod schema;
mod subscription;
mod vehicle;
pub use cdr::{CdrError, CdrReader, CdrWriter};
pub use handlers::{
    check_sensor_has_filter, driver_inputs_message, publish, viper_message, Axis3, BodyHandler,
    BodyState, BodyTransform, CameraHandler, ClockHandler, DriverInputsHandler, Endpoint,
    FrameTransform, GpsFix, GpsHandler, HandlerError, LidarHandler, LidarMessage, Publication,
    RobotModelHandler, SensorHandler, TfChild, TfHandler, Transform, ViperActions, ViperHandler,
    DRIVER_INPUTS, MAX_SENSOR_FILTERS, VIPER_DC_MOTOR_CONTROL, VIPER_WHEEL_UNDEFINED,
};
pub use manager::{ManagerError, RosHandler, RosManager};
pub use message::{Decoded, Field, FieldError, Kind, MessageBuilder, Schema, Shape, TypeDef, Val};
pub use reader::{BlobView, MessageReader};
pub use schema::{FieldRecord, SchemaBuilder, BLOB_VERSION};
pub use subscription::RosSubscription;
pub use vehicle::{BridgeError, BridgeUpdate, ScanConfig, VehicleBridge};

// sensor_msgs/msg/Imu reserves a negative first covariance entry for absent estimates.
const IMU_UNAVAILABLE: [f64; 9] = [-1., 0., 0., 0., 0., 0., 0., 0., 0.];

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

#[derive(Debug, Clone, Copy)]
struct Clock {
    rate: f64,
    period: f64,
    elapsed: f64,
    ticks: u64,
}

impl Clock {
    fn new(rate: f64) -> Option<Self> {
        let period = if rate == 0. { 0. } else { 1. / rate };
        (rate >= 0. && rate.is_finite() && period.is_finite()).then_some(Self {
            rate,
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
    fn update(&mut self, value: Vec3, previous: u64) -> Result<[f64; 9], ImuError> {
        let sample = [value.x, value.y, value.z];
        for (m, x) in self.mean.iter_mut().zip(sample) {
            *m += (x - *m) / (previous + 1) as f64;
        }
        let out = calculate_covariance(sample, self.mean, previous.saturating_sub(1).max(1))
            .ok_or(ImuError::Overflow)?;
        if out.iter().any(|c| !c.is_finite()) {
            return Err(ImuError::Overflow);
        }
        Ok(out)
    }
}

/// ChROSSensorHandlerUtilities::CalculateCovariance for three axes: the
/// rolling pseudo-covariance `(data[i] - mean[i]) (data[j] - mean[j]) /
/// count`, row-major. `None` for a count of zero, where the C++ divides by
/// zero.
pub fn calculate_covariance(data: [f64; 3], mean: [f64; 3], count: u64) -> Option<[f64; 9]> {
    if count == 0 {
        return None;
    }
    let mut out = [0.; 9];
    for i in 0..3 {
        for j in 0..3 {
            out[3 * i + j] = (data[i] - mean[i]) * (data[j] - mean[j]) / count as f64;
        }
    }
    Some(out)
}

#[derive(Debug, Clone)]
pub struct ImuHandler {
    frame_id: String,
    clock: Clock,
    /// The rate of the magnetometer handler, once it is set.
    magnetometer: Option<f64>,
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
            magnetometer: None,
            acceleration: Reading::default(),
            gyro: Reading::default(),
        })
    }

    pub fn tick_count(&self) -> u64 {
        self.clock.ticks
    }

    /// ChROSHandler::GetUpdateRate: the rate in Hz, zero for every step.
    pub fn update_rate(&self) -> f64 {
        self.clock.rate
    }

    /// ChROSIMUHandler::Initialize: the Imu publisher on `topic`. The Rust
    /// handler returns the message bytes, so the caller names the topic.
    pub fn initialize(&self, topic: &str) -> Option<Vec<handlers::Endpoint>> {
        (!topic.is_empty() && topic.len() <= 1024).then(|| {
            vec![handlers::Endpoint {
                topic: topic.to_owned(),
                type_name: "sensor_msgs/msg/Imu",
                qos: crate::net::Qos::DEFAULT,
                subscribe: false,
            }]
        })
    }

    /// ChROSIMUHandler::SetMagnetometerHandler, by the update rate of the
    /// magnetometer handler. As in C++ the handler publishes only once the
    /// magnetometer is set (the Imu message has no magnetic field: its
    /// presence is all that counts). The C++ asserts that the magnetometer
    /// is at least as fast; here a slower rate is refused with no change,
    /// where a rate of zero ticks on every step and so is the fastest.
    pub fn set_magnetometer_handler(&mut self, rate: f64) -> bool {
        let own = self.clock.rate;
        let fast_enough = rate == 0. || (own != 0. && rate >= own);
        if !rate.is_finite() || rate < 0. || !fast_enough {
            return false;
        }
        self.magnetometer = Some(rate);
        true
    }

    /// The rate of the magnetometer handler, `None` before it is set.
    pub fn magnetometer_rate(&self) -> Option<f64> {
        self.magnetometer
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
        stamp(time).ok_or(ImuError::InvalidTime)?;
        if !dt.is_finite() || dt < 0. {
            return Err(ImuError::InvalidTime);
        }
        if !acceleration.is_finite() || !gyro.is_finite() {
            return Err(ImuError::InvalidSample);
        }
        let mut clock = self.clock;
        if !clock.advance(dt).ok_or(ImuError::Overflow)? || self.magnetometer.is_none() {
            // Without the magnetometer the C++ Tick prints an error and
            // returns: the tick counts, nothing is published.
            self.clock = clock;
            return Ok(None);
        }
        let mut g = self.gyro;
        let mut a = self.acceleration;
        let gyro_covariance = g.update(gyro, self.clock.ticks)?;
        let acceleration_covariance = a.update(acceleration, self.clock.ticks)?;
        let packet = (|| {
            let mut m = MessageBuilder::standard("sensor_msgs/msg/Imu")?;
            m.set_string("header.frame_id", &self.frame_id)?;
            m.set_time("header.stamp", time)?;
            m.set_f64_slice("orientation_covariance", &IMU_UNAVAILABLE)?;
            for (axis, v) in ["x", "y", "z"].into_iter().zip([gyro.x, gyro.y, gyro.z]) {
                m.set_f64(&format!("angular_velocity.{axis}"), v)?;
            }
            m.set_f64_slice("angular_velocity_covariance", &gyro_covariance)?;
            for (axis, v) in
                ["x", "y", "z"]
                    .into_iter()
                    .zip([acceleration.x, acceleration.y, acceleration.z])
            {
                m.set_f64(&format!("linear_acceleration.{axis}"), v)?;
            }
            m.set_f64_slice("linear_acceleration_covariance", &acceleration_covariance)?;
            m.encode()
        })()
        .map_err(|_: FieldError| ImuError::InvalidSample)?;
        self.clock = clock;
        self.gyro = g;
        self.acceleration = a;
        Ok(Some(packet))
    }
}
