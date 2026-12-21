// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Closed-loop vehicle telemetry from demo_VEH_Controller_DLC.cpp.
//! These filters record the response. The steering command to the rack
//! is the driver's unfiltered input.
use crate::vibration::Section;
use std::f64::consts::{PI, TAU};

/// Speed and lateral acceleration in the chassis reference frame.
/// Steering wheel values use the demo's 3.5 turns from lock to lock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneChangeSample {
    /// Mean of up to 500 speed samples, in metres per second.
    pub mean_speed: f64,
    /// Low-pass filtered lateral acceleration, in metres per second squared.
    pub lateral_acceleration: f64,
    /// Low-pass filtered steering wheel angle, in degrees.
    pub steering_angle: f64,
    /// Backward difference of the filtered steering angle, in degrees per second.
    pub steering_rate: f64,
}

#[derive(Clone, Copy, Debug)]
struct Lowpass([Section<3>; 2]);

impl Lowpass {
    // ChButterworthLowpass::Config, four poles at 2 Hz.
    fn new(dt: f64) -> Option<Self> {
        let wc = TAU * 2.;
        let square = dt * dt * wc * wc;
        if square <= 0. {
            return None;
        }
        let stage = |k: f64| {
            let factor = -2. * (PI * (2. * k + 3.) / 8.).cos();
            let linear = 2. * factor * dt * wc;
            Section::new(
                [square, 2. * square, square],
                [square + linear + 4., 2. * square - 8., square - linear + 4.],
            )
        };
        Some(Self([stage(1.)?, stage(2.)?]))
    }

    fn filter(&mut self, mut input: f64) -> f64 {
        for section in &mut self.0 {
            input = section.filter(input);
        }
        input
    }
}

/// ChRunningAverage, paired ChButterworthLowpass filters and ChFilterD
/// using the vehicle double lane change demo's settings.
#[derive(Clone, Debug)]
pub struct LaneChangeMonitor {
    dt: f64,
    speed: [f64; 500],
    count: usize,
    index: usize,
    acceleration: Lowpass,
    steering: Lowpass,
    previous: f64,
}

impl LaneChangeMonitor {
    /// Sampling interval in seconds. Require a sample rate above 4 Hz.
    pub fn new(dt: f64) -> Option<Self> {
        if !(dt > 0. && dt < 0.25) {
            return None;
        }
        let filter = Lowpass::new(dt)?;
        Some(Self {
            dt,
            speed: [0.; 500],
            count: 0,
            index: 0,
            acceleration: filter,
            steering: filter,
            previous: 0.,
        })
    }

    /// Start a fresh trace at the same sampling interval.
    pub fn reset(&mut self) {
        *self = Self::new(self.dt).unwrap();
    }

    /// Feed signed forward speed, local lateral acceleration, and the
    /// normalized steering currently applied to the vehicle. Nonfinite
    /// values or steering outside `[-1,1]` leave the history unchanged.
    pub fn advance(&mut self, speed: f64, lateral: f64, steering: f64) -> Option<LaneChangeSample> {
        if !speed.is_finite() || !lateral.is_finite() || !(-1. ..=1.).contains(&steering) {
            return None;
        }
        let mut a = self.acceleration;
        let mut s = self.steering;
        let lateral_acceleration = a.filter(lateral);
        let steering_angle = 630. * s.filter(steering);
        let steering_rate = (steering_angle - self.previous) / self.dt;
        let count = (self.count + 1).min(self.speed.len());
        let mean_speed = self.speed[..count]
            .iter()
            .enumerate()
            .map(|(i, &v)| if i == self.index { speed } else { v })
            .sum::<f64>()
            / count as f64;
        if ![
            mean_speed,
            lateral_acceleration,
            steering_angle,
            steering_rate,
        ]
        .into_iter()
        .all(f64::is_finite)
        {
            return None;
        }
        self.speed[self.index] = speed;
        self.index = (self.index + 1) % self.speed.len();
        self.count = count;
        self.acceleration = a;
        self.steering = s;
        self.previous = steering_angle;
        Some(LaneChangeSample {
            mean_speed,
            lateral_acceleration,
            steering_angle,
            steering_rate,
        })
    }
}
