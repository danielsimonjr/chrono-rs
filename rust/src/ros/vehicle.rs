//! In-process ChROSManager update loop, with a LaserScan publisher and
//! a DriverInputs subscription. No discovery, network or DDS runtime.
use super::{header, stamp, valid_frame, Clock};
use crate::{driver::DriverInputs, lidar::Return};
use std::{
    collections::{BTreeMap, VecDeque},
    sync::Arc,
};

const KEEP_LAST: usize = 5; // ChROSQoS::SensorData
const MAX_SUBSCRIBERS: usize = 8;

/// Angles in radians, distance in metres, rates in Hz. The publication and
/// driver handlers can tick every simulation step (zero rate). The scan
/// duration comes from the sensor rate, independent of publication timing.
#[derive(Debug, Clone)]
pub struct ScanConfig {
    pub frame_id: String,
    pub width: usize,
    pub horizontal_fov: f64,
    pub max_distance: f64,
    pub sensor_rate: f64,
    pub publish_rate: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BridgeError {
    Closed,
    InvalidInput,
    InvalidSubscription,
    Capacity,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BridgeUpdate {
    /// Ready for manual input to [crate::driving::Simulation::step].
    pub inputs: DriverInputs,
    pub driver_ticks: u64,
    /// Tick count includes warm-up and ticks without subscribers.
    pub scan_ticks: u64,
    pub published: bool,
}

/// Commands arrive by name at the decoded subscription boundary. No
/// assumptions are made about the order of fields in an external driver IDL.
/// Each subscriber has its own volatile five-packet history. A late joiner
/// receives only future publications. Packets are immutable shared CDR bytes.
pub struct VehicleBridge {
    config: ScanConfig,
    driver_clock: Clock,
    scan_clock: Clock,
    latest: DriverInputs,
    inputs: DriverInputs,
    subscribers: BTreeMap<u32, VecDeque<Arc<[u8]>>>,
    last_id: u32,
    closed: bool,
}

impl VehicleBridge {
    /// Up to 65,536 columns and eight concurrent subscriptions.
    pub fn new(config: ScanConfig, driver_rate: f64) -> Option<Self> {
        let distance = config.max_distance as f32;
        let duration = (1. / config.sensor_rate) as f32;
        if !valid_frame(&config.frame_id)
            || !(1..=65536).contains(&config.width)
            || !(0. ..=std::f64::consts::TAU).contains(&config.horizontal_fov)
            || !distance.is_finite()
            || distance <= 0.
            || !duration.is_finite()
            || duration <= 0.
        {
            return None;
        }
        Some(Self {
            driver_clock: Clock::new(driver_rate)?,
            scan_clock: Clock::new(config.publish_rate)?,
            config,
            latest: DriverInputs::default(),
            inputs: DriverInputs::default(),
            subscribers: BTreeMap::new(),
            last_id: 0,
            closed: false,
        })
    }

    fn open(&self) -> Result<(), BridgeError> {
        if self.closed {
            Err(BridgeError::Closed)
        } else {
            Ok(())
        }
    }

    pub fn subscribe(&mut self) -> Result<u32, BridgeError> {
        self.open()?;
        if self.subscribers.len() >= MAX_SUBSCRIBERS {
            return Err(BridgeError::Capacity);
        }
        let id = self.last_id.checked_add(1).ok_or(BridgeError::Capacity)?;
        self.last_id = id;
        self.subscribers
            .insert(id, VecDeque::with_capacity(KEEP_LAST));
        Ok(id)
    }

    pub fn unsubscribe(&mut self, id: u32) -> Result<(), BridgeError> {
        self.open()?;
        self.subscribers
            .remove(&id)
            .ok_or(BridgeError::InvalidSubscription)?;
        Ok(())
    }

    /// Pop the oldest retained sensor_msgs/msg/LaserScan packet, if present.
    pub fn receive(&mut self, id: u32) -> Result<Option<Arc<[u8]>>, BridgeError> {
        self.open()?;
        Ok(self
            .subscribers
            .get_mut(&id)
            .ok_or(BridgeError::InvalidSubscription)?
            .pop_front())
    }

    /// Like ChROSDriverInputsHandler, the latest arrival wins. The next
    /// driver tick applies ChDriver's physical input bounds.
    pub fn publish_driver(
        &mut self,
        steering: f64,
        throttle: f64,
        braking: f64,
    ) -> Result<(), BridgeError> {
        self.open()?;
        if ![steering, throttle, braking]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(BridgeError::InvalidInput);
        }
        self.latest = DriverInputs {
            steering,
            throttle,
            brake: braking,
            clutch: 0.,
        };
        Ok(())
    }

    /// Pass a complete single-return horizontal scan row, or None before
    /// the first frame. As in ChROSLidarHandler, publication uses the current
    /// simulation time, not the acquisition timestamp. Inputs are processed
    /// before outbound data. A rejected update does not advance either clock.
    pub fn update(
        &mut self,
        time: f64,
        dt: f64,
        row: Option<&[Return]>,
    ) -> Result<BridgeUpdate, BridgeError> {
        self.open()?;
        let stamp = stamp(time).ok_or(BridgeError::InvalidInput)?;
        if !dt.is_finite()
            || dt < 0.
            || row.is_some_and(|v| {
                v.len() != self.config.width
                    || v.iter().any(|r| {
                        !(r.range as f32).is_finite()
                            || r.range < 0.
                            || !(r.intensity as f32).is_finite()
                    })
            })
        {
            return Err(BridgeError::InvalidInput);
        }
        let mut scan = self.scan_clock;
        let mut driver = self.driver_clock;
        let drive = driver.advance(dt).ok_or(BridgeError::InvalidInput)?;
        let send = scan.advance(dt).ok_or(BridgeError::InvalidInput)?;
        self.scan_clock = scan;
        self.driver_clock = driver;
        if drive {
            self.inputs = DriverInputs {
                steering: self.latest.steering.clamp(-1., 1.),
                throttle: self.latest.throttle.clamp(0., 1.),
                brake: self.latest.brake.clamp(0., 1.),
                clutch: 0.,
            };
        }
        let mut published = false;
        if let Some(rays) = row.filter(|_| send && !self.subscribers.is_empty()) {
            let packet = self.packet(stamp, rays);
            for queue in self.subscribers.values_mut() {
                if queue.len() == KEEP_LAST {
                    queue.pop_front();
                }
                queue.push_back(packet.clone());
            }
            published = true;
        }
        Ok(BridgeUpdate {
            inputs: self.inputs,
            driver_ticks: driver.ticks,
            scan_ticks: scan.ticks,
            published,
        })
    }

    fn packet(&self, stamp: [u32; 2], rays: &[Return]) -> Arc<[u8]> {
        let c = &self.config;
        let mut out = header(&c.frame_id, stamp, 4, 36 + 8 * c.width);
        let hfov = c.horizontal_fov as f32;
        // The ROS handler uses width even though the ray generator itself
        // includes both endpoints in the sampling grid.
        for value in [
            -hfov / 2.,
            hfov / 2.,
            hfov / c.width as f32,
            0.,
            (1. / c.sensor_rate) as f32,
            0.,
            c.max_distance as f32,
        ] {
            out.extend(value.to_le_bytes());
        }
        for intensity in [false, true] {
            out.extend((c.width as u32).to_le_bytes());
            for r in rays {
                let value = if intensity { r.intensity } else { r.range };
                out.extend((value as f32).to_le_bytes());
            }
        }
        out.into()
    }

    /// Permanently stop updates and release all queued messages.
    pub fn shutdown(&mut self) {
        self.closed = true;
        self.subscribers.clear();
    }
}
