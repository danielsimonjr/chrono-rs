//! ChGPSSensor, ChAccelerometerSensor, ChGyroscopeSensor,
//! ChMagnetometerSensor and ChTachometerSensor with their update filters,
//! the access filter that holds data back by the sensor lag, and the launch
//! schedule of ChDynamicsManager. Rates are in Hz, times in seconds and kept
//! in single precision where Chrono stores them as `float`.

use super::base::{BufferKind, Filter, FilterKind, Sensor};
use super::graph::SensorClass;
use super::{cartesian_to_gps, magnetic_field, noise_model::NoiseModel};
use crate::math::{Frame, Vec3};
use crate::physics::Body;
use std::collections::VecDeque;

/// Axis of ChTachometerSensor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}

/// The sensor class and its parameters. References are longitude and
/// latitude in degrees and altitude in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    /// Longitude, latitude, altitude and the keyframe time.
    Gps { reference: Vec3 },
    /// Point acceleration plus the rotated opposite of gravity, in m/s².
    Accelerometer,
    /// Body angular velocity in local axes, in rad/s.
    Gyroscope,
    /// Dipole field in gauss in sensor axes.
    Magnetometer { reference: Vec3 },
    /// Body angular speed about one local axis in rpm.
    Tachometer { axis: Axis },
}

impl Kind {
    /// The update filter that the constructor of the C++ class places.
    pub fn update_filter(self) -> FilterKind {
        match self {
            Kind::Gps { .. } => FilterKind::GpsUpdate,
            Kind::Accelerometer => FilterKind::AccelerometerUpdate,
            Kind::Gyroscope => FilterKind::GyroscopeUpdate,
            Kind::Magnetometer { .. } => FilterKind::MagnetometerUpdate,
            Kind::Tachometer { .. } => FilterKind::TachometerUpdate,
        }
    }

    /// The sensor class of the filter graph.
    pub fn class(self) -> SensorClass {
        match self {
            Kind::Gps { .. } => SensorClass::Gps,
            Kind::Accelerometer => SensorClass::Accelerometer,
            Kind::Gyroscope => SensorClass::Gyroscope,
            Kind::Magnetometer { .. } => SensorClass::Magnetometer,
            Kind::Tachometer { .. } => SensorClass::Tachometer,
        }
    }

    /// The buffer kind of the update filter and of the access filter.
    pub fn buffer(self) -> BufferKind {
        match self {
            Kind::Gps { .. } => BufferKind::Gps,
            Kind::Accelerometer => BufferKind::Accel,
            Kind::Gyroscope => BufferKind::Gyro,
            Kind::Magnetometer { .. } => BufferKind::Magnet,
            Kind::Tachometer { .. } => BufferKind::Tachometer,
        }
    }
}

/// The buffer that `GetMostRecentBuffer` returns. `values` is None before the
/// first delivery. GPS gives longitude, latitude, altitude and time; the
/// vector sensors give x, y, z and zero; the tachometer gives rpm and zeros.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Reading {
    pub launched: u32,
    /// Simulation time at the end of collection, or as stated in [Kind].
    pub time_stamp: f32,
    pub values: Option<[f64; 4]>,
}

const EMPTY: Reading = Reading {
    launched: 0,
    time_stamp: 0.,
    values: None,
};

#[derive(Clone, Copy, Debug)]
struct Keyframe {
    time: f32,
    value: Vec3,
    frame: Frame,
}

/// A ChDynamicSensor and its filter graph: the update filter of its class
/// followed by the access filter.
#[derive(Clone, Debug)]
pub struct DynamicSensor {
    kind: Kind,
    base: Sensor,
    noise: Option<NoiseModel>,
    compiled_quirks: bool,
    keyframes: Vec<Keyframe>,
    max_lag_buffers: usize,
    lag_buffers: VecDeque<Reading>,
    user: Reading,
}

impl DynamicSensor {
    /// Construct at simulation time `time`, as Chrono does inside a running
    /// system: the launch counter starts at `trunc(time rate)`. `parent`
    /// indexes the bodies passed to [DynamicsManager::update]. The rate must
    /// be positive and the offset rotation a unit quaternion. The filter list
    /// holds the update filter of the class and the access filter, which a
    /// C++ program pushes after construction.
    pub fn new(
        kind: Kind,
        parent: usize,
        rate: f32,
        offset: Frame,
        noise: Option<NoiseModel>,
        time: f64,
    ) -> Option<Self> {
        let mut sensor = Self::without_access(kind, parent, rate, offset, noise, time)?;
        sensor
            .base
            .push_filter(Filter::new(FilterKind::Access(kind.buffer())));
        Some(sensor)
    }

    /// As [DynamicSensor::new] with the update filter alone, as the C++
    /// constructor leaves the list: without an access filter the sensor has
    /// no buffer for the user.
    pub fn without_access(
        kind: Kind,
        parent: usize,
        rate: f32,
        offset: Frame,
        noise: Option<NoiseModel>,
        time: f64,
    ) -> Option<Self> {
        let valid = match kind {
            Kind::Gps { reference } | Kind::Magnetometer { reference } => reference.is_finite(),
            _ => true,
        };
        let mut base = Sensor::new(parent, rate, offset, time).filter(|_| valid)?;
        // The constructor of the C++ class places its update filter at the
        // front without a stream index.
        base.place_filter(Filter::new(kind.update_filter()), true);
        Some(Self {
            kind,
            base,
            noise,
            compiled_quirks: false,
            keyframes: Vec::new(),
            max_lag_buffers: 1,
            lag_buffers: VecDeque::new(),
            user: EMPTY,
        })
    }

    /// The ChSensor state: name, filter list, random stream identity.
    pub fn base(&self) -> &Sensor {
        &self.base
    }

    /// The ChSensor state, for its setters.
    pub fn base_mut(&mut self) -> &mut Sensor {
        &mut self.base
    }

    /// `SetLag`: negative values become zero. Changes after the sensor joins
    /// a manager delay delivery but keep the buffer capacity.
    pub fn set_lag(&mut self, lag: f32) -> bool {
        self.base.set_lag(lag)
    }

    /// `SetCollectionWindow`: clamped to `[0, 1 / rate]`. Keyframes collected
    /// during the window are averaged (the GPS uses the last one).
    pub fn set_collection_window(&mut self, window: f32) -> bool {
        self.base.set_collection_window(window)
    }

    /// `SetUpdateRate`. The window keeps its value.
    pub fn set_update_rate(&mut self, rate: f32) -> bool {
        self.base.set_update_rate(rate)
    }

    /// Reproduce the compiled sensors where they contradict the buffer
    /// documentation: the GPS stamps the previous keyframe time (zero
    /// without a window), the tachometer never sets its stamp or launch
    /// count, and the magnetometer divides by zero at the magnetic pole.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    pub fn set_offset_pose(&mut self, offset: Frame) -> bool {
        self.base.set_offset_pose(offset)
    }

    pub fn kind(&self) -> Kind {
        self.kind
    }
    pub fn parent(&self) -> usize {
        self.base.parent()
    }
    pub fn offset_pose(&self) -> Frame {
        self.base.offset_pose()
    }
    pub fn update_rate(&self) -> f32 {
        self.base.update_rate()
    }
    pub fn lag(&self) -> f32 {
        self.base.lag()
    }
    pub fn collection_window(&self) -> f32 {
        self.base.collection_window()
    }
    pub fn num_launches(&self) -> u32 {
        self.base.num_launches()
    }
    pub fn noise(&self) -> Option<&NoiseModel> {
        self.noise.as_ref()
    }

    fn push_keyframe(&mut self, body: &Body, time: f64, gravity: Vec3) {
        let world = Frame::new(body.position, body.orientation);
        let point = world.position + body.orientation.rotate(self.base.offset_pose().position);
        let value = match self.kind {
            Kind::Gps { .. } => point,
            Kind::Accelerometer => super::accelerometer(
                body,
                self.base.offset_pose().position,
                body.acceleration,
                body.angular_acceleration,
                gravity,
            ),
            Kind::Gyroscope | Kind::Tachometer { .. } => super::gyroscope(body),
            Kind::Magnetometer { .. } => point,
        };
        self.keyframes.push(Keyframe {
            time: time as f32,
            value,
            frame: Frame::new(point, body.orientation * self.base.offset_pose().rotation),
        });
    }

    fn average(&self) -> Vec3 {
        let sum = self.keyframes.iter().fold(Vec3::ZERO, |s, k| s + k.value);
        sum / self.keyframes.len() as f64
    }

    // The update filter of the class. None if a noise model fails.
    fn apply(&mut self, body: &Body, time: f64) -> Option<Reading> {
        let mut reading = Reading {
            launched: self.base.num_launches(),
            time_stamp: time as f32,
            values: None,
        };
        let noisy =
            |noise: &mut Option<NoiseModel>, v: Vec3| noise.as_mut().map_or(v, |n| n.add_noise(v));
        let values = match self.kind {
            Kind::Gps { reference } => {
                let n = self.keyframes.len();
                let current = self.keyframes[n - 1];
                let last = if n == 1 {
                    0.
                } else {
                    self.keyframes[n - 2].time
                };
                let coords = match &mut self.noise {
                    Some(noise) => noise.add_noise_interval(current.value, last, current.time)?,
                    None => current.value,
                };
                let gps = cartesian_to_gps(coords, reference);
                if self.compiled_quirks {
                    reading.time_stamp = last;
                } else {
                    reading.time_stamp = current.time;
                }
                [gps.x, gps.y, gps.z, f64::from(current.time)]
            }
            Kind::Accelerometer | Kind::Gyroscope => {
                let average = self.average();
                let v = noisy(&mut self.noise, average);
                [v.x, v.y, v.z, 0.]
            }
            Kind::Magnetometer { reference } => {
                let position = cartesian_to_gps(self.average(), reference);
                let field = magnetic_field(position, self.compiled_quirks);
                let v = noisy(
                    &mut self.noise,
                    self.keyframes[0].frame.rotation.rotate(field),
                );
                [v.x, v.y, v.z, 0.]
            }
            Kind::Tachometer { axis } => {
                // The current body speed, not the keyframes.
                let w = super::gyroscope(body);
                let w = match axis {
                    Axis::X => w.x,
                    Axis::Y => w.y,
                    Axis::Z => w.z,
                };
                if self.compiled_quirks {
                    reading.launched = 0;
                    reading.time_stamp = 0.;
                }
                [f64::from((w * super::RAD_S_TO_RPM) as f32), 0., 0., 0.]
            }
        };
        reading.values = Some(values);
        Some(reading)
    }

    /// `GetMostRecentBuffer` at simulation time `time`: deliver every held
    /// buffer whose stamp plus the lag has passed and return the newest one
    /// delivered so far.
    pub fn most_recent_buffer(&mut self, time: f64) -> Reading {
        let now = f64::from(time as f32);
        while let Some(front) = self.lag_buffers.front() {
            if now <= f64::from(front.time_stamp + self.base.lag()) - 1e-7 {
                break;
            }
            self.user = *front;
            self.lag_buffers.pop_front();
        }
        self.user
    }
}

/// Largest lag queue of one sensor, in readings.
pub const MAX_LAG_BUFFERS: usize = 1_000_000;

/// Largest number of keyframes that one collection window holds: about
/// 44 MB. Each call of [DynamicsManager::update] inside a window adds one.
pub const MAX_KEYFRAMES: usize = 500_000;

/// ChDynamicsManager: launches each sensor on its own schedule after a
/// simulation step.
#[derive(Clone, Debug, Default)]
pub struct DynamicsManager {
    sensors: Vec<DynamicSensor>,
}

impl DynamicsManager {
    pub fn new() -> Self {
        Self::default()
    }

    /// `AssignSensor`. Sizes the lag queue as `1 + ceil((lag + window) rate)`
    /// and returns the sensor index. Returns None, with the manager
    /// unchanged, if the queue would hold more than [MAX_LAG_BUFFERS]
    /// readings: Chrono casts an unbounded size to `unsigned int`.
    pub fn add(&mut self, mut sensor: DynamicSensor) -> Option<usize> {
        let b = &sensor.base;
        let count = f64::from(((b.lag() + b.collection_window()) * b.update_rate()).ceil());
        if count.is_nan() || count >= MAX_LAG_BUFFERS as f64 {
            return None;
        }
        sensor.max_lag_buffers = 1 + count as usize;
        self.sensors.push(sensor);
        Some(self.sensors.len() - 1)
    }

    pub fn len(&self) -> usize {
        self.sensors.len()
    }

    pub fn is_empty(&self) -> bool {
        self.sensors.is_empty()
    }

    pub fn sensor(&self, index: usize) -> Option<&DynamicSensor> {
        self.sensors.get(index)
    }

    pub fn sensor_mut(&mut self, index: usize) -> Option<&mut DynamicSensor> {
        self.sensors.get_mut(index)
    }

    /// `UpdateSensors` at simulation time `time` with the bodies after the
    /// step and the system gravity in m/s². A sensor collects a keyframe once
    /// its launch time has passed and runs its filters when the collection
    /// window has also passed. Returns None, with every sensor unchanged, if
    /// a parent index is out of range, a body state is not finite, a noise
    /// model fails or a sensor already holds [MAX_KEYFRAMES] keyframes of an
    /// unfinished window. The cost is linear in the number of sensors.
    pub fn update(&mut self, time: f64, gravity: Vec3, bodies: &[Body]) -> Option<()> {
        if !time.is_finite() || !gravity.is_finite() {
            return None;
        }
        // Which sensors collect and which launch, before any change.
        let mut steps = Vec::with_capacity(self.sensors.len());
        for sensor in &self.sensors {
            let body = bodies.get(sensor.base.parent())?;
            let state = [
                body.position,
                body.velocity,
                body.angular_velocity,
                body.acceleration,
                body.angular_acceleration,
            ];
            if !state.iter().all(|v| v.is_finite()) || !(body.orientation.norm() - 1.).is_finite() {
                return None;
            }
            let b = &sensor.base;
            let start = b.num_launches() as f32 / b.update_rate();
            let collect = time > f64::from(start) - 1e-7;
            let launch = collect && time > f64::from(start + b.collection_window()) - 1e-7;
            if collect && !launch && sensor.keyframes.len() >= MAX_KEYFRAMES {
                return None;
            }
            steps.push((collect, launch));
        }
        // Run the filters of the launching sensors on a copy of their noise
        // state and undo the keyframe, so that a failure changes nothing.
        let mut readings = Vec::new();
        for (sensor, &(_, launch)) in self.sensors.iter_mut().zip(&steps) {
            if !launch {
                continue;
            }
            let body = &bodies[sensor.base.parent()];
            let noise = sensor.noise;
            sensor.push_keyframe(body, time, gravity);
            let launches = sensor.base.num_launches();
            sensor.base.set_num_launches(launches + 1);
            let reading = sensor.apply(body, time);
            let advanced = std::mem::replace(&mut sensor.noise, noise);
            sensor.base.set_num_launches(launches);
            sensor.keyframes.pop();
            readings.push((reading?, advanced));
        }
        let mut readings = readings.into_iter();
        for (sensor, (collect, launch)) in self.sensors.iter_mut().zip(steps) {
            if !collect {
                continue;
            }
            sensor.push_keyframe(&bodies[sensor.base.parent()], time, gravity);
            if launch {
                let (reading, noise) = readings.next()?;
                sensor.base.increment_num_launches();
                sensor.noise = noise;
                sensor.lag_buffers.push_back(reading);
                while sensor.lag_buffers.len() > sensor.max_lag_buffers {
                    sensor.lag_buffers.pop_front();
                }
                sensor.keyframes.clear();
            }
        }
        Some(())
    }

    /// The buffer of sensor `index` at time `time`, as `GetMostRecentBuffer`.
    /// None for an unknown index or a sensor without an access filter of its
    /// buffer kind, where the C++ throws.
    pub fn most_recent_buffer(&mut self, index: usize, time: f64) -> Option<Reading> {
        let sensor = self.sensors.get_mut(index)?;
        sensor.base.access_filter(sensor.kind.buffer()).ok()?;
        Some(sensor.most_recent_buffer(time))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Quat;

    fn body() -> Body {
        let mut b = Body::new(1., Vec3::new(1., 2., 3.)).unwrap();
        b.angular_velocity = Vec3::new(0., 0., std::f64::consts::PI);
        b
    }

    #[test]
    fn schedule_window_and_lag() {
        let mut m = DynamicsManager::new();
        let mut s = DynamicSensor::new(Kind::Gyroscope, 0, 10., Frame::IDENTITY, None, 0.).unwrap();
        assert!(s.set_collection_window(1.));
        assert_eq!(s.collection_window(), 0.1);
        assert!(s.set_collection_window(0.02));
        assert!(s.set_lag(0.05));
        let id = m.add(s).unwrap();
        let bodies = [body()];
        // Launch 0 starts at t = 0 and completes after 0.02 s.
        m.update(0.01, Vec3::ZERO, &bodies).unwrap();
        assert_eq!(m.sensor(id).unwrap().num_launches(), 0);
        m.update(0.03, Vec3::ZERO, &bodies).unwrap();
        assert_eq!(m.sensor(id).unwrap().num_launches(), 1);
        assert_eq!(m.most_recent_buffer(id, 0.03).unwrap(), EMPTY);
        let r = m.most_recent_buffer(id, 0.081).unwrap();
        assert_eq!((r.launched, r.time_stamp), (1, 0.03));
        assert!((r.values.unwrap()[2] - std::f64::consts::PI).abs() < 1e-15);
    }

    #[test]
    fn documented_stamps_and_pole_field() {
        let mut m = DynamicsManager::new();
        let gps = Kind::Gps {
            reference: Vec3::ZERO,
        };
        let pole = Kind::Magnetometer {
            reference: Vec3::new(-72.68, 80.65, 0.),
        };
        let tach = Kind::Tachometer { axis: Axis::Z };
        for kind in [gps, pole, tach] {
            for quirks in [false, true] {
                let mut s = DynamicSensor::new(kind, 0, 100., Frame::IDENTITY, None, 0.).unwrap();
                s.set_compiled_quirks(quirks);
                m.add(s).unwrap();
            }
        }
        let mut b = body();
        b.position = Vec3::ZERO;
        b.orientation = Quat::from_axis_angle(Vec3::Z, 0.5);
        m.update(0.5, Vec3::ZERO, &[b.clone()]).unwrap();
        let read = |m: &mut DynamicsManager, i| m.most_recent_buffer(i, 0.5).unwrap();
        assert_eq!(read(&mut m, 0).time_stamp, 0.5);
        assert_eq!(read(&mut m, 1).time_stamp, 0.);
        // At the pole the field is vertical: 2 B0 in body axes.
        let field = read(&mut m, 2).values.unwrap();
        let expected = b.orientation.rotate(Vec3::new(0., 0., 0.61));
        assert!((Vec3::new(field[0], field[1], field[2]) - expected).norm() < 1e-12);
        assert!(read(&mut m, 3).values.unwrap()[0].is_nan());
        let tach = read(&mut m, 4);
        assert_eq!((tach.launched, tach.time_stamp), (1, 0.5));
        assert_eq!(tach.values.unwrap()[0], 30.);
        assert_eq!(
            (read(&mut m, 5).launched, read(&mut m, 5).time_stamp),
            (0, 0.)
        );
    }

    #[test]
    fn lag_queue_keeps_the_newest_readings() {
        // 10 Hz with a lag of 0.25 s holds 1 + ceil(2.5) = 4 readings.
        let mut m = DynamicsManager::new();
        let mut s = DynamicSensor::new(Kind::Gyroscope, 0, 10., Frame::IDENTITY, None, 0.).unwrap();
        assert!(s.set_lag(0.25));
        let id = m.add(s).unwrap();
        let bodies = [body()];
        for k in 0..=10 {
            m.update(f64::from(k) / 10., Vec3::ZERO, &bodies).unwrap();
        }
        // Readings 0.7 to 1.0 remain; reading 0.6 was dropped, so nothing is
        // ready 0.25 s after it.
        assert_eq!(m.most_recent_buffer(id, 0.86).unwrap(), EMPTY);
        let r = m.most_recent_buffer(id, 0.96).unwrap();
        assert_eq!((r.launched, r.time_stamp), (8, 0.7));
    }

    #[test]
    fn setters_change_the_schedule_and_the_pose() {
        let mut m = DynamicsManager::new();
        let mut s = DynamicSensor::new(Kind::Gyroscope, 0, 10., Frame::IDENTITY, None, 0.).unwrap();
        assert!(s.set_update_rate(20.) && !s.set_update_rate(f32::INFINITY));
        let fast = m.add(s).unwrap();
        let gps = Kind::Gps {
            reference: Vec3::ZERO,
        };
        let mut s = DynamicSensor::new(gps, 0, 10., Frame::IDENTITY, None, 0.).unwrap();
        let shifted = Frame::new(Vec3::new(0., 6_371_000. * 0.01, 0.), Quat::IDENTITY);
        assert!(s.set_offset_pose(shifted));
        let scaled = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        };
        assert!(!s.set_offset_pose(scaled));
        let gps = m.add(s).unwrap();
        let mut b = body();
        b.position = Vec3::ZERO;
        m.update(0., Vec3::ZERO, &[b.clone()]).unwrap();
        m.update(0.05, Vec3::ZERO, &[b]).unwrap();
        // The second launch of a 20 Hz sensor starts at 0.05 s.
        assert_eq!(m.sensor(fast).unwrap().num_launches(), 2);
        // 0.01 rad of latitude north of the reference.
        let latitude = m.most_recent_buffer(gps, 0.05).unwrap().values.unwrap()[1];
        assert!((latitude - 0.01f64.to_degrees()).abs() < 1e-12);
    }

    #[test]
    fn unbounded_lag_queue_is_rejected() {
        let mut m = DynamicsManager::new();
        for (lag, rate) in [(f32::INFINITY, 10.), (3e38, 10.), (1e6, 1000.)] {
            let mut s =
                DynamicSensor::new(Kind::Gyroscope, 0, rate, Frame::IDENTITY, None, 0.).unwrap();
            assert!(s.set_lag(lag));
            assert_eq!(m.add(s), None);
        }
        assert!(m.is_empty());
        let mut s =
            DynamicSensor::new(Kind::Gyroscope, 0, 1000., Frame::IDENTITY, None, 0.).unwrap();
        assert!(s.set_lag(999.));
        assert_eq!(m.add(s), Some(0));
    }

    #[test]
    fn keyframes_of_one_window_are_bounded() {
        let mut m = DynamicsManager::new();
        let mut s =
            DynamicSensor::new(Kind::Gyroscope, 0, 1e-3, Frame::IDENTITY, None, 0.).unwrap();
        assert!(s.set_collection_window(1000.));
        let id = m.add(s).unwrap();
        let bodies = [body()];
        for _ in 0..MAX_KEYFRAMES {
            m.update(1., Vec3::ZERO, &bodies).unwrap();
        }
        let before = m.sensor(id).unwrap().keyframes.len();
        assert_eq!(m.update(1., Vec3::ZERO, &bodies), None);
        assert_eq!(m.sensor(id).unwrap().keyframes.len(), before);
        // The end of the window still launches and empties the keyframes.
        m.update(1001., Vec3::ZERO, &bodies).unwrap();
        let r = m.most_recent_buffer(id, 1001.).unwrap();
        assert_eq!(r.launched, 1);
        // The sum of 500001 equal values rounds by up to n eps pi, 3e-10.
        assert!((r.values.unwrap()[2] - std::f64::consts::PI).abs() < 1e-9);
        assert!(m.sensor(id).unwrap().keyframes.is_empty());
    }

    #[test]
    fn failed_noise_keeps_every_sensor() {
        // The second sensor fails: its walk needs too many substeps.
        let walk = NoiseModel::random_walks_default(1, 0., 1., 1e6).unwrap();
        let gps = Kind::Gps {
            reference: Vec3::ZERO,
        };
        let mut m = DynamicsManager::new();
        m.add(DynamicSensor::new(Kind::Gyroscope, 0, 10., Frame::IDENTITY, None, 0.).unwrap())
            .unwrap();
        m.add(DynamicSensor::new(gps, 0, 1e-3, Frame::IDENTITY, Some(walk), 0.).unwrap())
            .unwrap();
        let before = format!("{m:?}");
        assert_eq!(m.update(100., Vec3::ZERO, &[body()]), None);
        assert_eq!(format!("{m:?}"), before);
    }

    #[test]
    fn invalid_input_keeps_state() {
        assert!(DynamicSensor::new(Kind::Gyroscope, 0, 0., Frame::IDENTITY, None, 0.).is_none());
        assert!(DynamicSensor::new(Kind::Gyroscope, 0, 10., Frame::IDENTITY, None, -1.).is_none());
        let rotated = Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.),
        };
        assert!(DynamicSensor::new(Kind::Gyroscope, 0, 10., rotated, None, 0.).is_none());
        let mut s =
            DynamicSensor::new(Kind::Accelerometer, 1, 10., Frame::IDENTITY, None, 0.).unwrap();
        assert!(
            !s.set_lag(f32::NAN) && !s.set_update_rate(0.) && !s.set_collection_window(f32::NAN)
        );
        let mut m = DynamicsManager::new();
        m.add(DynamicSensor::new(Kind::Gyroscope, 0, 10., Frame::IDENTITY, None, 0.).unwrap())
            .unwrap();
        m.add(s).unwrap();
        let before = format!("{m:?}");
        assert_eq!(m.update(1., Vec3::ZERO, &[body()]), None);
        let mut bad = body();
        bad.velocity.x = f64::NAN;
        assert_eq!(m.update(1., Vec3::ZERO, &[bad.clone(), bad]), None);
        assert_eq!(format!("{m:?}"), before);
        assert_eq!(m.most_recent_buffer(2, 0.), None);
    }
}
