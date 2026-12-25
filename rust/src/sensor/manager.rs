//! ChSensorManager: the list of sensors of a system, the schedule of the
//! dynamic sensors (through [DynamicsManager]) and of the rendered sensors
//! (grouped into engines by update rate, as ChOptixEngine does), the scene
//! that the rendered sensors trace and the identity of the random streams
//! of each stochastic filter. Times are in seconds and rates in Hz.
//!
//! The ray tracing itself is done by the CPU tracer of [crate::rays] or its
//! WebGPU form: [SensorManager::update] reports which rendered sensors
//! launch, with the start and end of their exposure, and the caller renders
//! them on [SensorManager::scene].

use super::access::{LagQueue, SensorFrame};
use super::base::{BufferKind, FilterKind, Sensor, UNASSIGNED_RNG_ID};
use super::dynamic::{DynamicSensor, DynamicsManager, Reading};
use super::fsi_render::{FsiSphRenderOptions, FsiSphRenderSource, MAX_FSI_SOURCES};
use super::graph::{self, GraphError, SensorClass};
use super::ray::{RaySettings, Setting};
use crate::math::{Frame, Vec3};
use crate::physics::{Body, System};
use crate::rays::{Material, Scene};
use std::collections::BTreeSet;
use std::fmt;
use std::sync::Mutex;

/// RngUsage: the purpose of a random stream, one field of its key.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u32)]
pub enum RngUsage {
    /// Never a stream identity; present so that zero has a meaning.
    Unknown = 0,
    /// ChFilterCameraNoiseConstNormal.
    CameraNoiseConstNormal = 1,
    /// ChFilterCameraNoisePixDep.
    CameraNoisePixDep = 2,
    /// ChFilterLidarNoiseXYZI.
    LidarNoiseXyzi = 3,
    /// ChFilterPhysCameraNoise, shot noise only.
    PhysCameraShotNoise = 4,
    /// The camera ray generation of ChFilterOptixRender.
    OptixCameraRaygen = 5,
    /// The physical camera ray generation of ChFilterOptixRender.
    OptixPhysCameraRaygen = 6,
    /// The segmentation camera ray generation of ChFilterOptixRender.
    OptixSegmentationRaygen = 7,
    /// The depth camera ray generation of ChFilterOptixRender.
    OptixDepthRaygen = 8,
    /// The normal camera ray generation of ChFilterOptixRender.
    OptixNormalRaygen = 9,
    /// The camera of ChFilterVulkanRTRender.
    VulkanCameraRaygen = 10,
    /// The physical camera of ChFilterVulkanRTRender.
    VulkanPhysCameraRaygen = 11,
    /// The camera of ChFilterMetalRTRender.
    MetalCameraRaygen = 12,
    /// The physical camera of ChFilterMetalRTRender.
    MetalPhysCameraRaygen = 13,
    /// The sentinel after the declared purposes.
    Count = 14,
}

impl RngUsage {
    /// The usage of a number, or None outside 0..=14.
    pub fn from_u32(value: u32) -> Option<Self> {
        use RngUsage::*;
        [
            Unknown,
            CameraNoiseConstNormal,
            CameraNoisePixDep,
            LidarNoiseXyzi,
            PhysCameraShotNoise,
            OptixCameraRaygen,
            OptixPhysCameraRaygen,
            OptixSegmentationRaygen,
            OptixDepthRaygen,
            OptixNormalRaygen,
            VulkanCameraRaygen,
            VulkanPhysCameraRaygen,
            MetalCameraRaygen,
            MetalPhysCameraRaygen,
            Count,
        ]
        .get(value as usize)
        .copied()
    }
}

/// CH_RNG_USAGE_BITS: width of the usage field of a stream key.
pub const RNG_USAGE_BITS: u32 = 5;
/// CH_RNG_FILTER_BITS: width of the filter stream index field.
pub const RNG_FILTER_BITS: u32 = 8;
/// CH_RNG_SENSOR_BITS: width of the sensor ordinal field.
pub const RNG_SENSOR_BITS: u32 = 20;
/// CH_RNG_MANAGER_BITS: width of the manager id field.
pub const RNG_MANAGER_BITS: u32 = 31;

/// The errors of the random stream keys, with the messages of the
/// `std::runtime_error` that ChSensorManager throws.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RngError {
    /// A usage number of 2^5 or more.
    UsageOutOfRange,
    /// A filter stream index of 2^8 or more.
    TooManyFilters,
    /// A sensor ordinal of 2^20 or more.
    TooManySensors,
    /// A manager id of 2^31 or more.
    TooManyManagers,
    /// A sensor that no manager registered, with its name.
    NoIdentity(String),
    /// A filter without a stream index, with the name of its sensor.
    NoStreamIndex(String),
    /// [RngUsage::Unknown] or [RngUsage::Count].
    UndeclaredUsage,
}

impl fmt::Display for RngError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            RngError::UsageOutOfRange => write!(f, "ChSensorManager: RngUsage value out of range for the RNG stream key"),
            RngError::TooManyFilters => write!(
                f,
                "ChSensorManager: more stochastic filters on one sensor than the RNG stream key can distinguish (limit {})",
                1u32 << RNG_FILTER_BITS
            ),
            RngError::TooManySensors => write!(
                f,
                "ChSensorManager: more sensors in one manager than the RNG stream key can distinguish (limit {})",
                1u32 << RNG_SENSOR_BITS
            ),
            RngError::TooManyManagers => {
                write!(f, "ChSensorManager: more managers constructed than the RNG stream key can distinguish")
            }
            RngError::NoIdentity(name) => write!(
                f,
                "ChSensorManager::GetDeterministicSeed: sensor '{name}' has no RNG identity, which means its filters were \
                 initialized before ChSensorManager::AddSensor registered it."
            ),
            RngError::NoStreamIndex(name) => write!(
                f,
                "ChSensorManager::GetDeterministicSeed: a filter on sensor '{name}' has no RNG stream index."
            ),
            RngError::UndeclaredUsage => write!(f, "ChSensorManager::GetDeterministicSeed: RngUsage must name a declared purpose."),
        }
    }
}

impl std::error::Error for RngError {}

/// `MakeRngStreamId`: the manager id, sensor ordinal, filter stream index
/// and usage packed from high to low bits into one 64-bit key. Each field
/// is checked against its width, never clamped, so distinct keys stay
/// distinct. The usage is a number so that a key wider than the declared
/// purposes can be formed, as the C++ allows.
pub fn make_rng_stream_id(
    manager_id: u32,
    sensor_ordinal: u32,
    filter_stream_index: u32,
    usage: u32,
) -> Result<u64, RngError> {
    if usage >= 1 << RNG_USAGE_BITS {
        return Err(RngError::UsageOutOfRange);
    }
    if filter_stream_index >= 1 << RNG_FILTER_BITS {
        return Err(RngError::TooManyFilters);
    }
    if sensor_ordinal >= 1 << RNG_SENSOR_BITS {
        return Err(RngError::TooManySensors);
    }
    if manager_id >= 1 << RNG_MANAGER_BITS {
        return Err(RngError::TooManyManagers);
    }
    let mut id = u64::from(manager_id);
    id = (id << RNG_SENSOR_BITS) | u64::from(sensor_ordinal);
    id = (id << RNG_FILTER_BITS) | u64::from(filter_stream_index);
    id = (id << RNG_USAGE_BITS) | u64::from(usage);
    Ok(id)
}

// The fixed base seed and the manager slots in use: process-wide, as the
// static state of ChSensorManager.cpp, because a filter holds no reference
// to its manager. The seed and its flag are read together under the lock.
static FIXED_SEED: Mutex<Option<u32>> = Mutex::new(None);
static MANAGER_SLOTS: Mutex<BTreeSet<u32>> = Mutex::new(BTreeSet::new());

fn lock<T>(m: &Mutex<T>) -> std::sync::MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// The lowest manager slot not in use, as AcquireRngManagerSlot. Reusing a
/// freed slot keeps a program that builds the same managers twice
/// reproducible. None when all 2^31 slots are taken.
fn acquire_slot() -> Option<u32> {
    let mut slots = lock(&MANAGER_SLOTS);
    let mut slot = 0;
    for &used in slots.iter() {
        if used != slot {
            break;
        }
        slot += 1;
    }
    (slot < 1 << RNG_MANAGER_BITS).then(|| {
        slots.insert(slot);
        slot
    })
}

/// The default of `SetRayRecursions`: ChSensorManager starts with 9.
pub const DEFAULT_RAY_RECURSIONS: u32 = 9;
/// `SetMaxEngines` accepts 1 to 999 groups.
pub const MAX_ENGINES: u32 = 999;
/// Largest number of sensors of one manager: the ordinal field of the
/// stream key holds 2^20, but each sensor costs memory, so the manager
/// stops at 2^16.
pub const MAX_SENSORS: usize = 1 << 16;
/// Largest device list.
pub const MAX_DEVICES: usize = 1024;
/// Rates that differ by less than this share an engine, in Hz.
pub const ENGINE_RATE_TOLERANCE: f64 = 0.001;

/// A ray-traced sensor in a manager: its ChSensor state, its engine and the
/// start of its exposure once the launch time has passed.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderedSensor {
    class: SensorClass,
    base: Sensor,
    engine: usize,
    start: Option<f64>,
    // Boxed: a physical camera is large.
    settings: Option<Box<RaySettings>>,
    // The queue of each access filter with its place in the filter list,
    // made when a manager takes the sensor.
    access: Box<[(usize, LagQueue<SensorFrame>)]>,
}

impl RenderedSensor {
    /// A ray-traced sensor as the constructor of its class makes it: the lag
    /// is one update period, the collection window zero (the exposure time of
    /// a ChPhysCameraSensor with motion blur, one period at most), and the
    /// filter list holds the filters of the constructor. None for a state
    /// that [Sensor::new] refuses or settings that the ray tracer cannot use.
    pub fn with_settings(
        parent: usize,
        rate: f32,
        offset: Frame,
        time: f64,
        settings: RaySettings,
    ) -> Option<Self> {
        if !settings.valid() {
            return None;
        }
        let mut base = Sensor::new(parent, rate, offset, time)?;
        for filter in settings.filters() {
            // ChLidarSensor pushes its filter, which numbers it; the cameras
            // place theirs in the list.
            if matches!(settings, RaySettings::Lidar(..)) {
                base.push_filter(filter);
            } else {
                base.place_filter(filter, false);
            }
        }
        base.set_lag(1. / rate);
        let mut sensor = Self::new(settings.class(), base)?;
        sensor.settings = Some(Box::new(settings));
        sensor.expose();
        Some(sensor)
    }

    // The collection window that ChPhysCameraSensor sets.
    fn expose(&mut self) {
        if let Some(RaySettings::PhysCamera(c)) = self.settings.as_deref() {
            self.base
                .set_collection_window(c.camera().collection_window());
        }
    }

    /// The settings of [Self::with_settings]; None for a sensor of
    /// [Self::new].
    pub fn settings(&self) -> Option<&RaySettings> {
        self.settings.as_deref()
    }

    /// Apply a setter of the sensor class, before or after AddSensor.
    /// Returns false, with the sensor unchanged, for a class without it, a
    /// sensor without settings or a value that the ray tracer cannot use.
    pub fn set(&mut self, setting: Setting) -> bool {
        let taken = self.settings.as_mut().is_some_and(|s| s.set(setting));
        if taken && matches!(setting, Setting::Control(_)) {
            self.expose();
        }
        taken
    }

    // The queues of the access filters; false for a lag that is too long.
    fn open_access(&mut self) -> bool {
        let list = self.base.filter_list().enumerate();
        let access = list.filter(|(_, f)| matches!(f.kind(), FilterKind::Access(_)));
        let queues: Option<Box<[_]>> = access
            .map(|(i, _)| Some((i, LagQueue::new(&self.base)?)))
            .collect();
        match queues {
            Some(queues) => {
                self.access = queues;
                true
            }
            None => false,
        }
    }

    /// The lag queues of the access filters, by place in the filter list.
    pub fn access_queues(&self) -> impl Iterator<Item = (usize, &LagQueue<SensorFrame>)> {
        self.access.iter().map(|(i, q)| (*i, q))
    }

    /// `ChFilterAccess::Apply` of the filter at `filter` in the list: queue
    /// what the caller rendered up to there. Returns false, with the queue
    /// unchanged, for another filter or a frame of another kind.
    fn deliver(&mut self, filter: usize, frame: SensorFrame, compiled_quirks: bool) -> bool {
        let kind = self.base.filter_list().nth(filter).map(|f| f.kind());
        let queue = self.access.iter_mut().find(|(i, _)| *i == filter);
        match queue {
            Some((_, q)) if kind == Some(FilterKind::Access(frame.kind())) => {
                q.push(frame.for_access(compiled_quirks));
                true
            }
            _ => false,
        }
    }

    fn most_recent_frame(
        &mut self,
        kind: BufferKind,
        time: f64,
    ) -> Result<Option<&SensorFrame>, String> {
        self.base.access_filter(kind)?;
        let last = self
            .base
            .filter_list()
            .enumerate()
            .filter(|(_, f)| f.kind() == FilterKind::Access(kind))
            .last();
        let place = last.map(|(i, _)| i);
        let lag = self.base.lag();
        let queue = self.access.iter_mut().find(|(i, _)| Some(*i) == place);
        Ok(queue.and_then(|(_, q)| q.deliver(time, lag, |f| f.time_stamp)))
    }

    /// `GetTranslationalVelocity` and `GetAngularVelocity` of ChRadarSensor:
    /// the velocity of the centre of mass of the parent body (m/s) and its
    /// angular velocity (rad/s), both in world axes. None when `bodies` has
    /// no such body.
    pub fn parent_velocities(&self, bodies: &[Body]) -> Option<(Vec3, Vec3)> {
        let body = bodies.get(self.base.parent())?;
        Some((body.velocity, body.angular_velocity))
    }

    /// A ray-traced sensor of one class with its ChSensor state. None for
    /// a class that is not rendered.
    pub fn new(class: SensorClass, base: Sensor) -> Option<Self> {
        class.rendered().then_some(Self {
            class,
            base,
            engine: 0,
            start: None,
            settings: None,
            access: Box::default(),
        })
    }
    pub fn class(&self) -> SensorClass {
        self.class
    }
    /// The simulation time at which the current exposure started: set once
    /// the launch time has passed, cleared at the launch.
    pub fn exposure_start(&self) -> Option<f64> {
        self.start
    }
    pub fn base(&self) -> &Sensor {
        &self.base
    }
    /// The ChSensor state, for its setters and filters before AddSensor.
    pub fn base_mut(&mut self) -> &mut Sensor {
        &mut self.base
    }
    /// The engine that renders the sensor.
    pub fn engine(&self) -> usize {
        self.engine
    }
}

/// A sensor of [SensorManager::add_sensor].
#[derive(Clone, Debug)]
pub enum ManagedSensor {
    /// A ChDynamicSensor (GPS, IMU, tachometer), boxed: it holds the noise
    /// model and keyframes.
    Dynamic(Box<DynamicSensor>),
    /// A ChOptixSensor.
    Rendered(RenderedSensor),
}

/// One rendered sensor whose collection window has passed in
/// [SensorManager::update]: render it on the scene for the exposure
/// `start..end` and stamp its buffer with `time_stamp`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Launch {
    /// The index of the sensor in the manager.
    pub sensor: usize,
    /// Its engine.
    pub engine: usize,
    /// The launch count after the launch.
    pub launched: u32,
    /// Simulation time when the exposure started and ended, in seconds.
    pub start: f64,
    pub end: f64,
    /// `m_time_stamp` of the renderer: the end time in single precision.
    pub time_stamp: f32,
}

/// One engine (ChOptixEngine): the rendered sensors of one update rate and
/// the device that would run them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Engine {
    /// The device id of `SetDeviceList` for this engine.
    pub device: u32,
    /// Indices of its sensors in the manager.
    pub sensors: Vec<usize>,
}

/// Where a sensor of the list lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slot {
    Dynamic(usize),
    Rendered(usize),
    /// A sensor whose filter graph failed, kept by `compiled_quirks`.
    Failed(usize),
}

/// Why [SensorManager::add_sensor] refused a sensor.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AddError {
    /// [MAX_SENSORS] sensors are held.
    Full,
    /// The lag queue of a sensor exceeds its limit.
    LagQueue,
    /// The filter graph is invalid.
    Graph(GraphError),
}

impl fmt::Display for AddError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AddError::Full => write!(f, "the manager holds {MAX_SENSORS} sensors"),
            AddError::LagQueue => write!(f, "the lag queue of the sensor is too long"),
            AddError::Graph(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for AddError {}

/// The most bodies in the list of [SensorManager::sprites].
pub const MAX_SPRITE_BODIES: usize = 4096;

/// ChSensorManager.
#[derive(Debug)]
pub struct SensorManager {
    verbose: bool,
    debug: bool,
    ray_recursions: u32,
    max_engines: u32,
    devices: Vec<u32>,
    list: Vec<Slot>,
    dynamics: DynamicsManager,
    rendered: Vec<RenderedSensor>,
    engines: Vec<Engine>,
    scene: Option<Scene>,
    materials: Vec<Material>,
    sprites: Vec<usize>,
    fsi: Vec<FsiSphRenderSource>,
    next_fsi: i32,
    reconstructions: u32,
    rng_manager_id: u32,
    failed: Vec<Sensor>,
    compiled_quirks: bool,
}

impl Drop for SensorManager {
    /// `~ChSensorManager` frees the slot of the manager id.
    fn drop(&mut self) {
        lock(&MANAGER_SLOTS).remove(&self.rng_manager_id);
    }
}

impl SensorManager {
    /// A manager with the C++ defaults: ray recursions 9, one engine at most,
    /// device list `[0]`, quiet. It takes the lowest free manager id. None
    /// when 2^31 managers exist at the same time.
    pub fn new() -> Option<Self> {
        Some(Self {
            verbose: false,
            debug: false,
            ray_recursions: DEFAULT_RAY_RECURSIONS,
            max_engines: 1,
            devices: vec![0],
            list: Vec::new(),
            dynamics: DynamicsManager::new(),
            rendered: Vec::new(),
            engines: Vec::new(),
            scene: None,
            materials: Vec::new(),
            sprites: Vec::new(),
            fsi: Vec::new(),
            next_fsi: 0,
            reconstructions: 0,
            rng_manager_id: acquire_slot()?,
            failed: Vec::new(),
            compiled_quirks: false,
        })
    }

    /// The manager id of the random streams of its sensors.
    pub fn rng_manager_id(&self) -> u32 {
        self.rng_manager_id
    }

    /// Reproduce the C++ where a refused sensor stays: when the filter graph
    /// of a sensor fails, AddSensor throws after the sensor joined the list
    /// with its ordinal and stream indices (ChSensorManager.cpp, before
    /// `AssignSensor`). Off by default: the manager is left unchanged.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// `AddSensor`: give the sensor its manager id and ordinal (its position
    /// in the list), number the filters that its constructor placed,
    /// initialize its filter graph ([graph::initialize]), lock its filter
    /// list and hand it to an engine or to the dynamics manager. Returns its
    /// index in the list. An engine takes the sensor when the first sensor
    /// of the engine has a rate within [ENGINE_RATE_TOLERANCE] (compared in
    /// single precision, as the C++ `abs` of a float difference); otherwise a
    /// new engine is made while fewer than `GetMaxEngines` exist and the
    /// device list has an entry for it, else the first engine takes it. An
    /// error leaves the manager unchanged (see [Self::set_compiled_quirks]).
    ///
    /// The C++ compares shared pointers and ignores a sensor that it already
    /// holds; here the manager owns its sensors, so no sensor can be added
    /// twice. The C++ reads past the device list when it has fewer entries
    /// than engines (`m_device_list[m_engines.size()]`).
    pub fn add_sensor(&mut self, sensor: ManagedSensor) -> Result<usize, AddError> {
        if self.list.len() >= MAX_SENSORS {
            return Err(AddError::Full);
        }
        let ordinal = self.list.len() as u32;
        match sensor {
            ManagedSensor::Dynamic(mut s) => {
                s.base_mut().register(self.rng_manager_id, ordinal);
                if let Err(e) = graph::initialize(s.base(), s.kind().class()) {
                    return self.refuse(s.base().clone(), e);
                }
                s.base_mut().lock_filter_list();
                let index = self.dynamics.add(*s).ok_or(AddError::LagQueue)?;
                self.list.push(Slot::Dynamic(index));
            }
            ManagedSensor::Rendered(mut s) => {
                s.base.register(self.rng_manager_id, ordinal);
                if let Err(e) = graph::initialize(&s.base, s.class) {
                    return self.refuse(s.base, e);
                }
                if !s.open_access() {
                    return Err(AddError::LagQueue);
                }
                s.base.lock_filter_list();
                let index = self.rendered.len();
                let rate = s.base.update_rate();
                let group = self.engines.iter().position(|e| {
                    e.sensors.first().is_some_and(|&first| {
                        f64::from((self.rendered[first].base.update_rate() - rate).abs())
                            < ENGINE_RATE_TOLERANCE
                    })
                });
                let engine = match group {
                    Some(g) => g,
                    None => {
                        let count = self.engines.len();
                        match self.devices.get(count) {
                            Some(&device) if count < self.max_engines as usize => {
                                self.engines.push(Engine {
                                    device,
                                    sensors: Vec::new(),
                                });
                                count
                            }
                            _ => 0,
                        }
                    }
                };
                self.engines[engine].sensors.push(index);
                s.engine = engine;
                self.rendered.push(s);
                self.list.push(Slot::Rendered(index));
            }
        }
        Ok(self.list.len() - 1)
    }

    fn refuse(&mut self, sensor: Sensor, error: GraphError) -> Result<usize, AddError> {
        if self.compiled_quirks {
            self.failed.push(sensor);
            self.list.push(Slot::Failed(self.failed.len() - 1));
        }
        Err(AddError::Graph(error))
    }

    /// `GetSensorList`: the number of sensors.
    pub fn num_sensors(&self) -> usize {
        self.list.len()
    }

    /// The ChSensor state of sensor `index` of the list.
    pub fn sensor(&self, index: usize) -> Option<&Sensor> {
        Some(match *self.list.get(index)? {
            Slot::Dynamic(i) => self.dynamics.sensor(i)?.base(),
            Slot::Rendered(i) => &self.rendered[i].base,
            Slot::Failed(i) => &self.failed[i],
        })
    }

    /// The dynamic sensor at `index` of the list, if it is one.
    pub fn dynamic_sensor(&self, index: usize) -> Option<&DynamicSensor> {
        match *self.list.get(index)? {
            Slot::Dynamic(i) => self.dynamics.sensor(i),
            _ => None,
        }
    }

    /// The rendered sensor at `index` of the list, if it is one.
    pub fn rendered_sensor(&self, index: usize) -> Option<&RenderedSensor> {
        match *self.list.get(index)? {
            Slot::Rendered(i) => self.rendered.get(i),
            _ => None,
        }
    }

    /// The rendered sensor at `index` for its setters, which a C++ program
    /// calls on the pointer that it keeps. Its filter list is locked.
    pub fn rendered_sensor_mut(&mut self, index: usize) -> Option<&mut RenderedSensor> {
        match *self.list.get(index)? {
            Slot::Rendered(i) => self.rendered.get_mut(i),
            _ => None,
        }
    }

    /// `GetMostRecentBuffer` of the dynamic sensor at `index` of the list at
    /// time `time`. None for another sensor or one without an access filter.
    pub fn most_recent_buffer(&mut self, index: usize, time: f64) -> Option<Reading> {
        match *self.list.get(index)? {
            Slot::Dynamic(i) => self.dynamics.most_recent_buffer(i, time),
            _ => None,
        }
    }

    /// `ChFilterAccess::Apply` for the rendered sensor at `index` of the
    /// list: queue the buffer that the caller made from a [Launch] with the
    /// filters before the one at `filter`. Returns false, with nothing
    /// queued, unless `filter` is an access filter of the kind of the frame.
    /// With [Self::set_compiled_quirks] the metadata is lost as in the C++.
    pub fn deliver(&mut self, index: usize, filter: usize, frame: SensorFrame) -> bool {
        let quirks = self.compiled_quirks;
        self.rendered_sensor_mut(index)
            .is_some_and(|s| s.deliver(filter, frame, quirks))
    }

    /// `GetMostRecentBuffer` of a ray-traced sensor at time `time`: the
    /// newest buffer of its last access filter of `kind` whose lag has
    /// passed, or None before the first. The error is the message that the
    /// C++ throws without such a filter.
    pub fn most_recent_frame(
        &mut self,
        index: usize,
        kind: BufferKind,
        time: f64,
    ) -> Result<Option<&SensorFrame>, String> {
        self.rendered_sensor_mut(index)
            .ok_or_else(|| format!("no ray-traced sensor {index}"))?
            .most_recent_frame(kind, time)
    }

    /// `GetNumEngines`.
    pub fn num_engines(&self) -> usize {
        self.engines.len()
    }

    /// `GetEngine`: None past the last engine, where the C++ prints an error
    /// and returns null.
    pub fn engine(&self, index: usize) -> Option<&Engine> {
        self.engines.get(index)
    }

    /// `SetDeviceList`. Refuses an empty list or one longer than
    /// [MAX_DEVICES] and keeps the old one: the C++ takes any list and then
    /// reads past an empty one when it makes an engine.
    pub fn set_device_list(&mut self, devices: &[u32]) -> bool {
        if devices.is_empty() || devices.len() > MAX_DEVICES {
            return false;
        }
        self.devices = devices.to_vec();
        true
    }

    /// `GetDeviceList`.
    pub fn device_list(&self) -> &[u32] {
        &self.devices
    }

    /// `GetMaxEngines`.
    pub fn max_engines(&self) -> u32 {
        self.max_engines
    }

    /// `SetMaxEngines`: values outside 1 to [MAX_ENGINES] are ignored, as in
    /// C++. Returns whether the value was taken.
    pub fn set_max_engines(&mut self, groups: i32) -> bool {
        let ok = groups > 0 && groups < 1000;
        if ok {
            self.max_engines = groups as u32;
        }
        ok
    }

    /// `SetRayRecursions`: a negative value is ignored, as in C++. Returns
    /// whether the value was taken.
    pub fn set_ray_recursions(&mut self, recursions: i32) -> bool {
        let ok = recursions >= 0;
        if ok {
            self.ray_recursions = recursions as u32;
        }
        ok
    }

    /// `GetRayRecursions`.
    pub fn ray_recursions(&self) -> u32 {
        self.ray_recursions
    }

    /// `SetVerbose`.
    pub fn set_verbose(&mut self, verbose: bool) {
        self.verbose = verbose;
    }

    /// `GetVerbose`.
    pub fn verbose(&self) -> bool {
        self.verbose
    }

    /// `SetDebug`.
    pub fn set_debug(&mut self, debug: bool) {
        self.debug = debug;
    }

    /// Whether `SetDebug` turned the debug options on.
    pub fn debug(&self) -> bool {
        self.debug
    }

    /// `SetRandomSeed`: a fixed base seed for every manager of the process.
    /// Set it before the sensors are added.
    pub fn set_random_seed(seed: u32) {
        *lock(&FIXED_SEED) = Some(seed);
    }

    /// `ClearRandomSeed`.
    pub fn clear_random_seed() {
        *lock(&FIXED_SEED) = None;
    }

    /// `HasRandomSeed`.
    pub fn has_random_seed() -> bool {
        lock(&FIXED_SEED).is_some()
    }

    /// `GetDeterministicSeed` of the stream of one filter of a sensor: the
    /// base seed plus [make_rng_stream_id], with 64-bit wrapping. The
    /// identity is checked before the seed is read, so a sensor that no
    /// manager registered fails whether or not a seed is set. Without a
    /// fixed seed the C++ returns a clock reading; here `Ok(None)` tells the
    /// caller to use its own entropy, because WebAssembly has no clock.
    pub fn deterministic_seed(
        sensor: &Sensor,
        usage: RngUsage,
        filter_stream_index: u32,
    ) -> Result<Option<u64>, RngError> {
        let (ordinal, manager) = (sensor.rng_sensor_ordinal(), sensor.rng_manager_id());
        if ordinal == UNASSIGNED_RNG_ID || manager == UNASSIGNED_RNG_ID {
            return Err(RngError::NoIdentity(sensor.name().to_owned()));
        }
        if filter_stream_index == UNASSIGNED_RNG_ID {
            return Err(RngError::NoStreamIndex(sensor.name().to_owned()));
        }
        if matches!(usage, RngUsage::Unknown | RngUsage::Count) {
            return Err(RngError::UndeclaredUsage);
        }
        let Some(base) = *lock(&FIXED_SEED) else {
            return Ok(None);
        };
        let id = make_rng_stream_id(manager, ordinal, filter_stream_index, usage as u32)?;
        Ok(Some(u64::from(base).wrapping_add(id)))
    }

    /// `ReconstructScenes`: build the scene of the rendered sensors again
    /// from the bodies of the system, with the materials and the sprites of
    /// the attached SPH systems. None, with the old scene kept, when the
    /// system has an invalid pose or the sprites exceed their limit.
    pub fn reconstruct_scenes(&mut self, system: &System, materials: Vec<Material>) -> Option<()> {
        let scene = Scene::from_system(system, materials.clone())?;
        let scene = super::fsi_render::with_sprites_with(scene, &self.fsi, self.compiled_quirks)?;
        self.scene = Some(scene);
        self.materials = materials;
        self.reconstructions += 1;
        Some(())
    }

    /// How often [SensorManager::reconstruct_scenes] built a scene.
    pub fn num_reconstructions(&self) -> u32 {
        self.reconstructions
    }

    /// The scene of the last reconstruction.
    pub fn scene(&self) -> Option<&Scene> {
        self.scene.as_ref()
    }

    /// `ChOptixScene::AddSprite`: keep the index of a body that is only for
    /// visualization, once more if it is in the list. As in C++, no engine
    /// draws the list. Returns false at [MAX_SPRITE_BODIES].
    pub fn add_sprite(&mut self, body: usize) -> bool {
        let room = self.sprites.len() < MAX_SPRITE_BODIES;
        if room {
            self.sprites.push(body);
        }
        room
    }

    /// `ChOptixScene::SetSprites`: replace the list. Returns false with the
    /// old list kept above [MAX_SPRITE_BODIES].
    pub fn set_sprites(&mut self, bodies: &[usize]) -> bool {
        let fits = bodies.len() <= MAX_SPRITE_BODIES;
        if fits {
            self.sprites = bodies.to_vec();
        }
        fits
    }

    /// `ChOptixScene::GetSprite`: None past the end, where C++ reads outside
    /// its list.
    pub fn sprite(&self, index: usize) -> Option<usize> {
        self.sprites.get(index).copied()
    }

    /// `ChOptixScene::GetSprites`.
    pub fn sprites(&self) -> &[usize] {
        &self.sprites
    }

    /// `AttachFsiSphSystem`: render the fluid markers of an SPH system as
    /// sprites in the next reconstruction. `positions` are the marker
    /// positions in metres and `initial_spacing` the spacing of the SPH
    /// system. Returns the handle, counted from 0. None, with nothing
    /// attached, for invalid options or markers, or past
    /// [MAX_FSI_SOURCES] sources.
    pub fn attach_fsi_sph_system(
        &mut self,
        positions: Vec<Vec3>,
        initial_spacing: f64,
        options: FsiSphRenderOptions,
    ) -> Option<i32> {
        if self.fsi.len() >= MAX_FSI_SOURCES {
            return None;
        }
        let source = FsiSphRenderSource::new(self.next_fsi, positions, initial_spacing, options)?;
        self.fsi.push(source);
        self.next_fsi += 1;
        Some(self.next_fsi - 1)
    }

    /// Replace the marker positions of an attached system after a step.
    pub fn update_fsi_sph_markers(&mut self, handle: i32, positions: Vec<Vec3>) -> Option<()> {
        self.fsi
            .iter_mut()
            .find(|s| s.id == handle)?
            .set_positions(positions)
    }

    /// `DetachFsiSphSystem`. Returns whether the handle was attached.
    pub fn detach_fsi_sph_system(&mut self, handle: i32) -> bool {
        let before = self.fsi.len();
        self.fsi.retain(|s| s.id != handle);
        before != self.fsi.len()
    }

    /// `ClearFsiSphSystems`.
    pub fn clear_fsi_sph_systems(&mut self) {
        self.fsi.clear();
    }

    /// The attached SPH systems.
    pub fn fsi_sph_sources(&self) -> &[FsiSphRenderSource] {
        &self.fsi
    }

    /// `Update` after a step at simulation time `time`: the dynamics manager
    /// updates the dynamic sensors with the bodies and the gravity, then each
    /// rendered sensor whose launch time has passed records the start of its
    /// exposure, and each one whose collection window has also passed
    /// launches. The tests of ChOptixEngine::UpdateSensors compare the time
    /// with `launches / rate` in single precision, less 1e-7 s. Returns the
    /// launches; None, with every sensor unchanged, when the dynamics manager
    /// refuses the update.
    pub fn update(&mut self, time: f64, gravity: Vec3, bodies: &[Body]) -> Option<Vec<Launch>> {
        if !time.is_finite() {
            return None;
        }
        self.dynamics.update(time, gravity, bodies)?;
        let mut launches = Vec::new();
        let mut indices: Vec<usize> = Vec::with_capacity(self.rendered.len());
        for engine in &self.engines {
            indices.extend(&engine.sensors);
        }
        for &i in &indices {
            let s = &mut self.rendered[i];
            let start = f64::from(s.base.num_launches() as f32 / s.base.update_rate());
            if time > start - 1e-7 && s.start.is_none() {
                s.start = Some(time);
            }
        }
        for &i in &indices {
            let s = &mut self.rendered[i];
            let b = &s.base;
            let due = f64::from(b.num_launches() as f32 / b.update_rate() + b.collection_window());
            if time > due - 1e-7 {
                s.base.increment_num_launches();
                launches.push(Launch {
                    sensor: self
                        .list
                        .iter()
                        .position(|&x| x == Slot::Rendered(i))
                        .unwrap_or(usize::MAX),
                    engine: s.engine,
                    launched: s.base.num_launches(),
                    start: s.start.take().unwrap_or(time),
                    end: time,
                    time_stamp: time as f32,
                });
            }
        }
        Some(launches)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Frame;
    use crate::sensor::base::{Filter, FilterKind};

    #[test]
    fn stream_keys_pack_four_fields() {
        assert_eq!(
            make_rng_stream_id(1, 2, 3, 4),
            Ok((((1u64 << 20 | 2) << 8 | 3) << 5) | 4)
        );
        assert_eq!(
            make_rng_stream_id(0, 0, 0, 32),
            Err(RngError::UsageOutOfRange)
        );
        assert_eq!(
            make_rng_stream_id(0, 0, 256, 31),
            Err(RngError::TooManyFilters)
        );
    }

    #[test]
    fn engines_group_by_rate() {
        let mut m = SensorManager::new().unwrap();
        let cam = |rate| {
            let mut base = Sensor::new(0, rate, Frame::IDENTITY, 0.).unwrap();
            base.push_filter(Filter::new(FilterKind::ImageHalf4ToRgba8));
            ManagedSensor::Rendered(RenderedSensor::new(SensorClass::Camera, base).unwrap())
        };
        assert!(m.set_max_engines(2));
        assert!(m.set_device_list(&[3, 5]));
        m.add_sensor(cam(10.)).unwrap();
        m.add_sensor(cam(20.)).unwrap();
        m.add_sensor(cam(30.)).unwrap();
        m.add_sensor(cam(20.0005)).unwrap();
        assert_eq!(m.num_engines(), 2);
        assert_eq!(m.engine(0).unwrap().sensors, [0, 2]);
        assert_eq!(
            m.engine(1).unwrap(),
            &Engine {
                device: 5,
                sensors: vec![1, 3]
            }
        );
        assert_eq!(m.sensor(3).unwrap().rng_sensor_ordinal(), 3);
        assert!(m.sensor(3).unwrap().filter_list_locked());
    }
}
