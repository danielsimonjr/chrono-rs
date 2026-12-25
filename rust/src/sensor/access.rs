//! ChFilterAccess: the queue that holds the buffers of a sensor until its lag
//! has passed. Every launch puts one buffer in; `GetBuffer` delivers the
//! newest one whose time stamp plus the lag has passed.

use super::base::{BufferKind, Sensor};
use std::collections::VecDeque;

/// Largest lag queue of one sensor, in buffers.
pub const MAX_LAG_BUFFERS: usize = 1_000_000;

/// The queue of a ChFilterAccess and the buffer that the user holds.
#[derive(Clone, Debug, PartialEq)]
pub struct LagQueue<T> {
    capacity: usize,
    held: VecDeque<T>,
    user: Option<T>,
}

impl<T> LagQueue<T> {
    /// The queue that `Initialize` sizes as `1 + ceil((lag + window) rate)`
    /// in f32. A later change of the lag delays the delivery but keeps this
    /// size. None for more than [MAX_LAG_BUFFERS] buffers: Chrono casts an
    /// unbounded size to `unsigned int`.
    pub fn new(sensor: &Sensor) -> Option<Self> {
        let periods = (sensor.lag() + sensor.collection_window()) * sensor.update_rate();
        let count = f64::from(periods.ceil());
        (count < MAX_LAG_BUFFERS as f64).then(|| Self {
            capacity: 1 + count as usize,
            held: VecDeque::new(),
            user: None,
        })
    }

    /// The most buffers that the queue holds.
    pub fn capacity(&self) -> usize {
        self.capacity
    }

    /// The buffers in the queue and the delivered one.
    pub fn buffers(&self) -> impl Iterator<Item = &T> {
        self.held.iter().chain(&self.user)
    }

    /// The buffer that the next [Self::push] drops.
    pub fn next_dropped(&self) -> Option<&T> {
        self.held
            .front()
            .filter(|_| self.held.len() >= self.capacity)
    }

    /// `Apply`: queue the buffer of a launch. A full queue drops its oldest.
    pub fn push(&mut self, buffer: T) {
        self.held.push_back(buffer);
        while self.held.len() > self.capacity {
            self.held.pop_front();
        }
    }

    /// `GetBuffer` at simulation time `time`: deliver every held buffer with
    /// `time > stamp + lag - 1e-7` and return the newest one delivered so
    /// far, or None before the first delivery. The time and the sum of the
    /// stamp and the lag are rounded to f32 as in the C++.
    pub fn deliver(&mut self, time: f64, lag: f32, stamp: impl Fn(&T) -> f32) -> Option<&T> {
        let now = f64::from(time as f32);
        while let Some(front) = self.held.front() {
            if now <= f64::from(stamp(front) + lag) - 1e-7 {
                break;
            }
            self.user = self.held.pop_front();
        }
        self.user.as_ref()
    }
}

/// One entry of `centroids`, `avg_velocity` and `amplitudes` of a radar
/// buffer, in f32 as Chrono stores them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RadarCluster {
    pub centroid: [f32; 3],
    pub velocity: [f32; 3],
    pub amplitude: f32,
}

/// What a lidar or radar buffer holds beside its elements
/// (`CopyAccessSpecificMetadata`); the default for the images.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrameMeta {
    /// `Beam_return_count`.
    pub returns: u32,
    /// `Dual_return` of a lidar buffer.
    pub dual: bool,
    /// `invalid_returns` of a radar buffer.
    pub invalid: u32,
    /// The clusters of a radar buffer (`Num_clusters`).
    pub clusters: Vec<RadarCluster>,
}

/// A SensorBuffer of a ray-traced sensor. The elements are the bytes of the
/// pixel structs of ChSensorBuffer.h, little-endian and row by row, so that
/// one type serves every buffer kind.
#[derive(Clone, Debug, PartialEq)]
pub struct SensorFrame {
    kind: BufferKind,
    width: u32,
    height: u32,
    bytes: Vec<u8>,
    /// `LaunchedCount`: [super::manager::Launch::launched].
    pub launched: u32,
    /// `TimeStamp`: [super::manager::Launch::time_stamp].
    pub time_stamp: f32,
    pub meta: FrameMeta,
}

impl BufferKind {
    /// The bytes of one element of the C++ buffer; None for the buffers of
    /// the dynamic sensors, which [super::dynamic::Reading] holds.
    pub fn element_size(self) -> Option<usize> {
        Some(match self {
            BufferKind::R8 => 1,
            BufferKind::Rgba8 | BufferKind::Semantic | BufferKind::Depth => 4,
            BufferKind::Rgba16 | BufferKind::RgbdHalf4 | BufferKind::Half4 | BufferKind::Di => 8,
            BufferKind::Normal => 12,
            BufferKind::Float4 | BufferKind::Xyzi => 16,
            BufferKind::Radar | BufferKind::RadarXyz => 32,
            _ => return None,
        })
    }
}

impl SensorFrame {
    /// A buffer of `width` by `height` elements. A lidar buffer in dual mode
    /// has two elements for each beam. None for an empty image, a kind of a
    /// dynamic sensor, a wrong number of bytes, more returns than elements or
    /// a stamp that is not finite.
    pub fn new(
        kind: BufferKind,
        [width, height]: [u32; 2],
        mut bytes: Vec<u8>,
        launched: u32,
        time_stamp: f32,
        meta: FrameMeta,
    ) -> Option<Self> {
        Self::fits(kind, [width, height], bytes.len(), time_stamp, &meta)?;
        // A queue counts the length of its frames, so they keep no spare memory.
        bytes.shrink_to_fit();
        Some(Self {
            kind,
            width,
            height,
            bytes,
            launched,
            time_stamp,
            meta,
        })
    }

    /// Whether [Self::new] takes a buffer of `length` bytes.
    pub(crate) fn fits(
        kind: BufferKind,
        [width, height]: [u32; 2],
        length: usize,
        time_stamp: f32,
        meta: &FrameMeta,
    ) -> Option<()> {
        let lidar = matches!(kind, BufferKind::Di | BufferKind::Xyzi);
        let radar = matches!(kind, BufferKind::Radar | BufferKind::RadarXyz);
        let echoes = if meta.dual { 2 } else { 1 };
        let count = (width as usize)
            .checked_mul(height as usize)?
            .checked_mul(echoes)?;
        let valid = count > 0
            && length == count.checked_mul(kind.element_size()?)?
            && meta.returns as usize <= count
            && (lidar || !meta.dual)
            && (lidar || radar || meta.returns == 0)
            && (radar || (meta.invalid == 0 && meta.clusters.is_empty()))
            && time_stamp.is_finite();
        valid.then_some(())
    }

    pub fn kind(&self) -> BufferKind {
        self.kind
    }

    /// `Width` and `Height`.
    pub fn size(&self) -> [u32; 2] {
        [self.width, self.height]
    }

    /// `Buffer`: the elements.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// The copy that `ChFilterAccess::Apply` queues. A point cloud or a
    /// processed radar buffer becomes one row of `Beam_return_count`
    /// elements. The OptiX `Apply` leaves the metadata out and copies width
    /// by height elements, half of a dual lidar scan
    /// (ChFilterAccess.cpp:284-440), so the user reads a return count of 0,
    /// no dual flag and no clusters; `compiled_quirks` gives that buffer.
    pub(crate) fn for_access(mut self, compiled_quirks: bool) -> Self {
        let size = self.kind.element_size().unwrap_or(1);
        if matches!(self.kind, BufferKind::Xyzi | BufferKind::RadarXyz) {
            (self.width, self.height) = (self.meta.returns, 1);
            self.bytes.truncate(self.meta.returns as usize * size);
        }
        if compiled_quirks {
            let copied = self.width as usize * self.height as usize * size;
            self.bytes.truncate(copied);
            self.meta = FrameMeta::default();
        }
        self.bytes.shrink_to_fit();
        self
    }
}
