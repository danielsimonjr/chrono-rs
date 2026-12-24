//! ChSensor and ChFilter: the state that every sensor of chrono_sensor
//! shares (parent body, update rate, lag, collection window, offset pose,
//! name, launch count) and its filter list, with the stream indices of the
//! random numbers that ChSensorManager hands out. Rates are in Hz and times
//! in seconds, kept in single precision where Chrono stores them as `float`.

use crate::math::Frame;
use std::collections::VecDeque;

/// CH_SENSOR_UNASSIGNED_RNG_ID: the ordinal, manager id or stream index of a
/// sensor or filter before ChSensorManager::AddSensor registers it.
pub const UNASSIGNED_RNG_ID: u32 = u32::MAX;

/// Largest number of filters on one sensor: the stream index field of the
/// random stream key holds 2^8 values (CH_RNG_FILTER_BITS).
pub const MAX_FILTERS: usize = 1 << 8;

/// Largest name of a sensor or a filter, in bytes.
pub const MAX_NAME_BYTES: usize = 4096;

/// The element types of the buffers of ChSensorBuffer.h that a filter takes
/// and gives. `Half4` and `Float4` have no access filter: no
/// `ChFilterAccess` alias reads them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BufferKind {
    /// One byte per pixel (SensorDeviceR8Buffer).
    R8,
    /// Four bytes per pixel (PixelRGBA8).
    Rgba8,
    /// Four 16-bit channels (PixelRGBA16).
    Rgba16,
    /// Four half floats: color and distance (PixelRGBDHalf4).
    RgbdHalf4,
    /// Four half floats of linear color (PixelHalf4).
    Half4,
    /// Class and instance labels (PixelSemantic).
    Semantic,
    /// One float of depth in metres (PixelDepth).
    Depth,
    /// Four floats (PixelFloat4).
    Float4,
    /// Three floats of the surface normal (PixelNormal).
    Normal,
    /// Lidar distance in metres and intensity (PixelDI).
    Di,
    /// Lidar point and intensity (PixelXYZI).
    Xyzi,
    /// Radar returns (RadarReturn).
    Radar,
    /// Radar points in Cartesian coordinates (RadarXYZReturn).
    RadarXyz,
    /// Accelerometer data in m/s² (AccelData).
    Accel,
    /// Gyroscope data in rad/s (GyroData).
    Gyro,
    /// Magnetometer data in gauss (MagnetData).
    Magnet,
    /// Longitude, latitude, altitude and time (GPSData).
    Gps,
    /// Rotational speed in rpm (TachometerData).
    Tachometer,
}

impl BufferKind {
    /// Every kind, in the order of the declarations above.
    pub const ALL: [BufferKind; 18] = [
        BufferKind::R8,
        BufferKind::Rgba8,
        BufferKind::Rgba16,
        BufferKind::RgbdHalf4,
        BufferKind::Half4,
        BufferKind::Semantic,
        BufferKind::Depth,
        BufferKind::Float4,
        BufferKind::Normal,
        BufferKind::Di,
        BufferKind::Xyzi,
        BufferKind::Radar,
        BufferKind::RadarXyz,
        BufferKind::Accel,
        BufferKind::Gyro,
        BufferKind::Magnet,
        BufferKind::Gps,
        BufferKind::Tachometer,
    ];

    /// The `ChFilter...AccessName` constant of ChSensor.h that
    /// GetMostRecentBuffer names when no access filter of this kind is in the
    /// list. `ChFilterFloat4AccessName` exists without an access alias;
    /// `Half4` has no name.
    pub fn access_name(self) -> Option<&'static str> {
        Some(match self {
            BufferKind::R8 => "ChFilterR8Access",
            BufferKind::Rgba8 => "ChFilterRGBA8Access",
            BufferKind::Rgba16 => "ChFilterRGBA16Access",
            BufferKind::RgbdHalf4 => "ChFilterRGBDHalf4Access",
            BufferKind::Half4 => return None,
            BufferKind::Semantic => "ChFilterSemanticAccess",
            BufferKind::Depth => "ChFilterDepthAccess",
            BufferKind::Float4 => "ChFilterFloat4Access",
            BufferKind::Normal => "ChFilterNormalAccess",
            BufferKind::Di => "ChFilterDIAccess",
            BufferKind::Xyzi => "ChFilterXYZIAccess",
            BufferKind::Radar => "ChFilterRadarAccess",
            BufferKind::RadarXyz => "ChFilterRadarXYZAccess",
            BufferKind::Accel => "ChFilterAccelAccess",
            BufferKind::Gyro => "ChFilterGyroAccess",
            BufferKind::Magnet => "ChFilterMagnetAccess",
            BufferKind::Gps => "ChFilterGPSAccess",
            BufferKind::Tachometer => "ChFilterTachometerAccess",
        })
    }

    /// Whether a `ChFilterAccess` alias reads this kind: every kind with an
    /// access name except `Float4`.
    pub fn has_access_filter(self) -> bool {
        !matches!(self, BufferKind::Half4 | BufferKind::Float4)
    }
}

/// The filter classes of chrono_sensor/filters. The parameters of a filter
/// live in the Rust item that applies it; this kind names the class in the
/// filter list of a [Sensor].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FilterKind {
    /// `ChFilterAccess<B, U>` of one buffer kind: the user-visible copy.
    Access(BufferKind),
    GpsUpdate,
    AccelerometerUpdate,
    GyroscopeUpdate,
    MagnetometerUpdate,
    TachometerUpdate,
    Grayscale,
    CameraExposureCorrect,
    CameraNoiseConstNormal,
    CameraNoisePixDep,
    ImageHalf4ToRgba8,
    RgbdHalf4ToImageHalf4,
    RgbdHalf4ToR8,
    ImageHalf4ToRgba16,
    DepthToRgba8,
    NormalToRgba8,
    ImageResize,
    ImgAlias,
    LidarIntensityClip,
    LidarNoiseXyzi,
    LidarReduce,
    PcFromDepth,
    PhysCameraAggregator,
    PhysCameraDefocusBlur,
    PhysCameraExpsrToDv,
    PhysCameraNoise,
    PhysCameraVignetting,
    RadarProcess,
    RadarSavePc,
    RadarXyzReturn,
    RadarVisualizeCluster,
    RadarXyzVisualize,
    Save,
    SavePtCloud,
    Visualize,
    VisualizePointCloud,
}

impl FilterKind {
    /// Every kind but the access filters, in the order of the filter
    /// classes of createSensorManager.
    pub const NAMED: [FilterKind; 35] = [
        FilterKind::GpsUpdate,
        FilterKind::AccelerometerUpdate,
        FilterKind::GyroscopeUpdate,
        FilterKind::MagnetometerUpdate,
        FilterKind::TachometerUpdate,
        FilterKind::Grayscale,
        FilterKind::CameraExposureCorrect,
        FilterKind::CameraNoiseConstNormal,
        FilterKind::CameraNoisePixDep,
        FilterKind::ImageHalf4ToRgba8,
        FilterKind::RgbdHalf4ToImageHalf4,
        FilterKind::RgbdHalf4ToR8,
        FilterKind::ImageHalf4ToRgba16,
        FilterKind::DepthToRgba8,
        FilterKind::NormalToRgba8,
        FilterKind::ImageResize,
        FilterKind::ImgAlias,
        FilterKind::LidarIntensityClip,
        FilterKind::LidarNoiseXyzi,
        FilterKind::LidarReduce,
        FilterKind::PcFromDepth,
        FilterKind::PhysCameraAggregator,
        FilterKind::PhysCameraDefocusBlur,
        FilterKind::PhysCameraExpsrToDv,
        FilterKind::PhysCameraNoise,
        FilterKind::PhysCameraVignetting,
        FilterKind::RadarProcess,
        FilterKind::RadarSavePc,
        FilterKind::RadarXyzReturn,
        FilterKind::RadarVisualizeCluster,
        FilterKind::RadarXyzVisualize,
        FilterKind::Save,
        FilterKind::SavePtCloud,
        FilterKind::Visualize,
        FilterKind::VisualizePointCloud,
    ];

    /// The name that the C++ constructor gives without a name argument.
    /// The update filters take no name. ChFilterPhysCameraExpsrToDV defaults
    /// to "Vignetting Filter in Phys Camera", as its header does.
    pub fn default_name(self) -> &'static str {
        match self {
            FilterKind::Access(_) => "CopyToFilter",
            FilterKind::GpsUpdate => "GPS Updater",
            FilterKind::AccelerometerUpdate => "Accelerometer Updater",
            FilterKind::GyroscopeUpdate => "Gyroscope Updater",
            FilterKind::MagnetometerUpdate => "Magnetometer Updater",
            FilterKind::TachometerUpdate => "Tachometer Updater",
            FilterKind::Grayscale => "Grayscale",
            FilterKind::CameraExposureCorrect => "ChFilterCameraExposureCorrect",
            FilterKind::CameraNoiseConstNormal => "ChFilterCameraNoiseConstNormal",
            FilterKind::CameraNoisePixDep => "ChFilterCameraNoisePixDep",
            FilterKind::ImageHalf4ToRgba8 => "ImageHalf4ToRGBA8",
            FilterKind::RgbdHalf4ToImageHalf4 => "RGBDHalf4ToImageHalf4",
            FilterKind::RgbdHalf4ToR8 => "RGBDHalf4ToR8",
            FilterKind::ImageHalf4ToRgba16 => "ImageHalf4ToRGBA16",
            FilterKind::DepthToRgba8 => "DepthToRGBA8",
            FilterKind::NormalToRgba8 => "NormalToRGBA8",
            FilterKind::ImageResize => "ImageResize",
            FilterKind::ImgAlias => "ImgAlias",
            FilterKind::LidarIntensityClip => "ChFilterLidarIntensityClip",
            FilterKind::LidarNoiseXyzi => "ChFilterLidarNoiseXYZI",
            FilterKind::LidarReduce => "ChFilterLidarReduce",
            FilterKind::PcFromDepth => "",
            FilterKind::PhysCameraAggregator => "Aggregation Filter in Phys Camera",
            FilterKind::PhysCameraDefocusBlur => "Defocus Blur Filter in Phys Camera",
            FilterKind::PhysCameraExpsrToDv | FilterKind::PhysCameraVignetting => {
                "Vignetting Filter in Phys Camera"
            }
            FilterKind::PhysCameraNoise => "Noise Model Filter in Phys Camera",
            FilterKind::RadarProcess => "ChFilterRadarProcess",
            FilterKind::RadarSavePc => "ChFilterRadarSavePC",
            FilterKind::RadarXyzReturn => "ChFilterRadarXYZReturn",
            FilterKind::RadarVisualizeCluster | FilterKind::RadarXyzVisualize => {
                "ChFilterVisualizeRadarPC"
            }
            FilterKind::Save => "ChFilterSave",
            FilterKind::SavePtCloud => "ChFilterSavePtCloud",
            FilterKind::Visualize => "ChFilterVisualize",
            FilterKind::VisualizePointCloud => "ChFilterVisualizePointCloud",
        }
    }
}

/// ChFilter: one entry of the filter list of a sensor. The name and the
/// stream index of its random numbers, which ChSensor::PushFilter or
/// ChSensorManager::AddSensor assigns.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Filter {
    kind: FilterKind,
    name: String,
    rng_stream_index: u32,
}

impl Filter {
    /// A filter with the default name of its class.
    pub fn new(kind: FilterKind) -> Self {
        Self {
            kind,
            name: kind.default_name().to_owned(),
            rng_stream_index: UNASSIGNED_RNG_ID,
        }
    }

    /// A filter with a name. An empty name gives the default name of the
    /// class. ChFilterAccess and the image operations without CUDA do so;
    /// the image operations of the CUDA build keep the empty name. None for a name longer than [MAX_NAME_BYTES] or with
    /// a NUL byte.
    pub fn named(kind: FilterKind, name: &str) -> Option<Self> {
        if name.len() > MAX_NAME_BYTES || name.contains('\0') {
            return None;
        }
        let mut filter = Self::new(kind);
        if !name.is_empty() {
            filter.name = name.to_owned();
        }
        Some(filter)
    }

    pub fn kind(&self) -> FilterKind {
        self.kind
    }

    /// `Name()`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `GetRngStreamIndex`: [UNASSIGNED_RNG_ID] until the sensor or the
    /// manager numbers the filter.
    pub fn rng_stream_index(&self) -> u32 {
        self.rng_stream_index
    }
}

/// ChSensor: the parent body (an index into the bodies of an update), the
/// update rate, the lag and collection window, the offset pose, the name,
/// the launch count, the filter list and the identity of its random streams.
#[derive(Clone, Debug, PartialEq)]
pub struct Sensor {
    parent: usize,
    rate: f32,
    offset: Frame,
    lag: f32,
    window: f32,
    launches: u32,
    name: String,
    filters: VecDeque<Filter>,
    locked: bool,
    rng_ordinal: u32,
    rng_manager: u32,
    next_rng: u32,
}

fn valid_rate(rate: f32) -> bool {
    rate.is_finite() && rate > 0. && (1. / rate).is_finite()
}

fn valid_pose(offset: &Frame) -> bool {
    offset.position.is_finite() && (offset.rotation.norm() - 1.).abs() < 1e-9
}

impl Sensor {
    /// Construct at simulation time `time`, as Chrono does inside a running
    /// system: the launch count starts at `trunc(time rate)`. The rate must
    /// be positive with a finite inverse and the offset rotation a unit
    /// quaternion. The name is empty, as in C++.
    pub fn new(parent: usize, rate: f32, offset: Frame, time: f64) -> Option<Self> {
        let launches = time * f64::from(rate);
        let valid = valid_rate(rate)
            && launches >= 0.
            && launches < f64::from(i32::MAX)
            && valid_pose(&offset);
        valid.then(|| Self {
            parent,
            rate,
            offset,
            lag: 0.,
            window: 0.,
            launches: launches as u32,
            name: String::new(),
            filters: VecDeque::new(),
            locked: false,
            rng_ordinal: UNASSIGNED_RNG_ID,
            rng_manager: UNASSIGNED_RNG_ID,
            next_rng: 0,
        })
    }

    /// `GetParent`: the index of the parent body.
    pub fn parent(&self) -> usize {
        self.parent
    }

    /// `SetOffsetPose`. Refuses a non-finite position or a rotation that is
    /// not a unit quaternion and keeps the pose.
    pub fn set_offset_pose(&mut self, offset: Frame) -> bool {
        if !valid_pose(&offset) {
            return false;
        }
        self.offset = offset;
        true
    }

    /// `GetOffsetPose`.
    pub fn offset_pose(&self) -> Frame {
        self.offset
    }

    /// `SetName`. Refuses a name longer than [MAX_NAME_BYTES] or with a NUL
    /// byte and keeps the old one.
    pub fn set_name(&mut self, name: &str) -> bool {
        if name.len() > MAX_NAME_BYTES || name.contains('\0') {
            return false;
        }
        self.name = name.to_owned();
        true
    }

    /// `GetName`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `GetUpdateRate`, in Hz.
    pub fn update_rate(&self) -> f32 {
        self.rate
    }

    /// `SetUpdateRate`. The C++ stores any value; a rate that is not positive
    /// or has no finite inverse is refused here, because the schedule divides
    /// by it. The collection window keeps its value.
    pub fn set_update_rate(&mut self, rate: f32) -> bool {
        if !valid_rate(rate) {
            return false;
        }
        self.rate = rate;
        true
    }

    /// `SetLag`: a negative lag becomes zero. NaN is refused.
    pub fn set_lag(&mut self, lag: f32) -> bool {
        if lag.is_nan() {
            return false;
        }
        self.lag = lag.max(0.);
        true
    }

    /// `GetLag`, in seconds.
    pub fn lag(&self) -> f32 {
        self.lag
    }

    /// `SetCollectionWindow`: clamped to `[0, 1 / rate]`. NaN is refused.
    pub fn set_collection_window(&mut self, window: f32) -> bool {
        if window.is_nan() {
            return false;
        }
        self.window = window.clamp(0., 1. / self.rate);
        true
    }

    /// `GetCollectionWindow`, in seconds.
    pub fn collection_window(&self) -> f32 {
        self.window
    }

    /// `GetNumLaunches`.
    pub fn num_launches(&self) -> u32 {
        self.launches
    }

    /// `IncrementNumLaunches`. Wraps at 2^32 as the unsigned C++ counter.
    pub fn increment_num_launches(&mut self) {
        self.launches = self.launches.wrapping_add(1);
    }

    pub(crate) fn set_num_launches(&mut self, launches: u32) {
        self.launches = launches;
    }

    /// `GetFilterList`, front to back.
    pub fn filter_list(&self) -> impl ExactSizeIterator<Item = &Filter> {
        self.filters.iter()
    }

    /// The number of filters in the list.
    pub fn num_filters(&self) -> usize {
        self.filters.len()
    }

    fn push(&mut self, mut filter: Filter, front: bool) -> bool {
        if self.locked || self.filters.len() >= MAX_FILTERS {
            return false;
        }
        filter.rng_stream_index = self.next_rng;
        self.next_rng += 1;
        if front {
            self.filters.push_front(filter);
        } else {
            self.filters.push_back(filter);
        }
        true
    }

    /// `PushFilter`: append a filter and give it the next stream index, in
    /// push order. A locked list, or one with [MAX_FILTERS] filters, refuses
    /// the filter and uses no index; C++ prints a warning instead.
    pub fn push_filter(&mut self, filter: Filter) -> bool {
        self.push(filter, false)
    }

    /// `PushFilterFront`: as [Sensor::push_filter] at the front. The index
    /// still follows push order, so earlier filters keep theirs.
    pub fn push_filter_front(&mut self, filter: Filter) -> bool {
        self.push(filter, true)
    }

    /// Place a filter without a stream index, as the constructors of the
    /// C++ sensor classes fill `m_filters` directly. ChSensorManager numbers
    /// it when the sensor is added.
    pub(crate) fn place_filter(&mut self, filter: Filter, front: bool) {
        if front {
            self.filters.push_front(filter);
        } else {
            self.filters.push_back(filter);
        }
    }

    /// `LockFilterList`: later pushes are refused. ChSensorManager locks the
    /// list of each sensor that it holds.
    pub fn lock_filter_list(&mut self) {
        self.locked = true;
    }

    /// Whether [Sensor::lock_filter_list] was called.
    pub fn filter_list_locked(&self) -> bool {
        self.locked
    }

    /// `GetRngSensorOrdinal`: the position of the sensor in its manager, or
    /// [UNASSIGNED_RNG_ID] before ChSensorManager::AddSensor.
    pub fn rng_sensor_ordinal(&self) -> u32 {
        self.rng_ordinal
    }

    /// `GetRngManagerId`: the slot of the manager, or [UNASSIGNED_RNG_ID].
    pub fn rng_manager_id(&self) -> u32 {
        self.rng_manager
    }

    /// The identity that ChSensorManager::AddSensor gives, followed by
    /// `AssignPendingRngStreamIndices`: the filters without an index get the
    /// next ones in list order.
    pub(crate) fn register(&mut self, manager: u32, ordinal: u32) {
        self.rng_manager = manager;
        self.rng_ordinal = ordinal;
        for filter in &mut self.filters {
            if filter.rng_stream_index == UNASSIGNED_RNG_ID {
                filter.rng_stream_index = self.next_rng;
                self.next_rng += 1;
            }
        }
    }

    /// The last access filter of one buffer kind, as GetMostRecentBuffer
    /// searches the list from the back. The error is the C++ message.
    pub fn access_filter(&self, kind: BufferKind) -> Result<&Filter, String> {
        self.filters
            .iter()
            .rev()
            .find(|f| f.kind == FilterKind::Access(kind) && kind.has_access_filter())
            .ok_or_else(|| {
                format!(
                    "Cannot return device buffer: Filter List does not contain an entry of type {}",
                    kind.access_name().unwrap_or("ChFilterHalf4Access")
                )
            })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stream_indices_follow_push_order() {
        let mut s = Sensor::new(0, 10., Frame::IDENTITY, 0.25).unwrap();
        assert_eq!(s.num_launches(), 2);
        s.place_filter(Filter::new(FilterKind::GpsUpdate), true);
        assert!(s.push_filter(Filter::new(FilterKind::Access(BufferKind::Gps))));
        assert!(s.push_filter_front(Filter::new(FilterKind::Grayscale)));
        s.register(3, 7);
        let indices: Vec<_> = s.filter_list().map(Filter::rng_stream_index).collect();
        assert_eq!(indices, [1, 2, 0]);
        s.lock_filter_list();
        assert!(!s.push_filter(Filter::new(FilterKind::Save)));
        assert_eq!(s.num_filters(), 3);
        assert_eq!((s.rng_manager_id(), s.rng_sensor_ordinal()), (3, 7));
        assert!(s.access_filter(BufferKind::Gps).is_ok());
        assert!(s
            .access_filter(BufferKind::Accel)
            .unwrap_err()
            .ends_with("ChFilterAccelAccess"));
    }
}
