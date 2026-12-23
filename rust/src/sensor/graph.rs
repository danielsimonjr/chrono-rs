//! The initialization of a filter graph: each filter of a [Sensor] takes
//! the buffer kind of the filter before it and gives the kind for the next
//! one, as the `Initialize` functions of chrono_sensor/filters do, with the
//! errors of ChFilter (`InvalidFilterGraphNullBuffer`,
//! `InvalidFilterGraphBufferTypeMismatch`,
//! `InvalidFilterGraphSensorTypeMismatch`) and of the update filters. The
//! rules are those of the CUDA build. A rendered sensor starts with the
//! buffer of its render filter (ChFilterOptixRender), a dynamic sensor with
//! none.

use super::base::{BufferKind, FilterKind, Sensor};
use std::fmt;

/// The sensor classes of chrono_sensor/sensors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SensorClass {
    /// ChGPSSensor.
    Gps,
    /// ChAccelerometerSensor.
    Accelerometer,
    /// ChGyroscopeSensor.
    Gyroscope,
    /// ChMagnetometerSensor.
    Magnetometer,
    /// ChTachometerSensor.
    Tachometer,
    /// ChCameraSensor.
    Camera,
    /// ChPhysCameraSensor.
    PhysCamera,
    /// ChDepthCamera.
    Depth,
    /// ChNormalCamera.
    Normal,
    /// ChSegmentationCamera.
    Segmentation,
    /// ChLidarSensor.
    Lidar,
    /// ChRadarSensor.
    Radar,
}

impl SensorClass {
    /// Every class, in declaration order.
    pub const ALL: [SensorClass; 12] = [
        SensorClass::Gps,
        SensorClass::Accelerometer,
        SensorClass::Gyroscope,
        SensorClass::Magnetometer,
        SensorClass::Tachometer,
        SensorClass::Camera,
        SensorClass::PhysCamera,
        SensorClass::Depth,
        SensorClass::Normal,
        SensorClass::Segmentation,
        SensorClass::Lidar,
        SensorClass::Radar,
    ];

    /// Whether the class is a ChOptixSensor, rendered by an engine.
    pub fn rendered(self) -> bool {
        !matches!(
            self,
            SensorClass::Gps
                | SensorClass::Accelerometer
                | SensorClass::Gyroscope
                | SensorClass::Magnetometer
                | SensorClass::Tachometer
        )
    }

    /// The buffer that the render filter gives: half floats for the cameras
    /// (color and distance for the physical camera), depth, normals, labels,
    /// lidar distance and intensity, radar returns. None for a dynamic
    /// sensor, whose update filter makes the first buffer.
    pub fn render_buffer(self) -> Option<BufferKind> {
        Some(match self {
            SensorClass::Camera => BufferKind::Half4,
            SensorClass::PhysCamera => BufferKind::RgbdHalf4,
            SensorClass::Depth => BufferKind::Depth,
            SensorClass::Normal => BufferKind::Normal,
            SensorClass::Segmentation => BufferKind::Semantic,
            SensorClass::Lidar => BufferKind::Di,
            SensorClass::Radar => BufferKind::Radar,
            _ => return None,
        })
    }
}

/// An error of a filter graph, with the names of the sensor and the filter.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GraphError {
    /// `InvalidFilterGraphNullBuffer`: no buffer reaches the filter.
    NullBuffer { sensor: String, filter: String },
    /// `InvalidFilterGraphBufferTypeMismatch`.
    BufferTypeMismatch { sensor: String, filter: String },
    /// `InvalidFilterGraphSensorTypeMismatch`.
    SensorTypeMismatch { sensor: String, filter: String },
    /// An update filter after another filter.
    UpdateNotFirst(FilterKind),
    /// An update filter on a sensor of another class.
    UpdateWrongSensor(FilterKind),
}

impl fmt::Display for GraphError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let graph = |f: &mut fmt::Formatter<'_>, s: &str, n: &str, what: &str| {
            write!(
                f,
                "Invalid filter graph on sensor [{s}]. Filter [{n}] {what}"
            )
        };
        let updater = |k: &FilterKind| match k {
            FilterKind::GpsUpdate => (
                "GPS update filter must be first in filter graph",
                "GPS Update filter can only be used on a GPS sensor\n",
            ),
            FilterKind::AccelerometerUpdate => (
                "Accelerometer update filter must be applied first in filter graph",
                "Accelerometer Update filter can only be used on an accelerometer\n",
            ),
            FilterKind::GyroscopeUpdate => (
                "Gyroscope update filter must be applied first in filter graph",
                "Gyroscope update filter can only be used on a gyroscope\n",
            ),
            FilterKind::MagnetometerUpdate => (
                "Magnetometer update filter must be applied first in filter graph",
                "Magnetometer update filter can only be used on a magnetometer\n",
            ),
            _ => (
                "Tachometer update filter must be applied first in filter graph",
                "Tachometer update filter can only be used on a tachometer",
            ),
        };
        match self {
            GraphError::NullBuffer { sensor, filter } => {
                graph(f, sensor, filter, "cannot be supplied a null input buffer.")
            }
            GraphError::BufferTypeMismatch { sensor, filter } => {
                graph(f, sensor, filter, "has incompatible input buffer type.")
            }
            GraphError::SensorTypeMismatch { sensor, filter } => graph(
                f,
                sensor,
                filter,
                "was applied to incompatible sensor type.",
            ),
            GraphError::UpdateNotFirst(k) => write!(f, "{}", updater(k).0),
            GraphError::UpdateWrongSensor(k) => write!(f, "{}", updater(k).1),
        }
    }
}

impl std::error::Error for GraphError {}

/// Which sensors a filter accepts.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Accepts {
    Any,
    Rendered,
    Only(&'static [SensorClass]),
}

/// The rule of one filter class: the sensors that it accepts, whether it
/// checks the sensor before the buffer, and the buffer that it gives for
/// each buffer that it takes (`None` keeps the kind).
struct Rule {
    accepts: Accepts,
    sensor_first: bool,
    maps: &'static [(BufferKind, Option<BufferKind>)],
}

use BufferKind as B;
use SensorClass as S;

const SAME_IMAGE: &[(BufferKind, Option<BufferKind>)] = &[(B::Rgba8, None), (B::R8, None)];

fn rule(kind: FilterKind) -> Rule {
    let r = |accepts, sensor_first, maps| Rule {
        accepts,
        sensor_first,
        maps,
    };
    match kind {
        FilterKind::Access(_) => r(Accepts::Any, false, &[]),
        FilterKind::Grayscale => r(Accepts::Rendered, false, &[(B::Rgba8, Some(B::R8))]),
        FilterKind::CameraExposureCorrect
        | FilterKind::CameraNoiseConstNormal
        | FilterKind::CameraNoisePixDep => r(Accepts::Any, false, SAME_IMAGE),
        FilterKind::ImageHalf4ToRgba8 => r(Accepts::Rendered, true, &[(B::Half4, Some(B::Rgba8))]),
        FilterKind::RgbdHalf4ToImageHalf4 => {
            r(Accepts::Rendered, true, &[(B::RgbdHalf4, Some(B::Half4))])
        }
        FilterKind::RgbdHalf4ToR8 => r(Accepts::Rendered, true, &[(B::RgbdHalf4, Some(B::R8))]),
        FilterKind::ImageHalf4ToRgba16 => {
            r(Accepts::Rendered, true, &[(B::Half4, Some(B::Rgba16))])
        }
        FilterKind::DepthToRgba8 => r(Accepts::Rendered, true, &[(B::Depth, Some(B::Rgba8))]),
        FilterKind::NormalToRgba8 => r(Accepts::Rendered, true, &[(B::Normal, Some(B::Rgba8))]),
        FilterKind::ImageResize => r(Accepts::Only(&[S::Camera]), true, SAME_IMAGE),
        FilterKind::ImgAlias => r(
            Accepts::Only(&[S::Camera, S::PhysCamera]),
            true,
            &[
                (B::Rgba8, None),
                (B::Rgba16, None),
                (B::R8, None),
                (B::Float4, None),
            ],
        ),
        FilterKind::LidarIntensityClip => r(Accepts::Only(&[S::Lidar]), false, &[(B::Di, None)]),
        FilterKind::LidarNoiseXyzi => r(Accepts::Only(&[S::Lidar]), false, &[(B::Xyzi, None)]),
        FilterKind::LidarReduce => r(Accepts::Only(&[S::Lidar]), false, &[(B::Di, None)]),
        FilterKind::PcFromDepth => r(Accepts::Only(&[S::Lidar]), false, &[(B::Di, Some(B::Xyzi))]),
        FilterKind::PhysCameraAggregator
        | FilterKind::PhysCameraNoise
        | FilterKind::PhysCameraVignetting => r(Accepts::Any, false, &[(B::Half4, None)]),
        FilterKind::PhysCameraExpsrToDv => r(Accepts::Any, false, &[(B::Half4, Some(B::Half4))]),
        FilterKind::PhysCameraDefocusBlur => {
            r(Accepts::Any, false, &[(B::RgbdHalf4, Some(B::Half4))])
        }
        FilterKind::RadarProcess | FilterKind::RadarXyzReturn => r(
            Accepts::Only(&[S::Radar]),
            false,
            &[(B::Radar, Some(B::RadarXyz))],
        ),
        FilterKind::RadarSavePc => r(Accepts::Only(&[S::Radar]), false, &[(B::RadarXyz, None)]),
        FilterKind::RadarVisualizeCluster | FilterKind::RadarXyzVisualize => {
            r(Accepts::Only(&[S::Radar]), true, &[(B::RadarXyz, None)])
        }
        FilterKind::Save => r(
            Accepts::Any,
            false,
            &[
                (B::R8, None),
                (B::Rgba8, None),
                (B::Rgba16, None),
                (B::Semantic, None),
                (B::Depth, None),
            ],
        ),
        FilterKind::SavePtCloud => r(Accepts::Only(&[S::Lidar]), false, &[(B::Xyzi, None)]),
        FilterKind::Visualize => r(
            Accepts::Rendered,
            true,
            &[
                (B::R8, None),
                (B::Rgba8, None),
                (B::Rgba16, None),
                (B::RgbdHalf4, None),
                (B::Semantic, None),
                (B::Depth, None),
                (B::Normal, None),
                (B::Di, None),
                (B::Radar, None),
            ],
        ),
        FilterKind::VisualizePointCloud => r(Accepts::Only(&[S::Lidar]), true, &[(B::Xyzi, None)]),
        // The update filters are handled before the table.
        FilterKind::GpsUpdate
        | FilterKind::AccelerometerUpdate
        | FilterKind::GyroscopeUpdate
        | FilterKind::MagnetometerUpdate
        | FilterKind::TachometerUpdate => r(Accepts::Any, false, &[]),
    }
}

/// The class that an update filter belongs to.
fn update_class(kind: FilterKind) -> Option<(SensorClass, BufferKind)> {
    Some(match kind {
        FilterKind::GpsUpdate => (S::Gps, B::Gps),
        FilterKind::AccelerometerUpdate => (S::Accelerometer, B::Accel),
        FilterKind::GyroscopeUpdate => (S::Gyroscope, B::Gyro),
        FilterKind::MagnetometerUpdate => (S::Magnetometer, B::Magnet),
        FilterKind::TachometerUpdate => (S::Tachometer, B::Tachometer),
        _ => return None,
    })
}

/// `Initialize` of one filter with the buffer that reaches it: the buffer
/// that it passes on, or its error.
pub fn initialize_filter(
    kind: FilterKind,
    name: &str,
    sensor_name: &str,
    class: SensorClass,
    input: Option<BufferKind>,
) -> Result<BufferKind, GraphError> {
    if let Some((owner, output)) = update_class(kind) {
        if input.is_some() {
            return Err(GraphError::UpdateNotFirst(kind));
        }
        if owner != class {
            return Err(GraphError::UpdateWrongSensor(kind));
        }
        return Ok(output);
    }
    let names = || (sensor_name.to_owned(), name.to_owned());
    let Some(input) = input else {
        let (sensor, filter) = names();
        return Err(GraphError::NullBuffer { sensor, filter });
    };
    let rule = rule(kind);
    let sensor_ok = match rule.accepts {
        Accepts::Any => true,
        Accepts::Rendered => class.rendered(),
        Accepts::Only(list) => list.contains(&class),
    };
    let output = match kind {
        FilterKind::Access(k) => (input == k && k.has_access_filter()).then_some(input),
        _ => rule
            .maps
            .iter()
            .find(|(from, _)| *from == input)
            .map(|(_, to)| to.unwrap_or(input)),
    };
    let sensor_error = || {
        let (sensor, filter) = names();
        GraphError::SensorTypeMismatch { sensor, filter }
    };
    let buffer_error = || {
        let (sensor, filter) = names();
        GraphError::BufferTypeMismatch { sensor, filter }
    };
    match (sensor_ok, output) {
        (false, _) if rule.sensor_first => Err(sensor_error()),
        (_, None) => Err(buffer_error()),
        (false, Some(_)) => Err(sensor_error()),
        (true, Some(output)) => Ok(output),
    }
}

/// Initialize the filters of a sensor in list order, as the engine or the
/// dynamics manager does when the sensor is added. Returns the buffer kind
/// after each filter, or the first error.
pub fn initialize(sensor: &Sensor, class: SensorClass) -> Result<Vec<BufferKind>, GraphError> {
    let mut buffer = class.render_buffer();
    let mut kinds = Vec::with_capacity(sensor.num_filters());
    for filter in sensor.filter_list() {
        let next = initialize_filter(filter.kind(), filter.name(), sensor.name(), class, buffer)?;
        kinds.push(next);
        buffer = Some(next);
    }
    Ok(kinds)
}
