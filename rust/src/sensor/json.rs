//! The ChSensorUtilsJSON readers of the dynamic sensors: ReadSensorJSON,
//! ReadGPSSensorJSON, ReadAccelerometerSensorJSON, ReadGyroscopeSensorJSON,
//! ReadMagnetometerSensorJSON, CreateNoiseJSON, the optical readers
//! ReadCameraSensorJSON, ReadLidarSensorJSON and ReadRadarSensorJSON, and
//! ReadFilterListJSON with CreateFilterJSON. Numbers that Chrono reads with
//! `GetFloat` or into a `ChVector3f` are rounded to single precision, as
//! there.

use super::dynamic::{DynamicSensor, Kind};
use super::noise_model::NoiseModel;
use crate::json::Value;
use crate::lidar::{Beam, BeamShape, Lidar, ReturnMode};
use crate::math::{Frame, Vec3};
use crate::radar::Radar;
use std::f64::consts::TAU;

/// Why a sensor file was rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum JsonError {
    /// Not a JSON document.
    Syntax,
    /// `Type` is not `Sensor`, or a member is missing or has the wrong type.
    Invalid(&'static str),
    /// A template, noise type or filter that Chrono does not read without a
    /// ray tracing back-end, or a template that a typed reader rejects.
    Unsupported(String),
}

fn number(value: &Value, key: &'static str) -> Result<f64, JsonError> {
    value
        .get(key)
        .and_then(Value::as_f64)
        .ok_or(JsonError::Invalid(key))
}

// `GetFloat`.
fn float(value: &Value, key: &'static str) -> Result<f32, JsonError> {
    Ok(number(value, key)? as f32)
}

// `ReadVectorJSON`, optionally through a ChVector3f.
fn vector(value: &Value, key: &'static str, single: bool) -> Result<Vec3, JsonError> {
    let v = value
        .get(key)
        .and_then(Value::as_array)
        .ok_or(JsonError::Invalid(key))?;
    let c: Vec<f64> = v
        .iter()
        .map(Value::as_f64)
        .collect::<Option<_>>()
        .ok_or(JsonError::Invalid(key))?;
    let [x, y, z] = c[..] else {
        return Err(JsonError::Invalid(key));
    };
    let round = |a: f64| if single { f64::from(a as f32) } else { a };
    Ok(Vec3::new(round(x), round(y), round(z)))
}

/// CreateNoiseJSON: `ChNoiseNone`, `ChNoiseNormal` or `ChNoiseNormalDrift`.
/// The random walk has no JSON form in Chrono.
pub fn noise_from_json(value: &Value, seed: u32) -> Result<NoiseModel, JsonError> {
    let kind = value
        .get("Noise Type")
        .and_then(Value::as_str)
        .ok_or(JsonError::Invalid("Noise Type"))?;
    let invalid = JsonError::Invalid("Noise Model");
    match kind {
        "ChNoiseNone" => Ok(NoiseModel::none()),
        "ChNoiseNormal" => NoiseModel::normal(
            seed,
            vector(value, "Mean", true)?,
            vector(value, "Standard Deviation", true)?,
        )
        .ok_or(invalid),
        "ChNoiseNormalDrift" => NoiseModel::normal_drift(
            seed,
            f64::from(float(value, "Update Rate")?),
            vector(value, "Mean", true)?,
            vector(value, "Standard Deviation", true)?,
            f64::from(float(value, "Bias Drift")?),
            f64::from(float(value, "Tau Drift")?),
        )
        .ok_or(invalid),
        other => Err(JsonError::Unsupported(other.to_string())),
    }
}

/// Longest sensor file that the readers parse, in bytes. The parsed tree
/// takes about twenty times the text, so this bounds one call near 20 MiB.
pub const MAX_TEXT: usize = 1 << 20;

/// ReadSensorJSON for the GPS, accelerometer, gyroscope and magnetometer
/// templates, or the typed reader of `template` when given. The sensor
/// is built at simulation time `time` on body `parent` with the offset pose
/// and the noise seed. Text longer than [MAX_TEXT] is rejected. `Lag` and
/// `Collection Window` are optional. Like
/// Chrono, the key `Collection Time` of the files in `data/sensor/json`
/// is not read.
pub fn read_sensor_json(
    text: &str,
    template: Option<&str>,
    parent: usize,
    offset: Frame,
    seed: u32,
    time: f64,
) -> Result<DynamicSensor, JsonError> {
    if text.len() > MAX_TEXT {
        return Err(JsonError::Invalid("text"));
    }
    let d = Value::parse(text).ok_or(JsonError::Syntax)?;
    if d.get("Type").and_then(Value::as_str) != Some("Sensor") {
        return Err(JsonError::Invalid("Type"));
    }
    let name = d
        .get("Template")
        .and_then(Value::as_str)
        .ok_or(JsonError::Invalid("Template"))?;
    if template.is_some_and(|t| t != name) {
        return Err(JsonError::Unsupported(name.to_string()));
    }
    let p = d
        .get("Properties")
        .ok_or(JsonError::Invalid("Properties"))?;
    let rate = float(p, "Update Rate")?;
    let kind = match name {
        "GPS" => Kind::Gps {
            reference: vector(p, "GPS Reference", false)?,
        },
        "Accelerometer" => Kind::Accelerometer,
        "Gyroscope" => Kind::Gyroscope,
        "Magnetometer" => Kind::Magnetometer {
            reference: vector(p, "GPS Reference", false)?,
        },
        other => return Err(JsonError::Unsupported(other.to_string())),
    };
    let noise = noise_from_json(
        p.get("Noise Model")
            .ok_or(JsonError::Invalid("Noise Model"))?,
        seed,
    )?;
    let mut sensor = DynamicSensor::new(kind, parent, rate, offset, Some(noise), time)
        .ok_or(JsonError::Invalid("Update Rate"))?;
    if p.get("Lag").is_some() && !sensor.set_lag(float(p, "Lag")?) {
        return Err(JsonError::Invalid("Lag"));
    }
    if p.get("Collection Window").is_some()
        && !sensor.set_collection_window(float(p, "Collection Window")?)
    {
        return Err(JsonError::Invalid("Collection Window"));
    }
    Ok(sensor)
}

/// The access filters that ReadFilterListJSON may push on a dynamic sensor
/// of this kind: the sensor already carries its access filter, so a valid
/// list changes nothing. Chrono compiles these four filters only with a
/// ray tracing back-end and throws without one; here they are always read.
/// Returns the number of filters.
pub fn check_filter_list_json(text: &str, kind: Kind) -> Result<usize, JsonError> {
    let access = match kind {
        Kind::Gps { .. } => FilterKind::GpsAccess,
        Kind::Accelerometer => FilterKind::AccelAccess,
        Kind::Gyroscope => FilterKind::GyroAccess,
        Kind::Magnetometer { .. } => FilterKind::MagnetAccess,
        Kind::Tachometer { .. } => {
            return Err(JsonError::Unsupported("ChFilterTachometerAccess".into()))
        }
    };
    let filters = read_filter_list_json(text)?;
    if let Some(other) = filters.iter().find(|f| f.kind != access) {
        return Err(JsonError::Unsupported(other.kind.name().to_string()));
    }
    Ok(filters.len())
}

/// `CameraLensModelType` that ReadCameraSensorJSON selects.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LensModel {
    /// `PINHOLE`.
    Pinhole,
    /// `FOV_LENS`, the wide-angle spherical lens.
    FovLens,
}

/// The arguments of the ChCameraSensor constructor that ReadCameraSensorJSON
/// passes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraSettings {
    /// Image width in pixels.
    pub width: u32,
    /// Image height in pixels.
    pub height: u32,
    /// Horizontal field of view in radians.
    pub h_fov: f32,
    /// Rays per pixel along each axis.
    pub supersample: u32,
    pub lens: LensModel,
}

/// The template of an optical sensor file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OpticalKind {
    /// ChCameraSensor.
    Camera(CameraSettings),
    /// ChLidarSensor: the ray grid with its clipping distances and the beam.
    Lidar(Lidar, Beam),
    /// ChRadarSensor.
    Radar(Radar),
}

/// A ChCameraSensor, ChLidarSensor or ChRadarSensor of a sensor file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OpticalSensor {
    /// Hz.
    pub update_rate: f32,
    /// The argument of `SetLag` in seconds, or `None` for the default of the
    /// constructor. The sensor of Chrono holds `max(0, lag)`
    /// (ChSensor.cpp:44-46), and `1 / update rate` without one
    /// (ChCameraSensor.cpp:68, ChLidarSensor.cpp:87, ChRadarSensor.cpp:51).
    pub lag: Option<f32>,
    /// The argument of `SetCollectionWindow` in seconds, or `None` for the
    /// default of the constructor. The sensor of Chrono holds it clamped to
    /// `[0, 1 / update rate]` (ChSensor.cpp:48-50), and 0 without one.
    pub collection_window: Option<f32>,
    pub kind: OpticalKind,
}

/// Pixels of the image of a camera file times the square of its supersample
/// factor: 4096 x 4096. A larger image is rejected before any allocation.
pub const MAX_CAMERA_RAYS: u64 = 1 << 24;

/// Filters of one filter list.
pub const MAX_FILTERS: usize = 256;

/// Largest width or height of a display or resize filter, in pixels.
pub const MAX_FILTER_SIZE: i64 = 1 << 14;

// `GetUint`, `GetInt`: an integer in the range.
fn integer(value: &Value, key: &'static str, low: i64, high: i64) -> Result<i64, JsonError> {
    value
        .get(key)
        .and_then(Value::as_i64)
        .filter(|v| (low..=high).contains(v))
        .ok_or(JsonError::Invalid(key))
}

// A `GetFloat` that must be finite.
fn finite(value: &Value, key: &'static str) -> Result<f32, JsonError> {
    Some(float(value, key)?)
        .filter(|v| v.is_finite())
        .ok_or(JsonError::Invalid(key))
}

// A member that is optional: `HasMember` then `GetFloat`.
fn optional(value: &Value, key: &'static str) -> Result<Option<f32>, JsonError> {
    value.get(key).map(|_| finite(value, key)).transpose()
}

// `GetStringMemberWithDefault`.
fn text_or_empty(value: &Value, key: &'static str) -> Result<String, JsonError> {
    match value.get(key) {
        None => Ok(String::new()),
        Some(v) => v
            .as_str()
            .map(str::to_string)
            .ok_or(JsonError::Invalid(key)),
    }
}

/// The names of `LidarReturnMode` in the readers. The sensor reader of
/// Chrono knows no `DUAL_RETURN` (ChSensorUtilsJSON.cpp:205-213) although
/// the enumeration and the filter reader do; with `compiled` it falls back
/// to the default like any other unknown name.
fn return_mode(name: &str, fallback: ReturnMode, compiled: bool) -> ReturnMode {
    match name {
        "STRONGEST_RETURN" => ReturnMode::Strongest,
        "MEAN_RETURN" => ReturnMode::Mean,
        "FIRST_RETURN" => ReturnMode::First,
        "LAST_RETURN" => ReturnMode::Last,
        "DUAL_RETURN" if !compiled => ReturnMode::Dual,
        _ => fallback,
    }
}

/// ReadCameraSensorJSON, ReadLidarSensorJSON or ReadRadarSensorJSON after
/// the dispatch of ReadSensorJSON, or the typed reader of `template` when
/// given, which rejects another template. Text longer than [MAX_TEXT] is
/// rejected.
///
/// Required members have the types of the C++ getters; the asserts of the
/// C++ on `Type` and `Template` are kept as checks. A camera of more than
/// [MAX_CAMERA_RAYS] rays and a lidar or radar that [Lidar::new] or
/// [Radar::new] rejects are invalid. A horizontal field of view of a lidar
/// or radar that rounds in f32 to above one turn, as the 6.28318530718 of
/// the files in `data/sensor/json`, is one turn. Like Chrono, the lidar
/// reader does not read `Collection Time`, `Divergence Angle` or a beam
/// shape, and the radar reader does not read `Lag`, whatever its type.
///
/// A lidar with a sample radius above 1 gets a ChFilterLidarReduce of its
/// return mode and radius from its constructor (ChLidarSensor.cpp:73-78),
/// ahead of the filters of the file; [read_filter_list_json] returns only
/// the filters of the file.
///
/// Two branches of the C++ contradict its documented keys and are kept
/// only with `compiled_quirks`: the camera reader tests `Lens Type` but
/// reads `Lens Model` (ChSensorUtilsJSON.cpp:141-142), so without
/// `compiled_quirks` `Lens Model` is read whenever present; and the lidar
/// reader maps `DUAL_RETURN` to the strongest return, which it reads
/// without `compiled_quirks`. A present `Lens Type` without `Lens Model` is
/// invalid in both, as the C++ reads a missing member.
pub fn read_optical_sensor_json(
    text: &str,
    template: Option<&str>,
    compiled_quirks: bool,
) -> Result<OpticalSensor, JsonError> {
    if text.len() > MAX_TEXT {
        return Err(JsonError::Invalid("text"));
    }
    let d = Value::parse(text).ok_or(JsonError::Syntax)?;
    if d.get("Type").and_then(Value::as_str) != Some("Sensor") {
        return Err(JsonError::Invalid("Type"));
    }
    let name = d
        .get("Template")
        .and_then(Value::as_str)
        .ok_or(JsonError::Invalid("Template"))?;
    if template.is_some_and(|t| t != name) {
        return Err(JsonError::Unsupported(name.to_string()));
    }
    let p = d
        .get("Properties")
        .ok_or(JsonError::Invalid("Properties"))?;
    let update_rate = finite(p, "Update Rate")?;
    if update_rate <= 0. {
        return Err(JsonError::Invalid("Update Rate"));
    }
    let size = |key| integer(p, key, 1, i64::from(u32::MAX));
    let (width, height) = (size("Width")?, size("Height")?);
    let h_fov = finite(p, "Horizontal Field of View")?;
    // One turn rounded to f32 lies above TAU.
    let turn = |fov: f32| {
        let f = f64::from(fov);
        if f > TAU && fov <= TAU as f32 {
            TAU
        } else {
            f
        }
    };
    // The radar reader does not read `Lag` (ChSensorUtilsJSON.cpp:245-289).
    let lag = if name == "Radar" {
        None
    } else {
        optional(p, "Lag")?
    };
    let collection_window;
    let kind = match name {
        "Camera" => {
            let supersample = match p.get("Supersample Factor") {
                None => 1,
                Some(_) => integer(p, "Supersample Factor", 1, 1 << 12)?,
            };
            let read_lens = if compiled_quirks {
                p.get("Lens Type").is_some()
            } else {
                p.get("Lens Model").is_some()
            };
            let lens = if p.get("Lens Type").is_some() || read_lens {
                let model = p
                    .get("Lens Model")
                    .and_then(Value::as_str)
                    .ok_or(JsonError::Invalid("Lens Model"))?;
                if read_lens && model == "FOV_LENS" {
                    LensModel::FovLens
                } else {
                    LensModel::Pinhole
                }
            } else {
                LensModel::Pinhole
            };
            // Width and height are below 2^32 and the factor below 2^13, so
            // the count is formed in u128 without overflow.
            let rays = (width as u128) * (height as u128) * (supersample as u128).pow(2);
            if rays > u128::from(MAX_CAMERA_RAYS) {
                return Err(JsonError::Invalid("Width"));
            }
            collection_window = optional(p, "Exposure Time")?;
            OpticalKind::Camera(CameraSettings {
                width: width as u32,
                height: height as u32,
                h_fov,
                supersample: supersample as u32,
                lens,
            })
        }
        "Lidar" => {
            let max_v = f64::from(finite(p, "Max Vertical Angle")?);
            let min_v = f64::from(finite(p, "Min Vertical Angle")?);
            let far = f64::from(finite(p, "Max Distance")?);
            // The defaults of ReadLidarSensorJSON: divergences of 0.003f rad.
            let mut beam = Beam {
                mode: ReturnMode::Strongest,
                shape: BeamShape::Rectangular,
                horizontal: f64::from(0.003f32),
                vertical: f64::from(0.003f32),
                ..Beam::default()
            };
            if p.get("Sample Radius").is_some() {
                beam.sample_radius = integer(p, "Sample Radius", 1, 1 << 10)? as usize;
            }
            if let Some(v) = optional(p, "Vertical Divergence Angle")? {
                beam.vertical = f64::from(v);
            }
            if let Some(h) = optional(p, "Horizontal Divergence Angle")? {
                beam.horizontal = f64::from(h);
            }
            if p.get("Return Mode").is_some() {
                let mode = text_or_empty(p, "Return Mode")?;
                beam.mode = return_mode(&mode, ReturnMode::Strongest, compiled_quirks);
            }
            let near = f64::from(optional(p, "Near Clip")?.unwrap_or(0.));
            let lidar = Lidar::new(
                width as usize,
                height as usize,
                turn(h_fov),
                min_v,
                max_v,
                near,
                far,
            )
            .ok_or(JsonError::Invalid("Properties"))?;
            let side = 2 * beam.sample_radius - 1;
            let rays = (width * height) as u64 * (side * side) as u64;
            if rays > crate::lidar::MAX_RAYS as u64 {
                return Err(JsonError::Invalid("Sample Radius"));
            }
            collection_window = optional(p, "Collection Window")?;
            OpticalKind::Lidar(lidar, beam)
        }
        "Radar" => {
            let v_fov = f64::from(finite(p, "Vertical Field of View")?);
            let far = f64::from(finite(p, "Max Distance")?);
            let near = f64::from(optional(p, "Near Clip")?.unwrap_or(0.));
            let radar = Radar::new(
                width as usize,
                height as usize,
                turn(h_fov),
                v_fov,
                near,
                far,
            )
            .ok_or(JsonError::Invalid("Properties"))?;
            collection_window = optional(p, "Collection Window")?;
            OpticalKind::Radar(radar)
        }
        other => return Err(JsonError::Unsupported(other.to_string())),
    };
    Ok(OpticalSensor {
        update_rate,
        lag,
        collection_window,
        kind,
    })
}

/// A filter of CreateFilterJSON with the arguments of its constructor.
#[derive(Clone, Debug, PartialEq)]
pub enum FilterKind {
    CameraNoiseConstNormal {
        mean: f32,
        stdev: f32,
    },
    CameraNoisePixDep {
        slope: f32,
        intercept: f32,
    },
    /// Standard deviations of the range (m), the vertical and horizontal
    /// angles (rad) and the intensity.
    LidarNoiseXyzi {
        range: f32,
        vertical: f32,
        horizontal: f32,
        intensity: f32,
    },
    Visualize {
        width: i32,
        height: i32,
    },
    Save {
        path: String,
    },
    SavePtCloud {
        path: String,
    },
    Grayscale,
    R8Access,
    Rgba8Access,
    XyziAccess,
    DiAccess,
    AccelAccess,
    GyroAccess,
    MagnetAccess,
    GpsAccess,
    PcFromDepth,
    LidarIntensityClip {
        threshold: f32,
        default_distance: f32,
    },
    /// The return mode of ChFilterLidarReduce, `MEAN_RETURN` without one.
    LidarReduce {
        mode: ReturnMode,
        radius: i32,
    },
    RadarXyzReturn,
    RadarProcess,
    RadarSavePc {
        path: String,
    },
    RadarAccess,
    RadarXyzAccess,
    VisualizePointCloud {
        width: i32,
        height: i32,
        zoom: f32,
    },
    ImageResize {
        width: i32,
        height: i32,
    },
}

impl FilterKind {
    /// The `Filter` value of the JSON.
    pub fn name(&self) -> &'static str {
        match self {
            Self::CameraNoiseConstNormal { .. } => "ChFilterCameraNoiseConstNormal",
            Self::CameraNoisePixDep { .. } => "ChFilterCameraNoisePixDep",
            Self::LidarNoiseXyzi { .. } => "ChFilterLidarNoiseXYZI",
            Self::Visualize { .. } => "ChFilterVisualize",
            Self::Save { .. } => "ChFilterSave",
            Self::SavePtCloud { .. } => "ChFilterSavePtCloud",
            Self::Grayscale => "ChFilterGrayscale",
            Self::R8Access => "ChFilterR8Access",
            Self::Rgba8Access => "ChFilterRGBA8Access",
            Self::XyziAccess => "ChFilterXYZIAccess",
            Self::DiAccess => "ChFilterDIAccess",
            Self::AccelAccess => "ChFilterAccelAccess",
            Self::GyroAccess => "ChFilterGyroAccess",
            Self::MagnetAccess => "ChFilterMagnetAccess",
            Self::GpsAccess => "ChFilterGPSAccess",
            Self::PcFromDepth => "ChFilterPCfromDepth",
            Self::LidarIntensityClip { .. } => "ChFilterLidarIntensityClip",
            Self::LidarReduce { .. } => "ChFilterLidarReduce",
            Self::RadarXyzReturn => "ChFilterRadarXYZReturn",
            Self::RadarProcess => "ChFilterRadarProcess",
            Self::RadarSavePc { .. } => "ChFilterRadarSavePC",
            Self::RadarAccess => "ChFilterRadarAccess",
            Self::RadarXyzAccess => "ChFilterRadarXYZAccess",
            Self::VisualizePointCloud { .. } => "ChFilterVisualizePointCloud",
            Self::ImageResize { .. } => "ChFilterImageResize",
        }
    }
}

/// One filter of a filter list.
#[derive(Clone, Debug, PartialEq)]
pub struct FilterJson {
    pub kind: FilterKind,
    /// `Name`, empty without one. The save filters read no name.
    pub name: String,
}

/// The filters of CreateFilterJSON in the order of [FilterJson::index].
pub const FILTER_NAMES: [&str; 25] = [
    "ChFilterCameraNoiseConstNormal",
    "ChFilterCameraNoisePixDep",
    "ChFilterLidarNoiseXYZI",
    "ChFilterVisualize",
    "ChFilterSave",
    "ChFilterSavePtCloud",
    "ChFilterGrayscale",
    "ChFilterR8Access",
    "ChFilterRGBA8Access",
    "ChFilterXYZIAccess",
    "ChFilterDIAccess",
    "ChFilterAccelAccess",
    "ChFilterGyroAccess",
    "ChFilterMagnetAccess",
    "ChFilterGPSAccess",
    "ChFilterPCfromDepth",
    "ChFilterLidarIntensityClip",
    "ChFilterLidarReduce",
    "ChFilterRadarXYZReturn",
    "ChFilterRadarProcess",
    "ChFilterRadarSavePC",
    "ChFilterRadarAccess",
    "ChFilterRadarXYZAccess",
    "ChFilterVisualizePointCloud",
    "ChFilterImageResize",
];

/// `LidarReturnMode` of ChLidarSensor.h as an integer: 0 strongest, 1 mean,
/// 2 first, 3 last, 4 dual.
pub fn return_mode_code(mode: ReturnMode) -> u8 {
    match mode {
        ReturnMode::Strongest => 0,
        ReturnMode::Mean => 1,
        ReturnMode::First => 2,
        ReturnMode::Last => 3,
        ReturnMode::Dual => 4,
    }
}

impl FilterJson {
    /// The position of the filter in [FILTER_NAMES].
    pub fn index(&self) -> usize {
        let name = self.kind.name();
        FILTER_NAMES.iter().position(|&n| n == name).unwrap_or(0)
    }

    /// The numbers that CreateFilterJSON passes to the constructor, in its
    /// order; a return mode as [return_mode_code].
    pub fn arguments(&self) -> Vec<f64> {
        match &self.kind {
            FilterKind::CameraNoiseConstNormal { mean, stdev } => {
                vec![(*mean).into(), (*stdev).into()]
            }
            FilterKind::CameraNoisePixDep { slope, intercept } => {
                vec![(*slope).into(), (*intercept).into()]
            }
            FilterKind::LidarNoiseXyzi {
                range,
                vertical,
                horizontal,
                intensity,
            } => [range, vertical, horizontal, intensity]
                .map(|&v| f64::from(v))
                .to_vec(),
            FilterKind::Visualize { width, height } | FilterKind::ImageResize { width, height } => {
                vec![(*width).into(), (*height).into()]
            }
            FilterKind::LidarIntensityClip {
                threshold,
                default_distance,
            } => {
                vec![(*threshold).into(), (*default_distance).into()]
            }
            FilterKind::LidarReduce { mode, radius } => {
                vec![return_mode_code(*mode).into(), (*radius).into()]
            }
            FilterKind::VisualizePointCloud {
                width,
                height,
                zoom,
            } => {
                vec![(*width).into(), (*height).into(), (*zoom).into()]
            }
            _ => Vec::new(),
        }
    }

    /// The text that the constructor receives: the data path of a save
    /// filter, else the name.
    pub fn text(&self) -> &str {
        match &self.kind {
            FilterKind::Save { path }
            | FilterKind::SavePtCloud { path }
            | FilterKind::RadarSavePc { path } => path,
            _ => &self.name,
        }
    }
}

/// CreateFilterJSON for one entry of `Filters`.
fn filter_json(value: &Value) -> Result<FilterJson, JsonError> {
    let filter = value
        .get("Filter")
        .and_then(Value::as_str)
        .ok_or(JsonError::Invalid("Filter"))?;
    let size = |key| integer(value, key, 1, MAX_FILTER_SIZE).map(|v| v as i32);
    let path = || text_or_empty(value, "Data Path");
    let kind = match filter {
        "ChFilterCameraNoiseConstNormal" => FilterKind::CameraNoiseConstNormal {
            mean: finite(value, "Mean")?,
            stdev: finite(value, "Standard Deviation")?,
        },
        "ChFilterCameraNoisePixDep" => FilterKind::CameraNoisePixDep {
            slope: finite(value, "Variance Slope")?,
            intercept: finite(value, "Variance Intercept")?,
        },
        "ChFilterLidarNoiseXYZI" => FilterKind::LidarNoiseXyzi {
            range: finite(value, "Standard Deviation Range")?,
            vertical: finite(value, "Standard Deviation Vertical Angle")?,
            horizontal: finite(value, "Standard Deviation Horizontal Angle")?,
            intensity: finite(value, "Standard Deviation Intensity")?,
        },
        "ChFilterVisualize" => FilterKind::Visualize {
            width: size("Width")?,
            height: size("Height")?,
        },
        "ChFilterSave" => FilterKind::Save { path: path()? },
        "ChFilterSavePtCloud" => FilterKind::SavePtCloud { path: path()? },
        "ChFilterGrayscale" => FilterKind::Grayscale,
        "ChFilterR8Access" => FilterKind::R8Access,
        "ChFilterRGBA8Access" => FilterKind::Rgba8Access,
        "ChFilterXYZIAccess" => FilterKind::XyziAccess,
        "ChFilterDIAccess" => FilterKind::DiAccess,
        "ChFilterAccelAccess" => FilterKind::AccelAccess,
        "ChFilterGyroAccess" => FilterKind::GyroAccess,
        "ChFilterMagnetAccess" => FilterKind::MagnetAccess,
        "ChFilterGPSAccess" => FilterKind::GpsAccess,
        "ChFilterPCfromDepth" => FilterKind::PcFromDepth,
        "ChFilterLidarIntensityClip" => FilterKind::LidarIntensityClip {
            threshold: finite(value, "Intensity Threshold")?,
            default_distance: finite(value, "Default Distance")?,
        },
        "ChFilterLidarReduce" => FilterKind::LidarReduce {
            mode: return_mode(
                &text_or_empty(value, "Return Mode")?,
                ReturnMode::Mean,
                false,
            ),
            radius: integer(value, "Reduce Radius", 1, 1 << 10)? as i32,
        },
        "ChFilterRadarXYZReturn" => FilterKind::RadarXyzReturn,
        "ChFilterRadarProcess" => FilterKind::RadarProcess,
        "ChFilterRadarSavePC" => FilterKind::RadarSavePc { path: path()? },
        "ChFilterRadarAccess" => FilterKind::RadarAccess,
        "ChFilterRadarXYZAccess" => FilterKind::RadarXyzAccess,
        "ChFilterVisualizePointCloud" => FilterKind::VisualizePointCloud {
            width: size("Width")?,
            height: size("Height")?,
            zoom: finite(value, "Zoom")?,
        },
        "ChFilterImageResize" => FilterKind::ImageResize {
            width: size("Width")?,
            height: size("Height")?,
        },
        other => return Err(JsonError::Unsupported(other.to_string())),
    };
    let named = !matches!(
        kind,
        FilterKind::Save { .. } | FilterKind::SavePtCloud { .. } | FilterKind::RadarSavePc { .. }
    );
    let name = if named {
        text_or_empty(value, "Name")?
    } else {
        String::new()
    };
    Ok(FilterJson { kind, name })
}

/// ReadFilterListJSON: the filters of `Filters` in order, at most
/// [MAX_FILTERS]. A file without `Filters` is invalid. An unknown
/// filter rejects the whole list, where Chrono throws after pushing the
/// filters before it; a list is used whole or not at all. Text longer than
/// [MAX_TEXT] is rejected.
pub fn read_filter_list_json(text: &str) -> Result<Vec<FilterJson>, JsonError> {
    if text.len() > MAX_TEXT {
        return Err(JsonError::Invalid("text"));
    }
    let d = Value::parse(text).ok_or(JsonError::Syntax)?;
    let list = d
        .get("Filters")
        .and_then(Value::as_array)
        .ok_or(JsonError::Invalid("Filters"))?;
    if list.len() > MAX_FILTERS {
        return Err(JsonError::Invalid("Filters"));
    }
    list.iter().map(filter_json).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const GPS: &str = include_str!("../../../data/sensor/json/generic/GPS.json");
    const GYRO: &str = include_str!("../../../data/sensor/json/generic/Gyroscope.json");

    #[test]
    fn generic_files_and_rejections() {
        let gps = read_sensor_json(GPS, None, 0, Frame::IDENTITY, 1, 0.37).unwrap();
        assert_eq!(
            (gps.update_rate(), gps.lag(), gps.collection_window()),
            (10., 0.1, 0.)
        );
        assert_eq!(check_filter_list_json(GPS, gps.kind()), Ok(1));
        assert_eq!(
            check_filter_list_json(GYRO, gps.kind()),
            Err(JsonError::Unsupported("ChFilterGyroAccess".into()))
        );
        assert_eq!(
            read_sensor_json(GYRO, Some("GPS"), 0, Frame::IDENTITY, 1, 0.).err(),
            Some(JsonError::Unsupported("Gyroscope".into()))
        );
        assert_eq!(
            read_sensor_json("{", None, 0, Frame::IDENTITY, 1, 0.).err(),
            Some(JsonError::Syntax)
        );
        let walk = GPS.replace("\"ChNoiseNormal\"", "\"ChNoiseRandomWalks\"");
        assert_eq!(
            read_sensor_json(&walk, None, 0, Frame::IDENTITY, 1, 0.).err(),
            Some(JsonError::Unsupported("ChNoiseRandomWalks".into()))
        );
        let negative = GPS.replace("[2.0, 3.0, 1.0]", "[-2.0, 3.0, 1.0]");
        assert_eq!(
            read_sensor_json(&negative, None, 0, Frame::IDENTITY, 1, 0.).err(),
            Some(JsonError::Invalid("Noise Model"))
        );
        let short = GPS.replace("[-89.400, 43.070, 260.0]", "[1, 2]");
        assert_eq!(
            read_sensor_json(&short, None, 0, Frame::IDENTITY, 1, 0.).err(),
            Some(JsonError::Invalid("GPS Reference"))
        );
        // Hostile files: a large flat array, deep nesting, overflowing numbers.
        let flat = format!("{{\"Junk\":[{}1]}}", "1,".repeat(MAX_TEXT / 2));
        let deep = "[".repeat(200_000);
        let huge = GPS.replace("\"Lag\": 0.1", "\"Lag\": 1e999");
        let rate = GPS.replace("\"Update Rate\": 10", "\"Update Rate\": \"10\"");
        for (text, error) in [
            (flat.as_str(), JsonError::Invalid("text")),
            (deep.as_str(), JsonError::Syntax),
            (huge.as_str(), JsonError::Syntax),
            (rate.as_str(), JsonError::Invalid("Update Rate")),
        ] {
            let read = read_sensor_json(text, None, 0, Frame::IDENTITY, 1, 0.);
            assert_eq!(read.err(), Some(error.clone()));
        }
        assert_eq!(
            check_filter_list_json(&flat, gps.kind()),
            Err(JsonError::Invalid("text"))
        );
        let camera = GPS.replace("\"GPS\"", "\"Camera\"");
        assert_eq!(
            read_sensor_json(&camera, None, 0, Frame::IDENTITY, 1, 0.).err(),
            Some(JsonError::Unsupported("Camera".into()))
        );
    }
}
