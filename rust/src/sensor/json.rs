//! The ChSensorUtilsJSON readers of the dynamic sensors: ReadSensorJSON,
//! ReadGPSSensorJSON, ReadAccelerometerSensorJSON, ReadGyroscopeSensorJSON,
//! ReadMagnetometerSensorJSON, CreateNoiseJSON and the access filters of
//! ReadFilterListJSON. Numbers that Chrono reads with `GetFloat` or into a
//! `ChVector3f` are rounded to single precision, as there.

use super::dynamic::{DynamicSensor, Kind};
use super::noise_model::NoiseModel;
use crate::json::Value;
use crate::math::{Frame, Vec3};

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
    if text.len() > MAX_TEXT {
        return Err(JsonError::Invalid("text"));
    }
    let d = Value::parse(text).ok_or(JsonError::Syntax)?;
    let filters = d
        .get("Filters")
        .and_then(Value::as_array)
        .ok_or(JsonError::Invalid("Filters"))?;
    let access = match kind {
        Kind::Gps { .. } => "ChFilterGPSAccess",
        Kind::Accelerometer => "ChFilterAccelAccess",
        Kind::Gyroscope => "ChFilterGyroAccess",
        Kind::Magnetometer { .. } => "ChFilterMagnetAccess",
        Kind::Tachometer { .. } => "ChFilterTachometerAccess",
    };
    for f in filters {
        let name = f
            .get("Filter")
            .and_then(Value::as_str)
            .ok_or(JsonError::Invalid("Filter"))?;
        if name != access {
            return Err(JsonError::Unsupported(name.to_string()));
        }
    }
    Ok(filters.len())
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
