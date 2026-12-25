//! ChFilter::Initialize of every filter class on every sensor class and input
//! buffer, from sensor-graph.csv (src/tests/rust/sensor-graph.sh), against
//! `graph::initialize_filter`. Rows: class, filter code (0 to 34 in the order
//! of `FilterKind::NAMED`, 100 plus the buffer kind for an access filter),
//! input (0 to 17 in the order of `BufferKind::ALL`, 18 none), result: the
//! output buffer kind, or -1 null buffer, -2 buffer type, -3 sensor type,
//! -4 an update filter error with its text (`;` for a comma, `\n` for a
//! line break). Every row must match exactly.

use chrono_rs::sensor::base::{BufferKind, FilterKind};
use chrono_rs::sensor::graph::{initialize_filter, GraphError, SensorClass};

fn kind(code: usize) -> FilterKind {
    if code >= 100 {
        FilterKind::Access(BufferKind::ALL[code - 100])
    } else {
        FilterKind::NAMED[code]
    }
}

fn code(result: &Result<BufferKind, GraphError>) -> (i64, String) {
    match result {
        Ok(b) => (
            BufferKind::ALL.iter().position(|x| x == b).unwrap() as i64,
            String::new(),
        ),
        Err(GraphError::NullBuffer { .. }) => (-1, String::new()),
        Err(GraphError::BufferTypeMismatch { .. }) => (-2, String::new()),
        Err(GraphError::SensorTypeMismatch { .. }) => (-3, String::new()),
        Err(e) => (-4, e.to_string()),
    }
}

#[test]
fn every_filter_on_every_sensor_and_buffer() {
    let text = include_str!("sensor-graph.csv");
    let mut wrong = Vec::new();
    let mut rows = 0;
    for line in text.lines() {
        let f: Vec<&str> = line.splitn(5, ',').collect();
        let (c, k, input): (usize, usize, usize) = (
            f[0].parse().unwrap(),
            f[1].parse().unwrap(),
            f[2].parse().unwrap(),
        );
        let expected: i64 = f[3].parse().unwrap();
        let input = BufferKind::ALL.get(input).copied();
        let got = initialize_filter(kind(k), "F", "S", SensorClass::ALL[c], input);
        let (got, message) = code(&got);
        if got != expected
            || (expected == -4 && message != f[4].replace(';', ",").replace("\\n", "\n"))
        {
            wrong.push(format!("{line} -> {got} {message}"));
        }
        rows += 1;
    }
    assert_eq!(rows, 11628);
    // chrono_sensor declares no access filter for Half4 and Float4, so the
    // table has no such rows: the kinds that name one must be refused.
    for b in [BufferKind::Half4, BufferKind::Float4] {
        assert!(!b.has_access_filter());
        for c in SensorClass::ALL {
            let got = initialize_filter(FilterKind::Access(b), "F", "S", c, Some(b));
            assert!(
                matches!(got, Err(GraphError::BufferTypeMismatch { .. })),
                "{b:?} {c:?}"
            );
        }
    }
    assert!(
        wrong.is_empty(),
        "{} rows differ:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

/// The enum names of ChSensorUtils, from sensor-names.csv (the same
/// generator): kind, ordinal, text, for every ordinal and two beyond.
#[test]
fn enum_names_match_sensor_utils() {
    use chrono_rs::sensor::utils::{
        camera_lens_model_type_as_string, camera_noise_model_type_as_string,
        lidar_noise_model_type_as_string, lidar_return_mode_as_string, light_type_as_string,
        NAME_FUNCTIONS,
    };
    let mut rows = 0;
    for line in include_str!("sensor-names.csv").lines() {
        let f: Vec<&str> = line.splitn(3, ',').collect();
        let (kind, ordinal): (usize, u32) = (f[0].parse().unwrap(), f[1].parse().unwrap());
        assert_eq!(NAME_FUNCTIONS[kind](ordinal), f[2], "{line}");
        rows += 1;
    }
    assert_eq!(rows, 30);
    assert_eq!(camera_lens_model_type_as_string(1), "Spherical");
    assert_eq!(camera_noise_model_type_as_string(2), "Pixel_dependent");
    assert_eq!(light_type_as_string(6), "Area");
    assert_eq!(lidar_return_mode_as_string(0), "Strongest_return");
    assert_eq!(
        lidar_noise_model_type_as_string(u32::MAX),
        "Unknown noise model"
    );
}

// ChFilterGrayscale.cpp:26 and ChFilterImageOps.cpp:54-306.
const NAMES_WITHOUT_CUDA: [&str; 9] = [
    "Grayscale",
    "ImageHalf4ToRGBA8",
    "RGBDHalf4ToImageHalf4",
    "RGBDHalf4ToR8",
    "ImageHalf4ToRGBA16",
    "DepthToRGBA8",
    "NormalToRGBA8",
    "ImageResize",
    "ImgAlias",
];

/// The default names of the filter constructors, from sensor-defaults.csv (the
/// same generator): filter code, name.
#[test]
fn default_names_match_the_constructors() {
    let mut rows = 0;
    for line in include_str!("sensor-defaults.csv").lines() {
        let (code, name) = line.split_once(',').unwrap();
        let code = code.parse().unwrap();
        let given = kind(code).default_name();
        // The image operations of the CUDA build have no name; the port has the
        // names that the other builds give.
        let other = match code {
            5 => Some(0),
            9..=16 => Some(code - 8),
            _ => None,
        };
        if let Some(i) = other {
            assert!(name.is_empty(), "{line}");
            assert_eq!(given, NAMES_WITHOUT_CUDA[i], "{line}");
        } else {
            assert_eq!(given, name, "{line}");
        }
        rows += 1;
    }
    assert_eq!(rows, 51);
}
