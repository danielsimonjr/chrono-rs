//! Read the dynamic sensor files of data/sensor/json and three more files
//! with the JSON readers and compare every stored parameter with the
//! compiled ChSensorUtilsJSON. Parameters are copied or rounded once, so
//! they must agree exactly.
use chrono_rs::{
    lidar::{Lidar, ReturnMode},
    math::{Frame, Quat, Vec3},
    radar::Radar,
    sensor::{
        dynamic::Kind,
        json::{
            check_filter_list_json, noise_from_json, read_filter_list_json,
            read_optical_sensor_json, read_sensor_json, return_mode_code, FilterJson, FilterSpec,
            JsonError, LensModel, OpticalKind, OpticalSensor, MAX_FILTERS, MAX_FILTER_SIZE,
            MAX_TEXT,
        },
    },
};

const WINDOWED: &str = r#"{"Type": "Sensor", "Template": "GPS",
 "Properties": {"Update Rate": 33.3, "Lag": -0.5, "Collection Window": 0.01,
  "GPS Reference": [179.95, -12.25, 1.5], "Noise Model": {"Noise Type": "ChNoiseNone"}}}"#;
const DRIFTING: &str = r#"{"Type": "Sensor", "Template": "Accelerometer",
 "Properties": {"Update Rate": 77.7, "Collection Window": 0.5,
  "Noise Model": {"Noise Type": "ChNoiseNormalDrift", "Update Rate": 77.7, "Mean": [0.1, 0.2, 0.3],
   "Standard Deviation": [0.01, 0.02, 0.03], "Bias Drift": 0.01, "Tau Drift": 0.3}}}"#;
const WALK: &str = r#"{"Type": "Sensor", "Template": "GPS",
 "Properties": {"Update Rate": 10, "GPS Reference": [0, 0, 0],
  "Noise Model": {"Noise Type": "ChNoiseRandomWalks", "Mean": 0, "Sigma": 1}}}"#;
const CAMERA: &str =
    r#"{"Type": "Sensor", "Template": "Camera", "Properties": {"Update Rate": 30}}"#;

pub fn files() -> [&'static str; 6] {
    [
        include_str!("../../data/sensor/json/generic/GPS.json"),
        include_str!("../../data/sensor/json/generic/Accelerometer.json"),
        include_str!("../../data/sensor/json/generic/Gyroscope.json"),
        include_str!("../../data/sensor/json/generic/Magnetometer.json"),
        WINDOWED,
        DRIFTING,
    ]
}

#[test]
fn json_readers_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("sensor-json.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let pose = Frame::new(Vec3::new(0.1, 0.2, 0.3), Quat::IDENTITY);
    for (text, r) in files().iter().zip(rows.iter().filter(|r| r[0] == 0.)) {
        let s = read_sensor_json(text, None, 0, pose, 7, 0.37).unwrap();
        let (kind, reference) = match s.kind() {
            Kind::Gps { reference } => (0., reference),
            Kind::Accelerometer => (1., Vec3::ZERO),
            Kind::Gyroscope => (2., Vec3::ZERO),
            Kind::Magnetometer { reference } => (3., reference),
            Kind::Tachometer { .. } => unreachable!(),
        };
        let p = s.noise().unwrap().parameters();
        let noise = match p[0] {
            1. => [vec![1., 0.], p[1..7].to_vec(), vec![0., 0.]].concat(),
            2. => p.clone(),
            _ => vec![0.; 10],
        };
        let actual = [
            vec![0., r[1], kind],
            [s.update_rate(), s.lag(), s.collection_window()]
                .map(f64::from)
                .to_vec(),
            vec![
                f64::from(s.num_launches()),
                reference.x,
                reference.y,
                reference.z,
            ],
            noise,
        ]
        .concat();
        assert_eq!(actual, *r, "file {}", r[1]);
    }
    // C++ throws invalid_argument for cases 0 to 3 and reads case 4.
    let outcomes: Vec<f64> = rows.iter().filter(|r| r[0] == 1.).map(|r| r[2]).collect();
    assert_eq!(outcomes, [1., 1., 1., 1., 0.]);
    let [gps, accelerometer, _, magnetometer, ..] = files();
    let unsupported = |e: Result<_, JsonError>| matches!(e, Err(JsonError::Unsupported(_)));
    assert!(unsupported(read_sensor_json(
        accelerometer,
        Some("GPS"),
        0,
        pose,
        7,
        0.
    )));
    assert!(unsupported(read_sensor_json(WALK, None, 0, pose, 7, 0.)));
    assert!(unsupported(read_sensor_json(CAMERA, None, 0, pose, 7, 0.)));
    // The documented access filter is read; C++ needs a ray tracing back-end (case 3).
    let s = read_sensor_json(gps, None, 0, pose, 7, 0.).unwrap();
    assert_eq!(check_filter_list_json(gps, s.kind()), Ok(1));
    assert!(read_sensor_json(magnetometer, Some("Magnetometer"), 0, pose, 7, 0.).is_ok());
}

// The optical files of the generator, in its order: rows 2 and 3, file 0 to 11.
const CAMERA_FOV: &str = r#"{"Type": "Sensor", "Template": "Camera",
 "Properties": {"Update Rate": 12.5, "Width": 64, "Height": 48, "Horizontal Field of View": 2.1, "Lens Model": "FOV_LENS"}}"#;
const CAMERA_TYPED: &str = r#"{"Type": "Sensor", "Template": "Camera",
 "Properties": {"Update Rate": 7, "Width": 3, "Height": 2, "Horizontal Field of View": 0.7, "Supersample Factor": 3,
  "Lens Type": "", "Lens Model": "FOV_LENS", "Lag": 0.125, "Exposure Time": 0.01}}"#;
const LIDAR_MODES: &str = r#"{"Type": "Sensor", "Template": "Lidar",
 "Properties": {"Update Rate": 10, "Width": 20, "Height": 4, "Horizontal Field of View": 1.5,
  "Max Vertical Angle": 0.3, "Min Vertical Angle": -0.1, "Max Distance": 40.5, "Sample Radius": 3,
  "Vertical Divergence Angle": 0.002, "Horizontal Divergence Angle": 0.004, "Return Mode": "MEAN_RETURN",
  "Near Clip": 0.25, "Lag": 0.05, "Collection Window": 0.1},
 "Filters": [{"Filter": "ChFilterDIAccess"}, {"Filter": "ChFilterLidarIntensityClip", "Intensity Threshold": 0.1,
   "Default Distance": 0}, {"Filter": "ChFilterLidarReduce", "Reduce Radius": 2},
  {"Filter": "ChFilterLidarReduce", "Return Mode": "DUAL_RETURN", "Reduce Radius": 1, "Name": "Dual"},
  {"Filter": "ChFilterSavePtCloud", "Data Path": "out/"}, {"Filter": "ChFilterXYZIAccess"}]}"#;
const RADAR: &str = r#"{"Type": "Sensor", "Template": "Radar",
 "Properties": {"Update Rate": 25, "Width": 30, "Height": 10, "Horizontal Field of View": 0.8,
  "Vertical Field of View": 0.15, "Max Distance": 120, "Near Clip": 0.5, "Lag": 0.3, "Collection Window": 0.02},
 "Filters": [{"Filter": "ChFilterRadarProcess"}, {"Filter": "ChFilterRadarXYZReturn", "Name": "xyz"},
  {"Filter": "ChFilterRadarSavePC", "Data Path": "radar/"}, {"Filter": "ChFilterRadarAccess"},
  {"Filter": "ChFilterRadarXYZAccess"}]}"#;
const FILTERS: &str = r#"{"Filters": [{"Filter": "ChFilterCameraNoiseConstNormal", "Mean": 0.1, "Standard Deviation": 0.2, "Name": "n"},
  {"Filter": "ChFilterSave", "Data Path": "img/"}, {"Filter": "ChFilterSave"}, {"Filter": "ChFilterImageResize",
   "Width": 320, "Height": 240}, {"Filter": "ChFilterAccelAccess"}, {"Filter": "ChFilterGyroAccess"},
  {"Filter": "ChFilterMagnetAccess"}, {"Filter": "ChFilterGPSAccess", "Name": "g"}]}"#;
const UNKNOWN: &str =
    r#"{"Filters": [{"Filter": "ChFilterGrayscale"}, {"Filter": "ChFilterTachometerAccess"}]}"#;
/// The optical files: file index of the generator, text, and whether the
/// inclusive default differs from the compiled reader.
pub fn optical_files() -> [(String, bool); 11] {
    let modes = |m: &str| LIDAR_MODES.replace("MEAN_RETURN", m);
    [
        (
            include_str!("../../data/sensor/json/generic/Camera.json").into(),
            false,
        ),
        (CAMERA_FOV.into(), true),
        (CAMERA_TYPED.into(), false),
        (
            include_str!("../../data/sensor/json/generic/Lidar.json").into(),
            false,
        ),
        (
            include_str!("../../data/sensor/json/Velodyne/HDL-32E.json").into(),
            false,
        ),
        (
            include_str!("../../data/sensor/json/Velodyne/VLP-16.json").into(),
            false,
        ),
        (LIDAR_MODES.into(), false),
        (modes("FIRST_RETURN"), false),
        (modes("LAST_RETURN"), false),
        (modes("DUAL_RETURN"), true),
        (RADAR.into(), false),
    ]
}

/// `LidarReturnMode` as an integer of ChLidarSensor.h.
fn mode_code(mode: ReturnMode) -> f64 {
    return_mode_code(mode).into()
}

/// A filter as the recording classes of the generator print it.
fn filter_row(f: &FilterJson) -> Vec<f64> {
    let named = f64::from(u8::from(!f.text().is_empty()));
    [vec![f.index() as f64], f.arguments(), vec![named]].concat()
}

/// A sensor as the recording classes of the generator print it, after the
/// template; `None` for a lidar or radar, whose grid is compared whole.
fn sensor_row(s: &OpticalSensor) -> Vec<f64> {
    let lag = s.lag.map_or(-1., f64::from);
    let window = s.collection_window.map_or(-1., f64::from);
    let head = vec![lag, window, s.update_rate.into()];
    match s.kind {
        OpticalKind::Camera(c) => {
            let lens = f64::from(u8::from(c.lens == LensModel::FovLens));
            [
                head,
                vec![
                    c.width.into(),
                    c.height.into(),
                    c.h_fov.into(),
                    c.supersample.into(),
                    lens,
                ],
            ]
            .concat()
        }
        OpticalKind::Lidar(_, b) => [
            head,
            vec![
                0.,
                b.sample_radius as f64,
                b.vertical,
                b.horizontal,
                mode_code(b.mode),
            ],
        ]
        .concat(),
        OpticalKind::Radar(_) => head,
    }
}

#[test]
fn optical_readers_and_filter_lists_match_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("sensor-json.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect();
    let headers: Vec<_> = rows.iter().filter(|r| r[0] == 2.).collect();
    assert_eq!(headers.len(), 11);
    let mut differing = 0;
    for (k, (text, differs)) in optical_files().iter().enumerate() {
        let r = headers[k];
        assert_eq!(r[1], k as f64);
        let compiled = read_optical_sensor_json(text, None, true).unwrap();
        let default = read_optical_sensor_json(text, None, false).unwrap();
        assert_eq!(compiled != default, *differs, "file {k}");
        differing += usize::from(compiled != default);
        let row = sensor_row(&compiled);
        match compiled.kind {
            OpticalKind::Camera(_) => {
                assert_eq!(r[2], 0.);
                assert_eq!(row[..], r[3..], "file {k}");
            }
            OpticalKind::Lidar(lidar, _) => {
                assert_eq!(r[2], 1.);
                // rate, width, height, hfov, max v, min v, max distance, ..., near clip
                let grid = Lidar::new(
                    r[6] as usize,
                    r[7] as usize,
                    r[8],
                    r[10],
                    r[9],
                    r[17],
                    r[11],
                );
                assert_eq!(Some(lidar), grid, "file {k}");
                // The one turn of the files is stored as the f32 of the C++, not as TAU.
                if k == 3 {
                    assert_eq!(r[8], 6.2831854820251465);
                    let h_fov = 2. * lidar.angles(r[6] as usize - 1, 0).0;
                    assert_eq!(h_fov, 6.2831854820251465);
                    assert!(h_fov - std::f64::consts::TAU > 1.7e-7);
                }
                assert_eq!(row[..3], r[3..6], "file {k}");
                assert_eq!(row[3..], r[12..17], "file {k}");
            }
            OpticalKind::Radar(radar) => {
                assert_eq!(r[2], 2.);
                let grid = Radar::new(r[6] as usize, r[7] as usize, r[8], r[9], r[11], r[10]);
                assert_eq!(Some(radar), grid);
                assert_eq!(row[..], r[3..6]);
            }
        }
        if text.contains("\"Filters\"") {
            let filters = read_filter_list_json(text).unwrap();
            let expected: Vec<_> = rows
                .iter()
                .filter(|r| r[0] == 3. && r[1] == k as f64)
                .collect();
            assert_eq!(filters.len(), expected.len(), "file {k}");
            for (i, (f, e)) in filters.iter().zip(&expected).enumerate() {
                assert_eq!(e[2], i as f64);
                assert_eq!(filter_row(f)[..], e[3..], "file {k} filter {i}");
            }
        }
    }
    assert_eq!(differing, 2);
    // The generic camera names a lens model that no reader knows; FOV_LENS
    // without `Lens Type` is read only by default.
    let fov = read_optical_sensor_json(CAMERA_FOV, None, false).unwrap();
    assert!(matches!(fov.kind, OpticalKind::Camera(c) if c.lens == LensModel::FovLens));
    let dual = read_optical_sensor_json(
        &LIDAR_MODES.replace("MEAN_RETURN", "DUAL_RETURN"),
        None,
        false,
    )
    .unwrap();
    assert!(matches!(dual.kind, OpticalKind::Lidar(_, b) if b.mode == ReturnMode::Dual));
    // A list without sensor (file 11).
    let list = read_filter_list_json(FILTERS).unwrap();
    let expected: Vec<_> = rows.iter().filter(|r| r[0] == 3. && r[1] == 11.).collect();
    assert_eq!(list.len(), expected.len());
    for (f, e) in list.iter().zip(&expected) {
        assert_eq!(filter_row(f)[..], e[3..]);
    }
    // Rows 4: the typed readers throw on another template, an unknown filter
    // throws after the C++ pushed the filters before it; here the list is
    // refused whole.
    let outcomes: Vec<_> = rows.iter().filter(|r| r[0] == 4.).map(|r| r[2]).collect();
    assert_eq!(outcomes, [1., 1., 1., 1., 1.]);
    let lidar = &optical_files()[3].0;
    let camera = &optical_files()[0].0;
    for (text, template) in [
        (lidar.as_str(), "Camera"),
        (RADAR, "Lidar"),
        (camera.as_str(), "Radar"),
    ] {
        assert!(matches!(
            read_optical_sensor_json(text, Some(template), false),
            Err(JsonError::Unsupported(_))
        ));
    }
    assert_eq!(
        read_filter_list_json(UNKNOWN),
        Err(JsonError::Unsupported("ChFilterTachometerAccess".into()))
    );
}

#[test]
fn optical_readers_reject_bad_files() {
    let camera = optical_files()[0].0.clone();
    let lidar = optical_files()[3].0.clone();
    let bad = |text: &str| read_optical_sensor_json(text, None, false);
    // Missing and mistyped members, a zero size, a supersample factor of zero,
    // a lens type without a model, the largest camera and one above it.
    for (text, key) in [
        (camera.replace("\"Width\": 1280,", ""), "Width"),
        (camera.replace("\"Width\": 1280", "\"Width\": 0"), "Width"),
        (camera.replace("\"Width\": 1280", "\"Width\": -1"), "Width"),
        (
            camera.replace("\"Width\": 1280", "\"Width\": 12.5"),
            "Width",
        ),
        (
            camera.replace("\"Supersample Factor\": 2", "\"Supersample Factor\": 0"),
            "Supersample Factor",
        ),
        (
            camera.replace("\"Lens Model\"", "\"Lens Type\""),
            "Lens Model",
        ),
        (
            camera.replace("\"Update Rate\": 30", "\"Update Rate\": 0"),
            "Update Rate",
        ),
        (camera.replace("\"Lag\": 0.02", "\"Lag\": 1e39"), "Lag"),
        (
            camera.replace("1280,\n    \"Height\": 720", "4096,\n    \"Height\": 4097"),
            "Width",
        ),
        (
            lidar.replace("\"Sample Radius\": 2", "\"Sample Radius\": 3"),
            "Sample Radius",
        ),
        (
            lidar.replace("\"Max Distance\": 100.0", "\"Max Distance\": 0"),
            "Properties",
        ),
        (
            lidar.replace(
                "\"Max Vertical Angle\": 0.2",
                "\"Max Vertical Angle\": -0.5",
            ),
            "Properties",
        ),
        (lidar.replace("6.28318530718", "6.2832"), "Properties"),
    ] {
        assert_eq!(bad(&text), Err(JsonError::Invalid(key)), "{key}");
    }
    let largest = camera.replace("1280,\n    \"Height\": 720", "2048,\n    \"Height\": 2048");
    assert!(bad(&largest).is_ok());
    assert_eq!(
        bad(&lidar.replace("\"Lidar\"", "\"Sonar\"")),
        Err(JsonError::Unsupported("Sonar".into()))
    );
    assert_eq!(
        bad(&lidar.replace("\"Sensor\"", "\"Senso\"")),
        Err(JsonError::Invalid("Type"))
    );
    assert_eq!(bad("[1"), Err(JsonError::Syntax));
    assert_eq!(
        bad(&" ".repeat(MAX_TEXT + 1)),
        Err(JsonError::Invalid("text"))
    );
    // Filter lists: the largest count and one above, sizes, a missing list.
    let list = |n: usize| {
        let one = r#"{"Filter": "ChFilterGrayscale"}"#;
        format!("{{\"Filters\": [{}]}}", vec![one; n].join(","))
    };
    assert_eq!(
        read_filter_list_json(&list(MAX_FILTERS)).map(|l| l.len()),
        Ok(MAX_FILTERS)
    );
    assert_eq!(
        read_filter_list_json(&list(MAX_FILTERS + 1)),
        Err(JsonError::Invalid("Filters"))
    );
    let visualize = |w: i64| {
        format!(r#"{{"Filters": [{{"Filter": "ChFilterVisualize", "Width": {w}, "Height": 9}}]}}"#)
    };
    assert!(read_filter_list_json(&visualize(MAX_FILTER_SIZE)).is_ok());
    assert_eq!(
        read_filter_list_json(&visualize(MAX_FILTER_SIZE + 1)),
        Err(JsonError::Invalid("Width"))
    );
    assert_eq!(
        read_filter_list_json(&visualize(0)),
        Err(JsonError::Invalid("Width"))
    );
    assert_eq!(
        read_filter_list_json("{}"),
        Err(JsonError::Invalid("Filters"))
    );
    let unnamed = r#"{"Filters": [{"Filter": "ChFilterGrayscale", "Name": 3}]}"#;
    assert_eq!(
        read_filter_list_json(unnamed),
        Err(JsonError::Invalid("Name"))
    );
}

#[test]
fn a_camera_whose_ray_count_overflows_is_invalid() {
    // 2^31 x 2^31 pixels times 2 x 2 rays is 2^64: the count must not wrap
    // to zero, and 4294967295 x 4294967295 must not overflow an i64.
    let camera = optical_files()[0].0.clone();
    for (side, factor) in [(2_147_483_648_u64, 2), (4_294_967_295, 1), (65_536, 1)] {
        let text = camera
            .replace(
                "1280,\n    \"Height\": 720",
                &format!("{side},\n    \"Height\": {side}"),
            )
            .replace(
                "\"Supersample Factor\": 2",
                &format!("\"Supersample Factor\": {factor}"),
            );
        assert_eq!(
            read_optical_sensor_json(&text, None, false),
            Err(JsonError::Invalid("Width")),
            "{side} {factor}"
        );
    }
}

#[test]
fn the_radar_reader_ignores_a_lag_of_any_type() {
    // ReadRadarSensorJSON (ChSensorUtilsJSON.cpp:245-289) never reads `Lag`,
    // so a mistyped or out-of-range lag cannot reject a radar file.
    let good = read_optical_sensor_json(RADAR, None, false).unwrap();
    assert_eq!(good.lag, None);
    for lag in ["\"x\"", "1e39", "[1]", "null"] {
        let text = RADAR.replace("\"Lag\": 0.3", &format!("\"Lag\": {lag}"));
        assert_eq!(
            read_optical_sensor_json(&text, None, false),
            Ok(good),
            "{lag}"
        );
    }
}

/// CreateFilterJSON gives the constructor arguments as a FilterSpec, and
/// CreateNoiseJSON is noise_from_json: a missing or unknown type is refused.
#[test]
fn filter_spec_and_noise_from_json() {
    let filters = read_filter_list_json(FILTERS).unwrap();
    assert_eq!(
        filters[0].kind,
        FilterSpec::CameraNoiseConstNormal {
            mean: 0.1,
            stdev: 0.2
        }
    );
    assert_eq!(filters[0].name, "n");
    let parse = |t: &str| chrono_rs::json::Value::parse(t).unwrap();
    assert!(noise_from_json(&parse(r#"{"Noise Type": "ChNoiseNone"}"#), 1).is_ok());
    assert!(noise_from_json(
        &parse(
            r#"{"Noise Type": "ChNoiseNormal", "Mean": [0, 0, 0], "Standard Deviation": [1, 1, 1]}"#
        ),
        1
    )
    .is_ok());
    assert_eq!(
        noise_from_json(&parse(r#"{"Noise Type": "ChNoiseRandomWalks"}"#), 1).err(),
        Some(JsonError::Unsupported("ChNoiseRandomWalks".into()))
    );
    assert_eq!(
        noise_from_json(&parse("{}"), 1).err(),
        Some(JsonError::Invalid("Noise Type"))
    );
}
