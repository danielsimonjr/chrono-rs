//! Read the dynamic sensor files of data/sensor/json and three more files
//! with the JSON readers and compare every stored parameter with the
//! compiled ChSensorUtilsJSON. Parameters are copied or rounded once, so
//! they must agree exactly.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    sensor::{
        dynamic::Kind,
        json::{check_filter_list_json, read_sensor_json, JsonError},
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
