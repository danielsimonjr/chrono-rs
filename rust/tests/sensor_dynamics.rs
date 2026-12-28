//! Replay ChDynamicsManager with the GPS, IMU and tachometer sensors, their
//! access filters and the four noise models against the compiled classes.
//! Body states come from the C++ table, so only the sensors are compared.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    sensor::{
        dynamic::{Axis, Kind},
        DynamicSensor, DynamicsManager, NoiseModel,
    },
};

// Values are sums and products of at most a few hundred terms of order 1e3
// or less, so 1e-11 leaves several digits of margin above the 1e-13
// differences between the quaternion and cross product forms of the point
// acceleration. Tachometer values are single precision in both codes.
const TOLERANCE: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("sensor-dynamics.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn frame(p: [f64; 3], angle: f64, axis: Vec3) -> Frame {
    Frame::new(
        Vec3::new(p[0], p[1], p[2]),
        Quat::from_axis_angle(axis, angle),
    )
}

/// The sensors of the generator, in the same order, constructed at `time`.
fn sensors(first: bool, time: f64) -> Vec<DynamicSensor> {
    let offset = frame([0.1, 0.2, 0.3], 0.4, Vec3::Z);
    let tilted = frame([-0.3, 0., 0.5], 1.2, Vec3::X);
    let madison = Vec3::new(-89.4, 43.07, 260.);
    let meridian = Vec3::new(179.99, -33., 10.);
    let pole = Vec3::new(-72.68, 80.65, 0.);
    let gps = |reference| Kind::Gps { reference };
    let mag = |reference| Kind::Magnetometer { reference };
    let tach = |axis| Kind::Tachometer { axis };
    let walk4 = NoiseModel::random_walks_default(11, 0., 0.5, 100.);
    let walk6 = NoiseModel::random_walks(12, 0., 2., 230., 0.05, 0.4);
    let normal = NoiseModel::normal(13, Vec3::new(0.1, -0.2, 0.3), Vec3::new(0.01, 0.02, 0.04));
    let drift = NoiseModel::normal_drift(
        14,
        200.,
        Vec3::new(0., 0., 0.01),
        Vec3::new(0.001, 0.003, 0.002),
        0.01,
        0.5,
    );
    let still = NoiseModel::normal_drift(
        15,
        77.7,
        Vec3::new(0.5, 0., 0.),
        Vec3::new(0.1, 0.2, 0.3),
        0.01,
        0.,
    );
    let field = NoiseModel::normal(16, Vec3::ZERO, Vec3::new(1e-3, 2e-3, 3e-3));
    type Spec = (Kind, usize, f32, Frame, Option<NoiseModel>, f32, f32);
    let specs: Vec<Spec> = if first {
        vec![
            (gps(madison), 0, 50., offset, None, 0., 0.),
            (gps(meridian), 1, 30., tilted, walk4, 0.02, 0.04),
            (gps(madison), 0, 1000., tilted, walk6, 0.005, 0.),
            (Kind::Accelerometer, 0, 100., offset, normal, 0.004, 0.01),
            (Kind::Accelerometer, 1, 1500., tilted, None, 0., 0.),
            (Kind::Gyroscope, 1, 200., offset, drift, 0.0035, 0.),
            (Kind::Gyroscope, 0, 77.7, tilted, still, 0., 0.003),
            (mag(madison), 0, 60., tilted, field, 0.01, 0.),
            (mag(pole), 2, 10., Frame::IDENTITY, None, 0., 0.),
            (tach(Axis::X), 1, 25., offset, None, 0., 0.02),
            (tach(Axis::Y), 1, 25., offset, None, 0.01, 0.),
            (tach(Axis::Z), 0, 400., tilted, None, 0., 0.),
        ]
    } else {
        vec![
            (Kind::Accelerometer, 0, 40., offset, None, 0., 0.),
            (gps(meridian), 1, 7., offset, None, 0.1, 0.05),
        ]
    };
    specs
        .into_iter()
        .map(|(kind, parent, rate, offset, noise, window, lag)| {
            let mut s = DynamicSensor::new(kind, parent, rate, offset, noise, time).unwrap();
            assert!(s.set_collection_window(window) && s.set_lag(lag));
            s
        })
        .collect()
}

fn body(row: &[f64]) -> Body {
    let v = |i: usize| Vec3::new(row[i], row[i + 1], row[i + 2]);
    let mut b = Body::new(1., v(4)).unwrap();
    b.orientation = Quat::new(row[7], row[8], row[9], row[10]);
    b.velocity = v(11);
    b.angular_velocity = v(14);
    b.acceleration = v(17);
    b.angular_acceleration = v(20);
    b
}

#[test]
fn dynamic_sensors_match_cpp() {
    let rows = rows();
    let gravity = Vec3::new(0.3, -0.2, -9.81);
    let mut manager = DynamicsManager::new();
    for s in sensors(true, 0.) {
        manager.add(s).unwrap();
    }
    let launches: Vec<u32> = rows
        .iter()
        .filter(|r| r[0] == 2.)
        .map(|r| r[2] as u32)
        .collect();
    let (mut checked, mut worst) = (0, 0f64);
    for step in 1..=300 {
        let bodies: Vec<&Vec<f64>> = rows
            .iter()
            .filter(|r| r[0] == 0. && r[1] == step as f64)
            .collect();
        let time = bodies[0][2];
        if step == 123 {
            for s in sensors(false, time) {
                assert_eq!(s.num_launches(), launches[manager.len()]);
                manager.add(s).unwrap();
            }
        }
        let bodies: Vec<Body> = bodies.iter().map(|r| body(r)).collect();
        manager.update(time, gravity, &bodies).unwrap();
        for r in rows.iter().filter(|r| r[0] == 1. && r[1] == step as f64) {
            let reading = manager.most_recent_buffer(r[3] as usize, r[2]).unwrap();
            assert_eq!(reading.launched, r[4] as u32, "step {step} sensor {}", r[3]);
            assert_eq!(
                f64::from(reading.time_stamp),
                r[5],
                "step {step} sensor {}",
                r[3]
            );
            assert_eq!(
                reading.values.is_some(),
                r[6] == 1.,
                "step {step} sensor {}",
                r[3]
            );
            let values = reading.values.unwrap_or([0.; 4]);
            for (a, e) in values.iter().zip(&r[7..11]) {
                assert!(a.is_finite() && e.is_finite());
                let d = (a - e).abs();
                assert!(d <= TOLERANCE, "step {step} sensor {}: {a} != {e}", r[3]);
                worst = worst.max(d);
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 300 * 12 + 178 * 2);
    println!("{checked} readings, largest difference {worst:e}");
}

#[test]
fn noise_models_match_cpp() {
    let mut models = [
        NoiseModel::normal(21, Vec3::new(1., 2., 3.), Vec3::new(0.1, 1., 10.)).unwrap(),
        NoiseModel::normal_drift(
            22,
            10.,
            Vec3::new(-1., 0., 1.),
            Vec3::new(2., 0.5, 0.25),
            3.,
            0.2,
        )
        .unwrap(),
        NoiseModel::random_walks(23, 5., 3., 7., 1.5, 2.5).unwrap(),
        NoiseModel::random_walks_default(24, 0., 0.7, 1000.).unwrap(),
        NoiseModel::normal(25, Vec3::ZERO, Vec3::ZERO).unwrap(),
        NoiseModel::none(),
    ];
    let mut worst = 0f64;
    let rows = rows();
    let calls: Vec<&Vec<f64>> = rows.iter().filter(|r| r[0] == 3.).collect();
    assert_eq!(calls.len(), 42);
    for r in calls {
        let c = r[2];
        let data = Vec3::new(0.5 * c, -c, 2.);
        let v = models[r[1] as usize]
            .add_noise_interval(data, r[3] as f32, r[4] as f32)
            .unwrap();
        for (a, e) in [v.x, v.y, v.z].iter().zip(&r[5..8]) {
            let d = (a - e).abs();
            assert!(d <= TOLERANCE, "model {} call {c}: {a} != {e}", r[1]);
            worst = worst.max(d);
        }
    }
    println!("42 calls, largest difference {worst:e}");
}

/// GetGPSReference of the GPS and the magnetometer, and the AddNoise without
/// times: a walk leaves the data, no noise leaves it, the normal noise of a
/// zero deviation adds its mean, and the drift noise equals the call with
/// times, which it ignores.
#[test]
fn sensors_keep_their_reference_and_plain_noise_calls() {
    let reference = Vec3::new(-89.4, 43.07, 260.);
    for kind in [Kind::Gps { reference }, Kind::Magnetometer { reference }] {
        let s = DynamicSensor::new(kind, 0, 10., Frame::IDENTITY, None, 0.).unwrap();
        assert_eq!(s.kind(), kind);
    }
    let data = Vec3::new(1., 2., 3.);
    assert_eq!(NoiseModel::none().add_noise(data), data);
    let mut walk = NoiseModel::random_walks_default(3, 7., 1., 10.).unwrap();
    assert_eq!(walk.add_noise(data), data);
    let mut normal = NoiseModel::normal(3, Vec3::X, Vec3::ZERO).unwrap();
    assert_eq!(normal.add_noise(data), Vec3::new(2., 2., 3.));
    let drift = || {
        let one = Vec3::new(1., 1., 1.);
        NoiseModel::normal_drift(9, 50., Vec3::ZERO, one, 0.5, 2.).unwrap()
    };
    let (mut a, mut b) = (drift(), drift());
    for i in 0..10 {
        let t = i as f32;
        assert_eq!(
            Some(a.add_noise(data)),
            b.add_noise_interval(data, t, t + 1.)
        );
    }
}

#[test]
fn mounted_specific_force_and_rates_keep_archived_behavior_opt_in() {
    let mut m = DynamicsManager::new();
    let gravity = Vec3::new(0., 0., -9.81);
    let mut b = Body::new(1., Vec3::ZERO).unwrap();
    b.orientation = Quat::from_axis_angle(Vec3::X, std::f64::consts::FRAC_PI_2);
    b.acceleration = gravity;
    b.angular_velocity = Vec3::X;
    let mount = Frame::new(
        Vec3::ZERO,
        Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
    );
    for kind in [Kind::Accelerometer, Kind::Gyroscope] {
        for archived in [false, true] {
            let mut s = DynamicSensor::new(kind, 0, 10., mount, None, 0.).unwrap();
            s.set_compiled_quirks(archived);
            m.add(s).unwrap();
        }
    }
    m.update(0., gravity, &[b]).unwrap();
    let expected = [Vec3::ZERO, Vec3::new(0., -9.81, -9.81), -Vec3::Y, Vec3::X];
    for (i, e) in expected.iter().enumerate() {
        let v = m.most_recent_buffer(i, 0.).unwrap().values.unwrap();
        assert!((Vec3::new(v[0], v[1], v[2]) - *e).norm() < 1e-12);
    }
}

#[test]
fn tilted_madison_magnetometer_matches_both_cpp_revisions() {
    let mut m = DynamicsManager::new();
    let mount = Frame::new(
        Vec3::ZERO,
        Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
    );
    let kind = Kind::Magnetometer {
        reference: Vec3::new(-89.4, 43.07, 260.),
    };
    for archived in [false, true] {
        let mut sensor = DynamicSensor::new(kind, 0, 10., mount, None, 0.).unwrap();
        sensor.set_compiled_quirks(archived);
        m.add(sensor).unwrap();
    }
    m.update(0., Vec3::ZERO, &[Body::new(1., Vec3::ZERO).unwrap()])
        .unwrap();
    // Noiseless mounted C++ measurements, current and 47d2a9b0d1.
    for (i, expected) in [
        Vec3::new(
            0.1874175859543208,
            -0.01425405536662219,
            -0.4803069667493212,
        ),
        Vec3::new(
            -0.04745105609112251,
            0.19095410503481022,
            0.46599206964288614,
        ),
    ]
    .iter()
    .enumerate()
    {
        let b = m.most_recent_buffer(i, 0.).unwrap();
        assert_eq!((b.launched, b.time_stamp), (1, 0.));
        let v = b.values.unwrap();
        assert!((Vec3::new(v[0], v[1], v[2]) - *expected).norm() < 1e-12);
    }
}
