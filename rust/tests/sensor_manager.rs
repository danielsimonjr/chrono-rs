//! Replay ChSensorManager, the filter list of ChSensor and the random stream
//! keys against the compiled classes (sensor-manager.csv): stream ids at
//! each field limit, the stream indices after pushes and AddSensor, the
//! seeds with and without a fixed base seed, the manager slots, the setters,
//! the engines of the OptiX branch of AddSensor, the launch tests of
//! ChOptixEngine::UpdateSensors and the dynamic sensors through Update.
//! Every compared value is an integer or a time from the table, so the
//! comparison is exact.

use chrono_rs::math::{Frame, Vec3};
use chrono_rs::physics::Body;
use chrono_rs::sensor::base::{Filter, FilterKind, Sensor, UNASSIGNED_RNG_ID};
use chrono_rs::sensor::dynamic::Kind;
use chrono_rs::sensor::graph::GraphError;
use chrono_rs::sensor::manager::{
    make_rng_stream_id, AddError, RngError, RNG_FILTER_BITS, RNG_MANAGER_BITS, RNG_SENSOR_BITS,
    RNG_USAGE_BITS,
};
use chrono_rs::sensor::{
    BufferKind, DynamicSensor, ManagedSensor, RenderedSensor, RngUsage, SensorClass, SensorManager,
};
use std::sync::Mutex;

// The manager slots and the base seed belong to the process: one test at a time.
static SERIAL: Mutex<()> = Mutex::new(());

fn table() -> Vec<Vec<String>> {
    include_str!("sensor-manager.csv")
        .lines()
        .map(|l| l.split(',').map(str::to_owned).collect())
        .collect()
}

fn rows(kind: &str) -> Vec<Vec<String>> {
    table().into_iter().filter(|r| r[0] == kind).collect()
}

fn n(s: &str) -> i128 {
    s.parse().unwrap()
}

fn code(e: &RngError) -> i128 {
    match e {
        RngError::UsageOutOfRange => -1,
        RngError::TooManyFilters => -2,
        RngError::TooManySensors => -3,
        RngError::TooManyManagers => -4,
        RngError::NoIdentity(_) => -5,
        RngError::NoStreamIndex(_) => -6,
        RngError::UndeclaredUsage => -7,
    }
}

#[test]
fn stream_ids_match_make_rng_stream_id() {
    let rows = rows("1");
    assert_eq!(rows.len(), 15);
    for r in rows {
        let [m, o, f, u] = [1, 2, 3, 4].map(|i| r[i].parse::<u32>().unwrap());
        let got = match make_rng_stream_id(m, o, f, u) {
            Ok(id) => i128::from(id),
            Err(e) => code(&e),
        };
        assert_eq!(got, n(&r[5]), "{r:?}");
    }
}

fn kind_code(f: &Filter) -> u32 {
    match (f.kind(), f.name()) {
        (FilterKind::GpsUpdate, _) => 0,
        (FilterKind::Access(_), "gps access") => 1,
        (FilterKind::Grayscale, _) => 2,
        (FilterKind::Save, _) => 3,
        (FilterKind::AccelerometerUpdate, _) => 4,
        _ => 5,
    }
}

fn list(s: &Sensor) -> Vec<i128> {
    let mut v = vec![
        i128::from(s.rng_manager_id()),
        i128::from(s.rng_sensor_ordinal()),
        s.num_filters() as i128,
    ];
    for f in s.filter_list() {
        v.extend([i128::from(kind_code(f)), i128::from(f.rng_stream_index())]);
    }
    v
}

fn expect(rows: &[Vec<String>], step: &str) -> Vec<i128> {
    rows.iter().find(|r| r[1] == step).unwrap()[2..]
        .iter()
        .map(|s| n(s))
        .collect()
}

fn dynamic(kind: Kind, rate: f32) -> DynamicSensor {
    DynamicSensor::without_access(kind, 0, rate, Frame::IDENTITY, None, 0.).unwrap()
}

fn access(kind: BufferKind, name: &str) -> Filter {
    Filter::named(FilterKind::Access(kind), name).unwrap()
}

// The sensors of the C++ program up to the invalid graph, in a manager with
// `quirks`, with the unregistered sensor; the seeds read them back.
fn build(quirks: bool) -> (SensorManager, Sensor) {
    let rows = rows("2");
    let gps = Kind::Gps {
        reference: Vec3::new(-89.4, 43.07, 260.),
    };
    let mut m = SensorManager::new().unwrap();
    m.set_compiled_quirks(quirks);
    let mut g = dynamic(gps, 10.);
    assert_eq!(list(g.base()), expect(&rows, "0"));
    assert!(g
        .base_mut()
        .push_filter(access(BufferKind::Gps, "gps access")));
    assert_eq!(list(g.base()), expect(&rows, "1"));
    let mut a = dynamic(Kind::Accelerometer, 20.);
    assert!(a
        .base_mut()
        .push_filter(access(BufferKind::Accel, "acc access")));
    assert!(a
        .base_mut()
        .push_filter(access(BufferKind::Accel, "acc access")));
    assert_eq!(list(a.base()), expect(&rows, "2"));
    assert_eq!(m.add_sensor(ManagedSensor::Dynamic(Box::new(g))), Ok(0));
    assert_eq!(list(m.sensor(0).unwrap()), expect(&rows, "3"));
    assert_eq!(m.add_sensor(ManagedSensor::Dynamic(Box::new(a))), Ok(1));
    assert_eq!(list(m.sensor(1).unwrap()), expect(&rows, "4"));
    // A push after AddSensor is refused by the lock.
    let mut locked = m.sensor(1).unwrap().clone();
    assert!(!locked.push_filter(access(BufferKind::Accel, "acc access")));
    assert_eq!(list(&locked), expect(&rows, "5"));
    assert_eq!(
        m.add_sensor(ManagedSensor::Dynamic(Box::new(dynamic(
            Kind::Accelerometer,
            20.
        )))),
        Ok(2)
    );
    assert_eq!(list(m.sensor(2).unwrap()), expect(&rows, "6"));
    assert_eq!(m.num_sensors() as i128, expect(&rows, "7")[0]);
    let mut bad = dynamic(Kind::Accelerometer, 20.);
    assert!(bad
        .base_mut()
        .push_filter_front(access(BufferKind::Accel, "acc access")));
    assert_eq!(list(bad.base()), expect(&rows, "8"));
    let error = m
        .add_sensor(ManagedSensor::Dynamic(Box::new(bad)))
        .unwrap_err();
    assert!(
        matches!(&error, AddError::Graph(GraphError::NullBuffer { filter, .. }) if filter == "acc access")
    );
    assert!(
        error
            .to_string()
            .ends_with("cannot be supplied a null input buffer."),
        "{error}"
    );
    let after = expect(&rows, "9");
    assert_eq!(after[0], 1);
    if quirks {
        // The C++ keeps the refused sensor in the list, unlocked.
        assert_eq!(m.num_sensors() as i128, after[1]);
        assert_eq!(
            i128::from(m.sensor(3).unwrap().filter_list_locked()),
            after[2]
        );
        assert_eq!(list(m.sensor(3).unwrap()), expect(&rows, "10"));
    } else {
        assert_eq!(m.num_sensors(), 3);
        assert!(m.sensor(3).is_none());
    }
    let loose = dynamic(Kind::Accelerometer, 20.).base().clone();
    (m, loose)
}

#[test]
fn filter_lists_seeds_slots_and_setters() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let (default, _) = build(false);
    drop(default);
    let (manager, loose) = build(true);
    // Seeds: sensor by ordinal (the unregistered one by the sentinel).
    let sensor = |ordinal: u32| {
        if ordinal == UNASSIGNED_RNG_ID {
            loose.clone()
        } else {
            manager.sensor(ordinal as usize).unwrap().clone()
        }
    };
    let seeds = rows("3");
    assert_eq!(seeds.len(), 31);
    for r in &seeds[..30] {
        let [fixed, base, ordinal, filter, usage] =
            [1, 2, 3, 4, 5].map(|i| r[i].parse::<u32>().unwrap());
        if fixed == 1 {
            SensorManager::set_random_seed(base);
        } else {
            SensorManager::clear_random_seed();
        }
        assert_eq!(SensorManager::has_random_seed(), fixed == 1);
        let usage = RngUsage::from_u32(usage).unwrap();
        let got = match SensorManager::deterministic_seed(&sensor(ordinal), usage, filter) {
            Ok(Some(seed)) => i128::from(seed),
            Ok(None) => -1,
            Err(e) => code(&e),
        };
        assert_eq!(got, n(&r[6]), "{r:?}");
    }
    SensorManager::clear_random_seed();
    assert_eq!(
        i128::from(SensorManager::has_random_seed()),
        n(&seeds[30][1])
    );
    drop(manager);

    // Slots: the lowest free id. This process holds no other manager.
    let slots = rows("4");
    let ids = |r: &Vec<String>| r[2..].iter().map(|s| n(s) as u32).collect::<Vec<_>>();
    let main = SensorManager::new().unwrap();
    let a = SensorManager::new().unwrap();
    let b = SensorManager::new().unwrap();
    assert_eq!(
        vec![
            main.rng_manager_id(),
            a.rng_manager_id(),
            b.rng_manager_id()
        ],
        ids(&slots[0])
    );
    drop(a);
    let c = SensorManager::new().unwrap();
    assert_eq!(
        vec![
            main.rng_manager_id(),
            b.rng_manager_id(),
            c.rng_manager_id()
        ],
        ids(&slots[1])
    );
    drop(main);
    drop(b);
    let d = SensorManager::new().unwrap();
    assert_eq!(vec![c.rng_manager_id(), d.rng_manager_id()], ids(&slots[2]));
    drop((c, d));

    // Setters and getters.
    let mut m = SensorManager::new().unwrap();
    for r in rows("5") {
        let [call, argument, value] = [1, 2, 3].map(|i| n(&r[i]));
        match call {
            0 => {
                m.set_max_engines(argument as i32);
                assert_eq!(i128::from(m.max_engines()), value);
            }
            1 => {
                m.set_ray_recursions(argument as i32);
                assert_eq!(i128::from(m.ray_recursions()), value);
            }
            2 => assert_eq!(i128::from(m.max_engines()), value),
            3 => assert_eq!(i128::from(m.ray_recursions()), value),
            4 => {
                m.set_verbose(argument == 1);
                assert_eq!(i128::from(m.verbose()), value);
            }
            _ => assert_eq!(m.device_list().len() as i128, value),
        }
    }
}

fn camera(rate: f32, window: f32) -> ManagedSensor {
    let mut base = Sensor::new(0, rate, Frame::IDENTITY, 0.).unwrap();
    assert!(base.set_collection_window(window));
    ManagedSensor::Rendered(RenderedSensor::new(SensorClass::Camera, base).unwrap())
}

#[test]
fn engines_and_launches_of_rendered_sensors() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let groups = rows("6");
    let schedule = rows("7");
    let mut cases = 0;
    for case in 0..4 {
        let group: Vec<_> = groups.iter().filter(|r| r[1] == case.to_string()).collect();
        let mut m = SensorManager::new().unwrap();
        let max = n(&group[0][2]) as i32;
        let count = n(&group[0][3]) as usize;
        let devices: Vec<u32> = group[0][4..4 + count].iter().map(|s| n(s) as u32).collect();
        assert!(m.set_max_engines(max) && m.set_device_list(&devices));
        for r in &group {
            let rate: f32 = r[4 + count].parse().unwrap();
            let index = m
                .add_sensor(camera(rate, if case == 3 { 0.05 } else { 0. }))
                .unwrap();
            let engine = m.rendered_sensor(index).unwrap().engine();
            let v = &r[5 + count..];
            assert_eq!(engine as i128, n(&v[0]), "{r:?}");
            assert_eq!(m.num_engines() as i128, n(&v[1]));
            assert_eq!(i128::from(m.engine(engine).unwrap().device), n(&v[2]));
            cases += 1;
        }
        if case != 3 {
            continue;
        }
        // Rows in engine order: sensor `i` of each engine.
        let order: Vec<usize> = (0..m.num_engines())
            .flat_map(|e| m.engine(e).unwrap().sensors.clone())
            .collect();
        for step in 0..=40 {
            let at: Vec<_> = schedule
                .iter()
                .filter(|r| r[1] == step.to_string())
                .collect();
            let time: f64 = at[0][2].parse().unwrap();
            let launches = m.update(time, Vec3::ZERO, &[]).unwrap();
            for (r, &s) in at.iter().zip(&order) {
                let sensor = m.rendered_sensor(s).unwrap();
                assert_eq!(i128::from(sensor.base().num_launches()), n(&r[4]), "{r:?}");
                let launched = launches.iter().find(|l| l.sensor == s);
                let started = sensor.exposure_start().is_some();
                assert_eq!(i128::from(launched.is_none() && started), n(&r[5]), "{r:?}");
                if let Some(l) = launched {
                    assert_eq!(
                        (l.end, l.time_stamp, l.launched),
                        (time, time as f32, sensor.base().num_launches())
                    );
                    assert!(l.start <= l.end && l.end - l.start <= 0.05 + 0.0125 + 1e-12);
                }
            }
        }
    }
    assert_eq!(cases, 17);
}

#[test]
fn dynamic_sensors_launch_through_update() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let mut m = SensorManager::new().unwrap();
    let mut a = DynamicSensor::new(Kind::Accelerometer, 0, 30., Frame::IDENTITY, None, 0.).unwrap();
    assert!(a.set_collection_window(0.01));
    let index = m.add_sensor(ManagedSensor::Dynamic(Box::new(a))).unwrap();
    let bodies = [Body::new(1., Vec3::ZERO).unwrap()];
    let rows = rows("8");
    assert_eq!(rows.len(), 20);
    for r in rows {
        let time: f64 = r[2].parse().unwrap();
        assert!(m
            .update(time, Vec3::new(0., 0., -9.81), &bodies)
            .unwrap()
            .is_empty());
        assert_eq!(
            i128::from(m.sensor(index).unwrap().num_launches()),
            n(&r[3]),
            "{r:?}"
        );
    }
}

#[test]
fn rejections_keep_the_state() {
    let _guard = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let mut m = SensorManager::new().unwrap();
    assert!(!m.set_max_engines(0) && !m.set_max_engines(1000) && m.max_engines() == 1);
    assert!(!m.set_ray_recursions(-1) && m.ray_recursions() == 9);
    assert!(!m.set_device_list(&[]) && m.device_list() == [0]);
    assert!(!m.set_device_list(&vec![1; 1025]) && m.device_list() == [0]);
    assert!(m.set_device_list(&vec![1; 1024]));
    // A grayscale filter on a GPS: wrong buffer; on a lidar: wrong sensor.
    let mut g = dynamic(
        Kind::Gps {
            reference: Vec3::ZERO,
        },
        10.,
    );
    assert!(g.base_mut().push_filter(Filter::new(FilterKind::Grayscale)));
    let e = m
        .add_sensor(ManagedSensor::Dynamic(Box::new(g)))
        .unwrap_err();
    assert!(
        matches!(e, AddError::Graph(GraphError::BufferTypeMismatch { .. })),
        "{e}"
    );
    let mut lidar = Sensor::new(0, 10., Frame::IDENTITY, 0.).unwrap();
    assert!(lidar.push_filter(Filter::new(FilterKind::ImageResize)));
    let e = m
        .add_sensor(ManagedSensor::Rendered(
            RenderedSensor::new(SensorClass::Lidar, lidar).unwrap(),
        ))
        .unwrap_err();
    assert!(
        e.to_string()
            .ends_with("was applied to incompatible sensor type."),
        "{e}"
    );
    assert!(matches!(
        e,
        AddError::Graph(GraphError::SensorTypeMismatch { .. })
    ));
    // An update filter twice, and on the wrong class.
    let mut twice = dynamic(Kind::Gyroscope, 10.);
    assert!(twice
        .base_mut()
        .push_filter(Filter::new(FilterKind::GyroscopeUpdate)));
    let e = m
        .add_sensor(ManagedSensor::Dynamic(Box::new(twice)))
        .unwrap_err();
    assert_eq!(
        e.to_string(),
        "Gyroscope update filter must be applied first in filter graph"
    );
    let mut cam = Sensor::new(0, 10., Frame::IDENTITY, 0.).unwrap();
    assert!(cam.push_filter(Filter::new(FilterKind::TachometerUpdate)));
    let e = m
        .add_sensor(ManagedSensor::Rendered(
            RenderedSensor::new(SensorClass::Camera, cam).unwrap(),
        ))
        .unwrap_err();
    assert_eq!(
        e.to_string(),
        "Tachometer update filter must be applied first in filter graph"
    );
    assert!(RenderedSensor::new(
        SensorClass::Gps,
        Sensor::new(0, 1., Frame::IDENTITY, 0.).unwrap()
    )
    .is_none());
    assert_eq!(m.num_sensors(), 0);
    assert_eq!(m.num_engines(), 0);
    // No buffer without an access filter.
    let i = m
        .add_sensor(ManagedSensor::Dynamic(Box::new(dynamic(
            Kind::Gyroscope,
            10.,
        ))))
        .unwrap();
    assert!(m.most_recent_buffer(i, 0.).is_none());
    assert_eq!(m.sensor(i).unwrap().access_filter(BufferKind::Gyro).unwrap_err(),
        "Cannot return device buffer: Filter List does not contain an entry of type ChFilterGyroAccess");
    // Unregistered streams and undeclared purposes.
    let s = Sensor::new(0, 1., Frame::IDENTITY, 0.).unwrap();
    assert!(matches!(
        SensorManager::deterministic_seed(&s, RngUsage::LidarNoiseXyzi, 0),
        Err(RngError::NoIdentity(_))
    ));
    assert_eq!(RngUsage::from_u32(15), None);
    assert_eq!(RngUsage::from_u32(14), Some(RngUsage::Count));
}

#[test]
fn sensor_state_and_names() {
    use chrono_rs::math::Quat;
    let mut s = Sensor::new(3, 20., Frame::IDENTITY, 0.).unwrap();
    assert_eq!(s.parent(), 3);
    assert!(s.set_name("front camera") && s.name() == "front camera");
    assert!(!s.set_name(&"x".repeat(4097)) && !s.set_name("a\0b") && s.name() == "front camera");
    assert!(s.set_update_rate(10.) && s.update_rate() == 10.);
    assert!(!s.set_update_rate(0.) && !s.set_update_rate(f32::INFINITY) && s.update_rate() == 10.);
    assert!(s.set_lag(-1.) && s.lag() == 0.);
    assert!(s.set_lag(0.25) && !s.set_lag(f32::NAN) && s.lag() == 0.25);
    assert!(s.set_collection_window(1.) && s.collection_window() == 0.1);
    assert!(!s.set_collection_window(f32::NAN) && s.collection_window() == 0.1);
    let pose = Frame::new(Vec3::new(1., 2., 3.), Quat::new(0., 1., 0., 0.));
    assert!(s.set_offset_pose(pose) && s.offset_pose() == pose);
    assert!(
        !s.set_offset_pose(Frame {
            position: Vec3::ZERO,
            rotation: Quat::new(2., 0., 0., 0.)
        }) && s.offset_pose() == pose
    );
    s.increment_num_launches();
    assert_eq!(s.num_launches(), 1);
    // Launch count of a sensor made inside a running system: trunc(time rate).
    assert_eq!(
        Sensor::new(0, 30., Frame::IDENTITY, 0.25)
            .unwrap()
            .num_launches(),
        7
    );
    assert!(Sensor::new(0, 30., Frame::IDENTITY, -1.).is_none());
    s.lock_filter_list();
    assert!(s.filter_list_locked() && !s.push_filter_front(Filter::new(FilterKind::Save)));
    assert_eq!(s.rng_sensor_ordinal(), UNASSIGNED_RNG_ID);
    // The access names of ChSensor.h; Half4 has none, Float4 a name but no access filter.
    let names: Vec<_> = BufferKind::ALL.iter().map(|b| b.access_name()).collect();
    assert_eq!(names[1], Some("ChFilterRGBA8Access"));
    assert_eq!(names[4], None);
    assert_eq!(names.iter().flatten().count(), 17);
    assert!(!BufferKind::Float4.has_access_filter() && BufferKind::Xyzi.has_access_filter());
    let expected = "R8 RGBA8 RGBA16 RGBDHalf4 - Semantic Depth Float4 Normal DI XYZI Radar RadarXYZ Accel Gyro Magnet GPS Tachometer";
    for (name, kind) in names.iter().zip(expected.split(' ')) {
        assert_eq!(
            *name,
            (kind != "-")
                .then(|| format!("ChFilter{kind}Access"))
                .as_deref()
        );
    }
    // Default names of the filter constructors.
    assert_eq!(
        Filter::new(FilterKind::Access(BufferKind::R8)).name(),
        "CopyToFilter"
    );
    assert_eq!(
        FilterKind::PhysCameraExpsrToDv.default_name(),
        "Vignetting Filter in Phys Camera"
    );
    assert_eq!(
        Filter::named(FilterKind::Grayscale, "").unwrap().name(),
        "Grayscale"
    );
    assert!(Filter::named(FilterKind::Grayscale, &"g".repeat(4097)).is_none());
}

/// The values of RngUsage, the field widths of the stream key and the flags
/// and members of the manager.
#[test]
fn usages_bits_and_flags() {
    use chrono_rs::sensor::RngUsage;
    let all = [
        RngUsage::Unknown,
        RngUsage::CameraNoiseConstNormal,
        RngUsage::CameraNoisePixDep,
        RngUsage::LidarNoiseXyzi,
        RngUsage::PhysCameraShotNoise,
        RngUsage::OptixCameraRaygen,
        RngUsage::OptixPhysCameraRaygen,
        RngUsage::OptixSegmentationRaygen,
        RngUsage::OptixDepthRaygen,
        RngUsage::OptixNormalRaygen,
        RngUsage::VulkanCameraRaygen,
        RngUsage::VulkanPhysCameraRaygen,
        RngUsage::MetalCameraRaygen,
        RngUsage::MetalPhysCameraRaygen,
        RngUsage::Count,
    ];
    for (i, &u) in all.iter().enumerate() {
        assert_eq!(u as u32, i as u32);
        assert_eq!(RngUsage::from_u32(i as u32), Some(u));
    }
    assert_eq!(RngUsage::from_u32(15), None);
    assert_eq!(
        (
            RNG_USAGE_BITS,
            RNG_FILTER_BITS,
            RNG_SENSOR_BITS,
            RNG_MANAGER_BITS
        ),
        (5, 8, 20, 31)
    );
    assert_eq!(
        RNG_USAGE_BITS + RNG_FILTER_BITS + RNG_SENSOR_BITS + RNG_MANAGER_BITS,
        64
    );
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    let mut m = SensorManager::new().unwrap();
    assert!(!m.debug());
    m.set_debug(true);
    assert!(m.debug());
    assert!(m.dynamic_sensor(0).is_none());
    assert_eq!(
        m.add_sensor(ManagedSensor::Dynamic(Box::new(dynamic(
            Kind::Gyroscope,
            10.
        )))),
        Ok(0)
    );
    assert_eq!(m.dynamic_sensor(0).map(|s| s.kind()), Some(Kind::Gyroscope));
}
