//! The chrono_ros handler messages against the chrono_ros core codec (C++, no
//! ROS), the CDR codec and builder, the subscribing handlers, and handlers
//! publishing through a net::Node.
use chrono_rs::math::Vec3;
use chrono_rs::net::{Config, Event, LocalHub, Qos, Runner};
use chrono_rs::ros::*;
use std::collections::BTreeMap;
use std::time::Duration;

const HEX: &str = include_str!("ros-handlers.hex");
const CSV: &str = include_str!("ros-handlers.csv");

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn cpp() -> BTreeMap<String, Vec<String>> {
    let mut out: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for line in HEX.lines() {
        let (name, bytes) = line.split_once(' ').unwrap();
        out.entry(name.to_owned())
            .or_default()
            .push(bytes.to_owned());
    }
    out
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3 { x, y, z }
}

fn bytes_of(p: &Publication) -> String {
    hex(&p.bytes)
}

/// Every message that the Rust handlers write, by case name, in order.
fn rust() -> BTreeMap<String, Vec<String>> {
    let mut out: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut put =
        |name: &str, p: &Publication| out.entry(name.to_owned()).or_default().push(bytes_of(p));

    let mut clock = ClockHandler::new(0., "/clock").unwrap();
    put(
        "clock",
        &clock.advance(12.345678901, 0.01).unwrap().unwrap(),
    );

    let mut body = BodyHandler::new(0., "chassis", "~").unwrap();
    let state = BodyState {
        position: [1.5, -2.25, 0.75],
        rotation: [0.5, 0.5, -0.5, 0.5],
        linear_velocity: [0.1, 0.2, 0.3],
        angular_velocity: [-0.4, 0.5, -0.6],
        linear_acceleration: [7., 8., 9.],
        angular_acceleration: [-1., -2., -3.],
    };
    let pubs = body.advance(3.25, 0.01, &state).unwrap();
    for (name, p) in ["body_pose", "body_twist", "body_accel"]
        .into_iter()
        .zip(&pubs)
    {
        put(name, p);
    }

    let mut tf = TfHandler::new(0.).unwrap();
    let transforms = [
        Transform {
            parent_frame: "base".into(),
            child_frame: "wheel_fl".into(),
            translation: [0.1, 0.2, 0.3],
            rotation: [1., 0., 0., 0.],
        },
        Transform {
            parent_frame: "base".into(),
            child_frame: "lidar".into(),
            translation: [1., 0., 2.],
            rotation: [0.5, -0.5, 0.5, -0.5],
        },
    ];
    put("tf", &tf.advance(3.25, 0.01, &transforms).unwrap().unwrap());

    let samples = [
        (
            "accelerometer",
            Axis3::Acceleration,
            [(0.1, -9.81, 0.3), (0.2, -9.7, 0.35), (0.05, -9.9, 0.2)],
        ),
        (
            "gyroscope",
            Axis3::AngularVelocity,
            [
                (0.01, 0.02, -0.03),
                (0.015, -0.02, 0.04),
                (-0.01, 0.0, 0.05),
            ],
        ),
        (
            "magnetometer",
            Axis3::MagneticField,
            [(0.305, -0.2, 0.0), (0.205, -0.1, 0.1), (0.2, -0.13, 0.39)],
        ),
    ];
    for (name, axis, values) in samples {
        let mut h = SensorHandler::new(axis, 0., "imu_link", "/sensor").unwrap();
        for (k, (x, y, z)) in values.into_iter().enumerate() {
            let p = h
                .advance(1.0 + 0.1 * k as f64, 0.1, Some(v(x, y, z)))
                .unwrap()
                .unwrap();
            put(name, &p);
        }
    }

    let mut gps = GpsHandler::new(0., "gps", "/gps", v(-89.4, 43.07, 260.0)).unwrap();
    let fixes = [
        (43.0701, -89.3999, 261.5, 0.5),
        (43.0702, -89.3998, 262.0, 0.6),
        (43.0699, -89.4002, 261.0, 0.7),
    ];
    for (latitude, longitude, altitude, time) in fixes {
        let fix = GpsFix {
            latitude,
            longitude,
            altitude,
            time,
        };
        put("gps", &gps.advance(0.1, 0.1, Some(fix)).unwrap().unwrap());
    }

    let mut camera = CameraHandler::new(0., "camera", "/camera", 2, 2).unwrap();
    let pixels: Vec<u8> = (0..16u32).map(|i| (i * 17) as u8).collect();
    put(
        "camera",
        &camera.advance(2.5, 0.1, Some(&pixels), 1).unwrap().unwrap(),
    );

    let mut cloud = LidarHandler::new(
        LidarMessage::PointCloud2,
        0.,
        10.,
        "lidar",
        "/cloud",
        2,
        1,
        1.5707964,
        25.,
    )
    .unwrap();
    let xyzi = [1.0f32, 2.0, 3.0, 0.5, -1.5, 0.25, 8.0, 1.0];
    put(
        "lidar_cloud",
        &cloud
            .advance_cloud(2.5, 0.1, Some(&xyzi), 1)
            .unwrap()
            .unwrap(),
    );

    let mut scan = LidarHandler::new(
        LidarMessage::LaserScan,
        0.,
        10.,
        "lidar",
        "/scan",
        4,
        1,
        1.5707964,
        25.,
    )
    .unwrap();
    let ranges = [1.0f32, 2.5, 3.25, 25.0];
    let intensities = [0.1f32, 0.2, 0.3, 0.4];
    put(
        "lidar_scan",
        &scan
            .advance_scan(2.5, 0.1, Some((&ranges, &intensities)), 1)
            .unwrap()
            .unwrap(),
    );

    let mut model = RobotModelHandler::new(
        "<robot name=\"r\"><link name=\"a\"/></robot>",
        "/robot_description",
    );
    put("robot_model", &model.advance().unwrap().unwrap());

    let publication = |bytes| Publication {
        topic: String::new(),
        type_name: "",
        qos: Qos::DEFAULT,
        bytes,
    };
    put(
        "driver_inputs",
        &publication(driver_inputs_message(0.25, 0.5, 0.125).unwrap()),
    );
    let mut full = MessageBuilder::standard(DRIVER_INPUTS).unwrap();
    full.set_i64("header.stamp.sec", 7).unwrap();
    full.set_u64("header.stamp.nanosec", 250_000_000).unwrap();
    full.set_string("header.frame_id", "wheel").unwrap();
    for (path, value) in [
        ("steering", -0.75),
        ("throttle", 1.),
        ("braking", 0.0625),
        ("clutch", 0.375),
    ] {
        full.set_f64(path, value).unwrap();
    }
    put("driver_inputs_full", &publication(full.encode().unwrap()));
    put(
        "viper",
        &publication(viper_message(&[(0.1, 2), (-0.2, 4)], 0.3, (1.5, 1), (2.5, 4)).unwrap()),
    );
    out
}

#[test]
fn handler_messages_equal_the_cpp_codec_bytes() {
    let (c, r) = (cpp(), rust());
    assert_eq!(c.keys().collect::<Vec<_>>(), r.keys().collect::<Vec<_>>());
    for (name, expected) in &c {
        assert_eq!(&r[name], expected, "{name}");
    }
    let rows = CSV.lines().count();
    assert_eq!(rows, c.values().map(Vec::len).sum::<usize>());
    // The csv records the size of every message.
    for line in CSV.lines() {
        let f: Vec<&str> = line.split(',').collect();
        let bytes = &c[f[0]][f[1].parse::<usize>().unwrap()];
        assert_eq!(bytes.len() / 2, f[2].parse::<usize>().unwrap(), "{line}");
    }
}

#[test]
fn sensor_frames_keep_acquisition_time_and_use_acquired_shape() {
    let schema = Schema::standard();
    let mut camera = CameraHandler::new(0., "camera", "/camera", 640, 480).unwrap();
    for (time, acquired, width, height) in [
        (1.10, 1., 640, 480),
        (1.11, 1., 640, 480),
        (1.25, 1.25, 320, 240),
    ] {
        let dimensions = (width != 640).then_some((width, height));
        let pixels: Vec<u8> = (0..width * height)
            .flat_map(|i| [(i % width) as u8, (i / width) as u8, (i >> 16) as u8, 255])
            .collect();
        let frame = camera
            .advance_frame(time, 0.01, Some(&pixels), 1, acquired, dimensions)
            .unwrap()
            .unwrap();
        let image = schema.decode(&frame.type_name, &frame.bytes).unwrap();
        assert_eq!(image.i64("header.stamp.sec"), Some(1));
        assert_eq!(
            image.u64("header.stamp.nanosec"),
            Some(if width == 640 { 0 } else { 250_000_000 })
        );
        assert_eq!(image.u64("width"), Some(width.into()));
        assert_eq!(image.u64("height"), Some(height.into()));
        assert_eq!(image.u64("step"), Some((4 * width).into()));
        assert_eq!(image.blob("data").unwrap(), pixels);
    }

    let mut cloud = LidarHandler::new(
        LidarMessage::PointCloud2,
        0.,
        10.,
        "lidar",
        "/cloud",
        2,
        2,
        1.,
        25.,
    )
    .unwrap();
    let points: Vec<f32> = (1..=32).map(|i| i as f32).collect();
    assert!(cloud
        .advance_cloud_frame(1., 0., None, 1, 0., true)
        .unwrap()
        .is_none());
    for n in [8, 4, 2, 0] {
        let data = &points[..4 * n];
        let frame = cloud
            .advance_cloud_frame(1.1, 0.01, Some(data), 1, 1., true)
            .unwrap()
            .unwrap();
        let msg = schema.decode(&frame.type_name, &frame.bytes).unwrap();
        assert_eq!(msg.i64("header.stamp.sec"), Some(1));
        assert_eq!(msg.u64("header.stamp.nanosec"), Some(0));
        assert_eq!(msg.u64("width"), Some(n as u64));
        assert_eq!(msg.u64("height"), Some(1));
        assert_eq!(msg.u64("point_step"), Some(16));
        assert_eq!(msg.u64("row_step"), Some(16 * n as u64));
        assert_eq!(
            msg.blob("data").unwrap(),
            data.iter()
                .flat_map(|v| v.to_le_bytes())
                .collect::<Vec<_>>()
        );
    }
    assert!(cloud
        .advance_cloud_frame(1.1, 0., Some(&points[..3]), 1, 0., true)
        .is_err());
    assert!(cloud
        .advance_cloud_frame(1.1, 0., Some(&[0.; 36]), 1, 0., true)
        .is_err());
    let organized = cloud
        .advance_cloud(1., 0., Some(&points[..16]), 1)
        .unwrap()
        .unwrap();
    let msg = schema
        .decode(&organized.type_name, &organized.bytes)
        .unwrap();
    assert_eq!((msg.u64("width"), msg.u64("height")), (Some(2), Some(2)));

    let mut scan = LidarHandler::new(
        LidarMessage::LaserScan,
        0.,
        10.,
        "lidar",
        "/scan",
        2,
        1,
        1.,
        25.,
    )
    .unwrap();
    for time in [1.10, 1.11] {
        let frame = scan
            .advance_scan_frame(time, 0.01, Some((&[1., 2.], &[0.1, 0.2])), 1, 1., 0.0625)
            .unwrap()
            .unwrap();
        let msg = schema.decode(&frame.type_name, &frame.bytes).unwrap();
        assert_eq!(msg.i64("header.stamp.sec"), Some(0));
        assert_eq!(msg.u64("header.stamp.nanosec"), Some(937_500_000));
    }
}

#[test]
fn cpp_messages_decode_to_the_set_values() {
    let schema = Schema::standard();
    let c = cpp();
    let from = |case: &str, type_name: &str, i: usize| {
        let bytes: Vec<u8> = (0..c[case][i].len())
            .step_by(2)
            .map(|k| u8::from_str_radix(&c[case][i][k..k + 2], 16).unwrap())
            .collect();
        schema.decode(type_name, &bytes).unwrap()
    };
    let clock = from("clock", "rosgraph_msgs/msg/Clock", 0);
    assert_eq!(
        (clock.i64("clock.sec"), clock.u64("clock.nanosec")),
        (Some(12), Some(345_678_901))
    );
    let pose = from("body_pose", "geometry_msgs/msg/PoseStamped", 0);
    assert_eq!(pose.string("header.frame_id"), Some("world"));
    assert_eq!(pose.f64("pose.orientation.w"), Some(0.5));
    assert_eq!(pose.f64("pose.position.y"), Some(-2.25));
    let tf = from("tf", "tf2_msgs/msg/TFMessage", 0);
    assert_eq!(tf.count("transforms"), Some(2));
    assert_eq!(
        tf.message("transforms", 1)
            .unwrap()
            .string("child_frame_id"),
        Some("lidar")
    );
    assert_eq!(
        tf.message("transforms", 1)
            .unwrap()
            .f64("transform.rotation.x"),
        Some(-0.5)
    );
    assert!(tf.message("transforms", 2).is_none());
    let image = from("camera", "sensor_msgs/msg/Image", 0);
    assert_eq!(image.string("encoding"), Some("rgba8"));
    assert_eq!(image.u64("step"), Some(8));
    assert_eq!(image.blob("data").unwrap().len(), 16);
    let cloud = from("lidar_cloud", "sensor_msgs/msg/PointCloud2", 0);
    assert_eq!(cloud.count("fields"), Some(4));
    assert_eq!(
        cloud.message("fields", 3).unwrap().string("name"),
        Some("intensity")
    );
    assert_eq!(cloud.bool("is_dense"), Some(true));
    let gps = from("gps", "sensor_msgs/msg/NavSatFix", 2);
    assert_eq!(gps.u64("position_covariance_type"), Some(1));
    assert_eq!(gps.count("position_covariance"), Some(9));
    // Truncated input never decodes.
    let bytes: Vec<u8> = (0..c["tf"][0].len())
        .step_by(2)
        .map(|k| u8::from_str_radix(&c["tf"][0][k..k + 2], 16).unwrap())
        .collect();
    for cut in 0..bytes.len() {
        assert!(
            schema
                .decode("tf2_msgs/msg/TFMessage", &bytes[..cut])
                .is_err(),
            "{cut}"
        );
    }
}

#[test]
fn subscribing_handlers_read_the_cpp_messages() {
    let c = cpp();
    let get = |case: &str| -> Vec<u8> {
        (0..c[case][0].len())
            .step_by(2)
            .map(|k| u8::from_str_radix(&c[case][0][k..k + 2], 16).unwrap())
            .collect()
    };
    let mut driver = DriverInputsHandler::new(0., "/driver").unwrap();
    assert_eq!(driver.advance(0., 0.1).unwrap(), Some([0., 0., 0.]));
    driver.receive(&get("driver_inputs")).unwrap();
    assert_eq!(driver.advance(0.1, 0.1).unwrap(), Some([0.25, 0.5, 0.125]));
    // Every DriverInputs field (the bytes are compared in the test above).
    let full = get("driver_inputs_full");
    let decoded = Schema::standard().decode(DRIVER_INPUTS, &full).unwrap();
    assert_eq!(decoded.string("header.frame_id"), Some("wheel"));
    assert_eq!(decoded.f64("clutch"), Some(0.375));
    let mut wide = DriverInputsHandler::new(0., "/driver").unwrap();
    wide.receive(&full).unwrap();
    assert_eq!(wide.advance(0., 0.1).unwrap(), Some([-0.75, 1., 0.0625]));
    // A message that is not a DriverInputs changes nothing.
    assert!(driver.receive(&get("clock")).is_err());
    assert!(driver.receive(&[1, 2, 3]).is_err());
    assert_eq!(driver.advance(0.2, 0.1).unwrap(), Some([0.25, 0.5, 0.125]));
    // The rate clock: 10 Hz at 40 ms steps.
    let mut slow = DriverInputsHandler::new(10., "/driver").unwrap();
    let due: Vec<bool> = (0..8)
        .map(|i| slow.advance(i as f64 * 0.04, 0.04).unwrap().is_some())
        .collect();
    assert_eq!(due, [false, false, true, false, false, true, false, true]);

    let mut viper = ViperHandler::new(0., "/viper").unwrap();
    viper.receive(&get("viper")).unwrap();
    let actions = viper.advance(0., 0.1).unwrap().unwrap();
    assert_eq!(actions.steering, vec![(0.1, Some(2)), (-0.2, None)]);
    assert_eq!(actions.lifting, 0.3);
    assert_eq!(actions.stall_torque, vec![(1.5, 1)]);
    assert_eq!(
        actions.no_load_speed,
        vec![(2.5, 0), (2.5, 1), (2.5, 2), (2.5, 3)]
    );
    // CDR carries no type: the 52 bytes of a DriverInputs (header, four
    // doubles) also form a valid ViperDCMotorControl. A truncated one does not.
    let inputs = get("driver_inputs");
    assert!(viper.receive(&inputs[..inputs.len() - 9]).is_err());
    // With a stamp of 7 s, the first word reads as seven steering commands,
    // more than ViperDriver holds: that DriverInputs is refused.
    assert!(viper.receive(&get("driver_inputs_full")).is_err());
    // ViperDriver holds at most four steering commands.
    let four = [(0.1, 0u8), (0.2, 1), (0.3, 2), (0.4, 3)];
    assert!(viper_message(&four, 0.5, (1., 0), (2., 1)).is_ok());
    let five = [(0.1, 0u8), (0.2, 1), (0.3, 2), (0.4, 3), (0.5, 4)];
    assert!(viper_message(&five, 0.5, (1., 0), (2., 1)).is_err());
    // Five commands on the wire: the count is checked before the items.
    let mut over = vec![0, 1, 0, 0, 5, 0, 0, 0];
    over.extend(std::iter::repeat_n(0u8, 5 * 16 + 48));
    assert!(viper.receive(&over).is_err());
    assert_eq!(viper.advance(0.1, 0.1).unwrap().unwrap(), actions);
}

#[test]
fn handlers_follow_the_rules_of_the_cpp_classes() {
    // Rate: ChROSHandler::Advance emits at most once and keeps the remainder.
    let mut clock = ClockHandler::new(2., "/clock").unwrap();
    let due: Vec<bool> = (0..6)
        .map(|i| clock.advance(i as f64 * 0.25, 0.25).unwrap().is_some())
        .collect();
    assert_eq!(due, [false, true, false, true, false, true]);
    // A late step emits once and the extra time stays: the clock never skips a tick.
    let mut late = ClockHandler::new(2., "/clock").unwrap();
    for i in 0..4 {
        assert!(late.advance(f64::from(i), 0.75).unwrap().is_some());
    }
    assert!(late.advance(4., 0.).unwrap().is_some());
    assert_eq!(
        ClockHandler::new(-1., "/c").err(),
        Some(HandlerError::Config)
    );
    assert_eq!(
        clock.advance(f64::NAN, 0.01).err(),
        Some(HandlerError::InvalidTime)
    );
    assert_eq!(
        clock.advance(-1., 0.01).err(),
        Some(HandlerError::InvalidTime)
    );
    assert_eq!(
        clock.advance(1., -0.01).err(),
        Some(HandlerError::InvalidTime)
    );
    assert_eq!(
        BodyHandler::new(0., "", "~").err(),
        Some(HandlerError::Config)
    );

    // Quality of service.
    let mut clock = ClockHandler::new(0., "/clock").unwrap();
    assert_eq!(clock.advance(1., 0.1).unwrap().unwrap().qos, Qos::CLOCK);
    let mut model = RobotModelHandler::new("<robot/>", "/robot_description");
    let first = model.advance().unwrap().unwrap();
    assert_eq!(
        (first.qos, first.type_name),
        (Qos::LATCHED, "std_msgs/msg/String")
    );
    assert!(model.advance().unwrap().is_none());
    let mut camera = CameraHandler::new(0., "camera", "/camera", 2, 2).unwrap();
    let pixels = [0u8; 16];
    assert_eq!(
        camera
            .advance(1., 0.1, Some(&pixels), 1)
            .unwrap()
            .unwrap()
            .qos,
        Qos::SENSOR_DATA
    );
    // No subscriber, no data yet, or data of the wrong size.
    assert!(camera.advance(1., 0.1, Some(&pixels), 0).unwrap().is_none());
    assert!(camera.advance(1., 0.1, None, 1).unwrap().is_none());
    assert_eq!(
        camera.advance(1., 0.1, Some(&pixels[..15]), 1).err(),
        Some(HandlerError::InvalidSample)
    );
    // A sensor that has no sample yet counts the tick and publishes nothing.
    let mut accel = SensorHandler::new(Axis3::Acceleration, 0., "a", "/a").unwrap();
    assert!(accel.advance(1., 0.1, None).unwrap().is_none());
    assert_eq!(accel.tick_count(), 1);
    assert_eq!(
        accel.advance(1., 0.1, Some(v(f64::NAN, 0., 0.))).err(),
        Some(HandlerError::InvalidSample)
    );
    assert_eq!(accel.tick_count(), 1);
    let p = accel
        .advance(1., 0.1, Some(v(1., 2., 3.)))
        .unwrap()
        .unwrap();
    assert_eq!(accel.latest().0, v(1., 2., 3.));
    assert_eq!(p.type_name, "sensor_msgs/msg/Imu");
    // The GPS stamp is the time of the fix, not the simulation time.
    let mut gps = GpsHandler::new(0., "gps", "/gps", v(0., 0., 0.)).unwrap();
    let fix = GpsFix {
        latitude: 1.,
        longitude: 2.,
        altitude: 3.,
        time: 7.5,
    };
    let p = gps.advance(100., 0.1, Some(fix)).unwrap().unwrap();
    let m = Schema::standard().decode(p.type_name, &p.bytes).unwrap();
    assert_eq!(m.i64("header.stamp.sec"), Some(7));
    assert_eq!(m.i64("header.stamp.nanosec"), Some(500_000_000));
    // A lidar publishes the message type that it was made for.
    let mut scan =
        LidarHandler::new(LidarMessage::LaserScan, 0., 10., "l", "/s", 2, 1, 1., 10.).unwrap();
    assert_eq!(
        scan.advance_cloud(1., 0.1, None, 1).err(),
        Some(HandlerError::Config)
    );
    let row = ([1.0f32, 2.0], [0.0f32, 1.0]);
    assert!(scan
        .advance_scan(1., 0.1, Some((&row.0, &row.1)), 1)
        .unwrap()
        .is_some());
    assert!(scan
        .advance_scan(1., 0.1, Some((&row.0[..1], &row.1)), 1)
        .is_err());
}

#[test]
fn the_builder_checks_paths_kinds_ranges_and_strings() {
    let mut m = MessageBuilder::standard("sensor_msgs/msg/NavSatFix").unwrap();
    assert!(matches!(
        m.set_f64("nothing", 1.),
        Err(FieldError::UnknownField(_))
    ));
    assert!(matches!(
        m.set_f64("header.nothing", 1.),
        Err(FieldError::UnknownField(_))
    ));
    assert!(matches!(
        m.set_f64("latitude.x", 1.),
        Err(FieldError::Mismatch(_))
    ));
    assert!(matches!(
        m.set_string("latitude", "x"),
        Err(FieldError::Mismatch(_))
    ));
    assert!(matches!(
        m.set_f64("position_covariance", 1.),
        Err(FieldError::Mismatch(_))
    ));
    assert!(matches!(
        m.set_u64("status.service", 70_000),
        Err(FieldError::Range(_))
    ));
    assert!(matches!(
        m.set_i64("status.status", 200),
        Err(FieldError::Range(_))
    ));
    assert!(matches!(
        m.set_f64("status.status", 1.),
        Err(FieldError::Mismatch(_))
    ));
    assert!(matches!(
        m.set_f64_slice("position_covariance", &[0.; 8]),
        Err(FieldError::Range(_))
    ));
    assert!(matches!(
        m.set_time("header.stamp", -1.),
        Err(FieldError::Range(_))
    ));
    assert!(matches!(
        m.set_time("header.stamp", f64::INFINITY),
        Err(FieldError::Range(_))
    ));
    assert!(matches!(
        m.set_time("header.stamp", 3e9),
        Err(FieldError::Range(_))
    ));
    assert!(matches!(
        MessageBuilder::standard("no/such/Type"),
        Err(FieldError::UnknownType(_))
    ));
    m.set_string("header.frame_id", "a\0b").unwrap();
    assert_eq!(m.encode().err(), Some(FieldError::Cdr(CdrError::String)));
    m.set_string("header.frame_id", "fix").unwrap();
    // Unset fields encode as zero, empty and nothing.
    let bytes = m.encode().unwrap();
    let back = Schema::standard()
        .decode("sensor_msgs/msg/NavSatFix", &bytes)
        .unwrap();
    assert_eq!(back.f64("altitude"), Some(0.));
    assert_eq!(back.i64("status.status"), Some(0));
    assert_eq!(back.string("header.frame_id"), Some("fix"));
    // A sequence of messages and a bounded sequence.
    let mut tf = MessageBuilder::standard("tf2_msgs/msg/TFMessage").unwrap();
    assert!(tf.append("transforms.header").is_err());
    assert_eq!(
        Schema::standard()
            .decode("tf2_msgs/msg/TFMessage", &tf.encode().unwrap())
            .unwrap()
            .count("transforms"),
        Some(0)
    );
    let bounded =
        Schema::parse("type t/msg/B\n  uint8[<=2] a\n  string[] names\n  int32[2] fixed\n")
            .unwrap();
    let schema = std::sync::Arc::new(bounded);
    let mut b = MessageBuilder::new(&schema, "t/msg/B").unwrap();
    assert!(b.set_bytes("a", &[1, 2, 3]).is_err());
    b.set_bytes("a", &[1, 2]).unwrap();
    b.set_blob("fixed", &[1, 0, 0, 0, 2, 0, 0, 0], 2).unwrap();
    assert!(b.set_blob("fixed", &[1, 0, 0, 0], 1).is_err());
    let decoded = schema.decode("t/msg/B", &b.encode().unwrap()).unwrap();
    assert_eq!(decoded.blob("a"), Some(&[1u8, 2][..]));
    assert_eq!(decoded.blob("fixed").unwrap().len(), 8);
    // A count that the data cannot hold is refused before memory is reserved.
    let mut hostile = MessageBuilder::new(&schema, "t/msg/B")
        .unwrap()
        .encode()
        .unwrap();
    hostile[4] = 0xff;
    hostile[5] = 0xff;
    hostile[6] = 0xff;
    hostile[7] = 0x7f;
    assert!(schema.decode("t/msg/B", &hostile).is_err());
    // Schema text errors.
    assert!(Schema::parse("type a/msg/A\n  b/msg/Missing x\n").is_err());
    assert!(Schema::parse("type a/msg/A\n  int32 x\ntype a/msg/A\n  int32 y\n").is_err());
    assert!(Schema::parse("  int32 x\n").is_err());
    assert!(Schema::parse("type a/msg/A\n  int32[x] y\n").is_err());
}

#[test]
fn cdr_aligns_to_the_first_byte_after_the_header() {
    let mut w = CdrWriter::new();
    w.u8(1);
    w.u32(2);
    w.u8(3);
    w.f64(4.);
    w.string("ab").unwrap();
    assert_eq!(w.string("a\0").err(), Some(CdrError::String));
    let bytes = w.finish();
    assert_eq!(&bytes[..4], &[0, 1, 0, 0]);
    // 1, 3 padding, 4 for the u32, 1, 7 padding, 8 for the f64, 4 for the length and 3 text bytes.
    assert_eq!(bytes.len(), 4 + 1 + 3 + 4 + 1 + 7 + 8 + 4 + 3);
    let mut r = CdrReader::new(&bytes).unwrap();
    assert_eq!(
        (r.u8(), r.u32(), r.u8(), r.f64()),
        (Ok(1), Ok(2), Ok(3), Ok(4.))
    );
    assert_eq!(r.string().unwrap(), "ab");
    assert_eq!(r.remaining(), 0);
    assert_eq!(r.u8(), Err(CdrError::Short));
    assert_eq!(
        CdrReader::new(&[0, 0, 0, 0]).err(),
        Some(CdrError::Encapsulation)
    );
    assert_eq!(CdrReader::new(&[0, 1]).err(), Some(CdrError::Short));
    // A string must end with its NUL and contain no other.
    let mut bad = CdrWriter::new();
    bad.u32(3);
    bad.bytes(b"a\0b");
    assert_eq!(
        CdrReader::new(&bad.finish()).unwrap().string(),
        Err(CdrError::String)
    );
}

fn gather(runners: &mut [Runner<chrono_rs::net::LocalLink>; 2]) {
    for _ in 0..20 {
        for r in runners.iter_mut() {
            r.pump(Duration::ZERO).unwrap();
        }
    }
}

#[test]
fn handlers_publish_and_subscribe_through_a_node() {
    let hub = LocalHub::new(256);
    let mut runners = [0u32, 1]
        .map(|rank| Runner::new(hub.join(rank).unwrap(), Config::new(rank, vec![0, 1])).unwrap());
    gather(&mut runners);
    // The simulation side publishes the clock and a scan, and subscribes to driver inputs.
    runners[1].node.subscribe("/clock", 1).unwrap();
    runners[1].node.subscribe("/scan", 5).unwrap();
    runners[0].node.subscribe("/driver", 1).unwrap();
    gather(&mut runners);
    let mut clock = ClockHandler::new(0., "/clock").unwrap();
    let mut scan = LidarHandler::new(
        LidarMessage::LaserScan,
        0.,
        10.,
        "lidar",
        "/scan",
        2,
        1,
        1.,
        10.,
    )
    .unwrap();
    for step in 0..3 {
        let time = step as f64 * 0.1;
        let p = clock.advance(time, 0.1).unwrap().unwrap();
        assert_eq!(publish(&mut runners[0].node, &p).unwrap(), 1);
        let row = ([1.0f32 + step as f32, 2.0], [0.5f32, 0.25]);
        let p = scan
            .advance_scan(
                time,
                0.1,
                Some((&row.0, &row.1)),
                runners[0].node.subscriber_count("/scan"),
            )
            .unwrap()
            .unwrap();
        assert_eq!(publish(&mut runners[0].node, &p).unwrap(), 1);
    }
    // The remote side publishes driver inputs.
    let message = driver_inputs_message(-0.5, 1., 0.).unwrap();
    runners[1]
        .node
        .publish("/driver", DRIVER_INPUTS, Qos::DEFAULT, &message)
        .unwrap();
    gather(&mut runners);
    let mut clocks = 0;
    let mut scans = Vec::new();
    while let Some(Event::Topic(sample)) =
        std::iter::from_fn(|| runners[1].node.poll_event()).find(|e| matches!(e, Event::Topic(_)))
    {
        match sample.topic.as_str() {
            "/clock" => clocks += 1,
            "/scan" => scans.push(
                Schema::standard()
                    .decode(&sample.type_name, &sample.bytes)
                    .unwrap()
                    .count("ranges"),
            ),
            other => panic!("{other}"),
        }
    }
    // Depth 1 keeps the last clock. Depth 5 keeps all three scans.
    assert_eq!((clocks, scans.len()), (1, 3));
    assert!(scans.iter().all(|n| *n == Some(2)));
    let mut driver = DriverInputsHandler::new(0., "/driver").unwrap();
    let sample = std::iter::from_fn(|| runners[0].node.poll_event())
        .find_map(|e| match e {
            Event::Topic(s) => Some(s),
            _ => None,
        })
        .unwrap();
    assert_eq!(sample.type_name, DRIVER_INPUTS);
    driver.receive(&sample.bytes).unwrap();
    assert_eq!(driver.advance(0.3, 0.1).unwrap(), Some([-0.5, 1., 0.]));
}

// core::QoSSpec: Default, SensorData, Latched and Clock of ChROSQoSSpec.h
// (reliable for Reliability::Reliable, latched for Durability::TransientLocal).
#[test]
fn qos_profiles_equal_the_cpp_specs() {
    let profiles = [
        (Qos::DEFAULT, true, false, 10),
        (Qos::SENSOR_DATA, false, false, 5),
        (Qos::LATCHED, true, true, 1),
        (Qos::CLOCK, false, false, 1),
    ];
    for (qos, reliable, latched, depth) in profiles {
        assert_eq!(
            (qos.reliable, qos.latched, qos.depth),
            (reliable, latched, depth)
        );
        assert_eq!(qos, Qos::new(reliable, latched, depth));
    }
}

fn tf_rows(kind: &str) -> Vec<Vec<f64>> {
    include_str!("ros-tf.csv")
        .lines()
        .filter_map(|l| l.strip_prefix(kind))
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn frame(r: &[f64]) -> chrono_rs::math::Frame {
    chrono_rs::math::Frame {
        position: v(r[0], r[1], r[2]),
        rotation: chrono_rs::math::Quat {
            w: r[3],
            x: r[4],
            y: r[5],
            z: r[6],
        },
    }
}

// ChROSTFHandler::AddTransform of two bodies and Tick against ros-tf.csv: the
// child reference frame in the parent frame, parent⁻¹ · child, as the real
// ChBody gives it. Declared tolerance 1e-12 absolute (products of unit
// quaternions and positions up to 2000 m).
#[test]
fn tf_body_transforms_equal_chbody_frames() {
    let bodies: Vec<_> = tf_rows("0,").iter().map(|r| frame(&r[2..])).collect();
    let rows = tf_rows("1,");
    assert_eq!((bodies.len(), rows.len()), (5, 8));
    let mut h = TfHandler::new(0.).unwrap();
    for r in &rows {
        let (p, c) = (r[0] as usize, r[1] as usize);
        h.add_body_transform((p, &format!("body{p}")), "", (c, &format!("body{c}")), "")
            .unwrap();
    }
    let publication = h.advance_bodies(0.5, 0.01, &bodies).unwrap().unwrap();
    let m = Schema::standard()
        .decode("tf2_msgs/msg/TFMessage", &publication.bytes)
        .unwrap();
    assert_eq!(m.count("transforms"), Some(rows.len()));
    let mut worst = 0f64;
    for (i, r) in rows.iter().enumerate() {
        let t = m.message("transforms", i).unwrap();
        // An empty frame id takes the body name, as GetName in C++.
        assert_eq!(
            t.string("header.frame_id"),
            Some(format!("body{}", r[0]).as_str())
        );
        assert_eq!(
            t.string("child_frame_id"),
            Some(format!("body{}", r[1]).as_str())
        );
        let got = [
            t.f64("transform.translation.x").unwrap(),
            t.f64("transform.translation.y").unwrap(),
            t.f64("transform.translation.z").unwrap(),
            t.f64("transform.rotation.w").unwrap(),
            t.f64("transform.rotation.x").unwrap(),
            t.f64("transform.rotation.y").unwrap(),
            t.f64("transform.rotation.z").unwrap(),
        ];
        for (g, want) in got.iter().zip(&r[2..]) {
            worst = worst.max((g - want).abs());
        }
    }
    assert!(worst <= 1e-12, "{worst}");
    // A body outside the frames is refused before the clock moves.
    let ticks = h.tick_count();
    assert_eq!(
        h.advance_bodies(0.6, 0.01, &bodies[..2]),
        Err(HandlerError::InvalidSample)
    );
    assert_eq!(h.tick_count(), ticks);
}

// AddTransform with a fixed frame, AddSensor and AddURDF: the registered
// list, the frame ids and the refusals that leave it unchanged.
#[test]
fn tf_registers_frames_sensors_and_urdf_links() {
    let mut h = TfHandler::new(10.).unwrap();
    let offset = frame(&[0.1, -0.2, 0.3, 0.5, 0.5, 0.5, 0.5]);
    h.add_frame_transform((2, "chassis"), "", offset, "lidar")
        .unwrap();
    // The child frame id stays empty, as in C++.
    h.add_frame_transform((2, "chassis"), "base", offset, "")
        .unwrap();
    for bad in ["a\0b", &"x".repeat(4097)] {
        assert_eq!(
            h.add_frame_transform((2, "chassis"), bad, offset, "c"),
            Err(HandlerError::Config)
        );
        assert_eq!(
            h.add_body_transform((0, "a"), "", (1, "b"), bad),
            Err(HandlerError::Config)
        );
    }
    let nan = frame(&[f64::NAN, 0., 0., 1., 0., 0., 0.]);
    assert!(h.add_frame_transform((2, "chassis"), "", nan, "c").is_err());
    use chrono_rs::sensor::dynamic::{DynamicSensor, Kind};
    let sensor = DynamicSensor::new(Kind::Accelerometer, 3, 100., offset, None, 0.).unwrap();
    h.add_sensor(&sensor, "rover", "", "imu").unwrap();
    let list = h.transforms();
    assert_eq!(list.len(), 3);
    assert_eq!(
        list[0].0,
        BodyTransform {
            body: 2,
            frame_id: "chassis".into()
        }
    );
    assert_eq!(
        list[1].1,
        TfChild::Frame(FrameTransform {
            frame: offset,
            frame_id: String::new()
        })
    );
    assert_eq!(list[1].0.frame_id, "base");
    assert_eq!(
        list[2].0,
        BodyTransform {
            body: 3,
            frame_id: "rover".into()
        }
    );
    assert_eq!(
        list[2].1,
        TfChild::Frame(FrameTransform {
            frame: offset,
            frame_id: "imu".into()
        })
    );
    // A fixed frame child publishes the frame itself.
    let bodies = vec![chrono_rs::math::Frame::IDENTITY; 4];
    let p = h.advance_bodies(0.1, 0.1, &bodies).unwrap().unwrap();
    let m = Schema::standard()
        .decode("tf2_msgs/msg/TFMessage", &p.bytes)
        .unwrap();
    let t = m.message("transforms", 0).unwrap();
    assert_eq!(t.f64("transform.translation.y"), Some(-0.2));
    assert_eq!(t.f64("transform.rotation.w"), Some(0.5));

    // AddURDF: links in name order; each with a parent joint gives a body
    // transform from the parent link to the child link.
    let urdf = r#"<robot name="r">
        <link name="wheel"/><link name="base"/><link name="arm"/>
        <joint name="j2" type="continuous"><parent link="arm"/><child link="wheel"/><axis xyz="0 1 0"/></joint>
        <joint name="j1" type="fixed"><parent link="base"/><child link="arm"/></joint>
    </robot>"#;
    let robot = chrono_rs::urdf::Robot::parse(urdf).unwrap();
    let mut u = TfHandler::new(0.).unwrap();
    assert_eq!(u.add_urdf(&robot, &[7, 8]), Err(HandlerError::Config));
    assert!(u.transforms().is_empty());
    u.add_urdf(&robot, &[7, 8, 9]).unwrap();
    let ids: Vec<_> = u
        .transforms()
        .iter()
        .map(|(p, c)| match c {
            TfChild::Body(c) => (p.body, p.frame_id.as_str(), c.body, c.frame_id.as_str()),
            TfChild::Frame(_) => panic!("body child"),
        })
        .collect();
    assert_eq!(ids, [(8, "base", 9, "arm"), (9, "arm", 7, "wheel")]);
}

// ChROSHandler::Initialize of every handler: the topics, types and QoS of
// the C++ CreatePublisher and CreateSubscription calls; CheckSensorHasFilter
// fails a sensor handler whose sensor lacks the access filter.
#[test]
fn initialize_opens_the_cpp_endpoints() {
    use chrono_rs::sensor::json::FilterSpec as F;
    let ends = |e: Vec<Endpoint>| -> Vec<(String, &'static str, Qos, bool)> {
        e.into_iter()
            .map(|e| (e.topic, e.type_name, e.qos, e.subscribe))
            .collect()
    };
    let p = |t: &str, ty: &'static str, q: Qos| (t.to_owned(), ty, q, false);
    let clock = ClockHandler::new(0., "/clock").unwrap();
    assert_eq!(
        ends(clock.initialize().unwrap()),
        [p("/clock", "rosgraph_msgs/msg/Clock", Qos::CLOCK)]
    );
    let body = BodyHandler::new(0., "chassis", "/body").unwrap();
    assert_eq!(
        ends(body.initialize().unwrap()),
        [
            p("/body/pose", "geometry_msgs/msg/PoseStamped", Qos::DEFAULT),
            p(
                "/body/twist",
                "geometry_msgs/msg/TwistStamped",
                Qos::DEFAULT
            ),
            p(
                "/body/accel",
                "geometry_msgs/msg/AccelStamped",
                Qos::DEFAULT
            )
        ]
    );
    let tf = TfHandler::new(0.).unwrap();
    assert_eq!(
        ends(tf.initialize().unwrap()),
        [p("/tf", "tf2_msgs/msg/TFMessage", Qos::DEFAULT)]
    );
    let model = RobotModelHandler::new("<robot/>", "/robot_description");
    assert_eq!(
        ends(model.initialize().unwrap()),
        [p("/robot_description", "std_msgs/msg/String", Qos::LATCHED)]
    );
    let driver = DriverInputsHandler::new(0., "/driver").unwrap();
    assert_eq!(
        ends(driver.initialize().unwrap()),
        [("/driver".to_owned(), DRIVER_INPUTS, Qos::DEFAULT, true)]
    );
    let viper = ViperHandler::new(0., "/viper").unwrap();
    assert_eq!(
        ends(viper.initialize().unwrap()),
        [(
            "/viper".to_owned(),
            VIPER_DC_MOTOR_CONTROL,
            Qos::DEFAULT,
            true
        )]
    );
    // An empty topic is refused, as CreatePublisher throws.
    assert_eq!(
        ClockHandler::new(0., "").unwrap().initialize(),
        Err(HandlerError::Config)
    );
    // Sensor handlers and their access filters.
    let cases: [(Axis3, F, &str); 3] = [
        (Axis3::Acceleration, F::AccelAccess, "sensor_msgs/msg/Imu"),
        (Axis3::AngularVelocity, F::GyroAccess, "sensor_msgs/msg/Imu"),
        (
            Axis3::MagneticField,
            F::MagnetAccess,
            "sensor_msgs/msg/MagneticField",
        ),
    ];
    for (axis, filter, ty) in cases {
        let mut h = SensorHandler::new(axis, 0., "imu", "/imu").unwrap();
        assert_eq!(ends(h.initialize().unwrap()), [p("/imu", ty, Qos::DEFAULT)]);
        h.set_sensor_filters(vec![F::Grayscale, F::GpsAccess])
            .unwrap();
        assert_eq!(
            h.initialize(),
            Err(HandlerError::MissingFilter(filter.name()))
        );
        h.set_sensor_filters(vec![F::Grayscale, filter.clone()])
            .unwrap();
        assert_eq!(ends(h.initialize().unwrap()), [p("/imu", ty, Qos::DEFAULT)]);
        assert_eq!(
            h.set_sensor_filters(vec![F::Grayscale; MAX_SENSOR_FILTERS + 1]),
            Err(HandlerError::Config)
        );
        assert!(h.initialize().is_ok());
    }
    let mut gps = GpsHandler::new(0., "gps", "/gps", v(0., 0., 0.)).unwrap();
    gps.set_sensor_filters(vec![F::AccelAccess]).unwrap();
    assert_eq!(
        gps.initialize(),
        Err(HandlerError::MissingFilter("ChFilterGPSAccess"))
    );
    gps.set_sensor_filters(vec![F::GpsAccess]).unwrap();
    assert_eq!(
        ends(gps.initialize().unwrap()),
        [p("/gps", "sensor_msgs/msg/NavSatFix", Qos::DEFAULT)]
    );
    let mut camera = CameraHandler::new(0., "cam", "/cam", 2, 2).unwrap();
    camera.set_sensor_filters(vec![F::R8Access]).unwrap();
    assert_eq!(
        camera.initialize(),
        Err(HandlerError::MissingFilter("ChFilterRGBA8Access"))
    );
    camera.set_sensor_filters(vec![F::Rgba8Access]).unwrap();
    assert_eq!(
        ends(camera.initialize().unwrap()),
        [p("/cam", "sensor_msgs/msg/Image", Qos::SENSOR_DATA)]
    );
    for (kind, filter, ty) in [
        (
            LidarMessage::PointCloud2,
            F::XyziAccess,
            "sensor_msgs/msg/PointCloud2",
        ),
        (
            LidarMessage::LaserScan,
            F::DiAccess,
            "sensor_msgs/msg/LaserScan",
        ),
    ] {
        let mut lidar = LidarHandler::new(kind, 0., 10., "lidar", "/lidar", 4, 1, 1., 50.).unwrap();
        lidar.set_sensor_filters(vec![F::Rgba8Access]).unwrap();
        assert_eq!(
            lidar.initialize(),
            Err(HandlerError::MissingFilter(filter.name()))
        );
        lidar.set_sensor_filters(vec![filter]).unwrap();
        let want = [p("/lidar", ty, Qos::SENSOR_DATA)];
        assert_eq!(ends(lidar.initialize().unwrap()), want);
        let direct = match kind {
            LidarMessage::PointCloud2 => lidar.init_point_cloud2(),
            LidarMessage::LaserScan => lidar.init_laser_scan(),
        };
        assert_eq!(ends(direct.unwrap()), want);
    }
    // CheckSensorHasFilter looks for the type only, not the arguments.
    let list = [
        F::Visualize {
            width: 1,
            height: 2,
        },
        F::XyziAccess,
    ];
    assert!(check_sensor_has_filter(
        &list,
        &F::Visualize {
            width: 9,
            height: 9
        }
    ));
    assert!(check_sensor_has_filter(&list, &F::XyziAccess));
    assert!(!check_sensor_has_filter(&list, &F::DiAccess));
    assert!(!check_sensor_has_filter(&[], &F::DiAccess));
}

// ChROSRobotModelHandler(ChParserURDF&): mesh and texture names become
// file:// URIs; with compiled_quirks only the first visual and collision of
// a link, as ChROSRobotModelHandler.cpp:46 and 55 walk the link's siblings.
#[test]
fn robot_model_from_urdf_resolves_file_names() {
    let urdf = r#"<robot name="r"><link name="a">
        <visual><geometry><mesh filename="meshes/a.stl"/></geometry>
            <material name="m"><texture filename="tex/a.png"/></material></visual>
        <visual><geometry><mesh filename="b.stl"/></geometry></visual>
        <collision><geometry><mesh filename="package://p/c.stl"/></geometry></collision>
        <collision><geometry><mesh filename="/abs/d.stl"/></geometry></collision>
        <collision><geometry><box size="1 2 3"/></geometry></collision>
    </link><link name="e"><visual><geometry/></visual>
        <collision><geometry><mesh filename="e.stl"/></geometry></collision></link>
        <joint name="j" type="fixed"><parent link="a"/><child link="e"/></joint></robot>"#;
    let names = |model: &str| -> Vec<String> {
        model
            .split("filename=\"")
            .skip(1)
            .map(|s| s.split('"').next().unwrap().to_owned())
            .collect()
    };
    let h =
        RobotModelHandler::from_urdf(urdf, "/data/robot/", "/robot_description", false).unwrap();
    assert_eq!(
        names(h.model()),
        [
            "file:///data/robot/meshes/a.stl",
            "file:///data/robot/tex/a.png",
            "file:///data/robot/b.stl",
            "package://p/c.stl",
            "file:///abs/d.stl",
            "file:///data/robot/e.stl"
        ]
    );
    let q = RobotModelHandler::from_urdf(urdf, "/data/robot", "/robot_description", true).unwrap();
    assert_eq!(
        names(q.model()),
        [
            "file:///data/robot/meshes/a.stl",
            "file:///data/robot/tex/a.png",
            "b.stl",
            "package://p/c.stl",
            "/abs/d.stl",
            "e.stl"
        ]
    );
    // The written tree parses again with the same robot.
    let robot = chrono_rs::urdf::Robot::parse(h.model()).unwrap();
    assert_eq!(robot.links.len(), 2);
    assert!(h
        .model()
        .starts_with("<robot name=\"r\">\n    <link name=\"a\">\n"));
    assert!(RobotModelHandler::from_urdf("<robot", "/d", "/r", false).is_err());
    // The model is published once, latched.
    let mut h = h;
    let p = h.advance().unwrap().unwrap();
    assert_eq!(p.qos, Qos::LATCHED);
    let m = Schema::standard()
        .decode("std_msgs/msg/String", &p.bytes)
        .unwrap();
    assert_eq!(m.string("data"), Some(h.model()));
}

fn covariance(m: &Decoded, field: &str) -> [f64; 9] {
    let bytes = m.blob(field).unwrap();
    assert_eq!(bytes.len(), 72);
    std::array::from_fn(|i| f64::from_le_bytes(bytes[8 * i..8 * i + 8].try_into().unwrap()))
}

#[test]
fn sensor_units_and_missing_measurements_survive_serialization() {
    let schema = Schema::standard();
    let read = |p: Publication| schema.decode(p.type_name, &p.bytes).unwrap();
    let mut mag = SensorHandler::new(Axis3::MagneticField, 0., "imu", "/mag").unwrap();
    let first = read(
        mag.advance(1., 0., Some(v(0.305, -0.2, 0.)))
            .unwrap()
            .unwrap(),
    );
    assert_eq!(first.string("header.frame_id"), Some("imu"));
    assert_eq!(first.time_sec("header.stamp"), Some(1.));
    let expected = v(3.05e-5, -2e-5, 0.);
    assert!((mag.latest().0 - expected).norm() < 1e-19);
    for (axis, want) in [("x", expected.x), ("y", expected.y), ("z", expected.z)] {
        assert!((first.f64(&format!("magnetic_field.{axis}")).unwrap() - want).abs() < 1e-19);
    }
    let second = read(
        mag.advance(2., 0., Some(v(0.205, -0.1, 0.1)))
            .unwrap()
            .unwrap(),
    );
    let c = covariance(&second, "magnetic_field_covariance");
    assert_eq!(c, mag.latest().1);
    // The second sample differs from the new mean by (-0.05, 0.05, 0.05) G.
    let delta = [-0.05, 0.05, 0.05];
    for (i, val) in c.into_iter().enumerate() {
        assert!((val - delta[i / 3] * delta[i % 3] * 1e-8).abs() < 1e-24);
    }

    let absent = [-1., 0., 0., 0., 0., 0., 0., 0., 0.];
    for axis in [Axis3::Acceleration, Axis3::AngularVelocity] {
        let mut h = SensorHandler::new(axis, 0., "imu", "/imu").unwrap();
        let imu = read(h.advance(1., 0., Some(Vec3::ZERO)).unwrap().unwrap());
        assert_eq!(covariance(&imu, "orientation_covariance"), absent);
        for (a, field) in [
            (Axis3::Acceleration, "linear_acceleration_covariance"),
            (Axis3::AngularVelocity, "angular_velocity_covariance"),
        ] {
            assert_eq!(
                covariance(&imu, field),
                if a == axis { [0.; 9] } else { absent }
            );
        }
    }
    let mut h = ImuHandler::new(0., "imu").unwrap();
    assert!(h.set_magnetometer_handler(0.));
    let bytes = h.advance(1., 0., Vec3::ZERO, Vec3::ZERO).unwrap().unwrap();
    let imu = schema.decode("sensor_msgs/msg/Imu", &bytes).unwrap();
    assert_eq!(covariance(&imu, "orientation_covariance"), absent);
    assert_eq!(covariance(&imu, "linear_acceleration_covariance"), [0.; 9]);
    assert_eq!(covariance(&imu, "angular_velocity_covariance"), [0.; 9]);
}

#[test]
fn navsat_covariance_is_east_north_up() {
    for reference in [Vec3::ZERO, v(-89.4, 43.07, 260.), v(179.9995, 0., 0.)] {
        for (dlon, dlat) in [(1. / 1024., 0.), (0., 0.001), (1. / 1024., -0.002)] {
            let mut h = GpsHandler::new(0., "gps", "/gps", reference).unwrap();
            let fix = |lon, lat| GpsFix {
                longitude: lon,
                latitude: lat,
                altitude: reference.z,
                time: 1.25,
            };
            h.advance(3., 0., Some(fix(reference.x, reference.y)))
                .unwrap();
            let lon = reference.x + dlon;
            let b = fix(
                if lon > 180. { lon - 360. } else { lon },
                reference.y + dlat,
            );
            let p = h.advance(4., 0., Some(b)).unwrap().unwrap();
            let m = Schema::standard().decode(p.type_name, &p.bytes).unwrap();
            assert_eq!(m.u64("position_covariance_type"), Some(1));
            assert_eq!(m.time_sec("header.stamp"), Some(b.time));
            assert_eq!(m.f64("latitude"), Some(b.latitude));
            assert_eq!(m.f64("longitude"), Some(b.longitude));
            assert_eq!(m.f64("altitude"), Some(b.altitude));
            let half = 6_371_000. * std::f64::consts::PI / 360.;
            let residual = [half * dlon * b.latitude.to_radians().cos(), half * dlat, 0.];
            for (i, value) in covariance(&m, "position_covariance")
                .into_iter()
                .enumerate()
            {
                let expected = residual[i / 3] * residual[i % 3];
                assert!(
                    (value - expected).abs() <= expected.abs() * 2e-11,
                    "{i}: {value} vs {expected}"
                );
            }
        }
    }
}

#[test]
fn laser_scan_angles_follow_the_rays() {
    let fov = 1.2f32;
    for n in [1, 2, 3, 1024] {
        let mut h = LidarHandler::new(
            LidarMessage::LaserScan,
            0.,
            10.,
            "lidar",
            "/scan",
            n,
            1,
            fov,
            25.,
        )
        .unwrap();
        assert!(h.advance_scan(2., 0., None, 1).unwrap().is_none());
        let ranges: Vec<f32> = (0..n).map(|i| 1. + i as f32 / 100.).collect();
        let intensities = vec![0.5; n as usize];
        let p = h
            .advance_scan(2.5, 0., Some((&ranges, &intensities)), 1)
            .unwrap()
            .unwrap();
        let m = Schema::standard().decode(p.type_name, &p.bytes).unwrap();
        let (start, stop, step) = (
            m.f64("angle_min").unwrap(),
            m.f64("angle_max").unwrap(),
            m.f64("angle_increment").unwrap(),
        );
        assert_eq!(start, -f64::from(fov) / 2.);
        if n == 1 {
            assert_eq!((step, stop), (0., start));
        }
        for i in 0..n {
            let ray = f64::from(fov) * (f64::from(i) / f64::from((n - 1).max(1)) - 0.5);
            assert!((start + f64::from(i) * step - ray).abs() < 1e-7);
        }
        assert!((start + f64::from(n - 1) * step - stop).abs() < 1e-7);
        assert_eq!(m.time_sec("header.stamp"), Some(2.5));
        assert_eq!(m.string("header.frame_id"), Some("lidar"));
        assert_eq!(m.f64("scan_time"), Some(f64::from(0.1f32)));
        assert_eq!(m.f64("range_min"), Some(0.));
        assert_eq!(m.f64("range_max"), Some(25.));
        for (key, values) in [("ranges", ranges), ("intensities", intensities)] {
            assert_eq!(
                m.blob(key).unwrap(),
                values
                    .into_iter()
                    .flat_map(f32::to_le_bytes)
                    .collect::<Vec<_>>()
            );
        }
    }
}

#[test]
fn body_messages_use_world_pose_and_local_motion() {
    use chrono_rs::math::Quat;
    let schema = Schema::standard();
    let mut handler = BodyHandler::with_world_frame(0., "base", "/robot", "map").unwrap();
    for (q, local) in [
        (Quat::IDENTITY, Vec3::X),
        (
            Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2),
            -Vec3::Y,
        ),
        (
            Quat::new(1., 2., 3., 4.).normalized(),
            Vec3::new(-2. / 3., 2. / 15., 11. / 15.),
        ),
    ] {
        let state = BodyState {
            position: [1., 2., 3.],
            rotation: [q.w, q.x, q.y, q.z],
            linear_velocity: [1., 0., 0.],
            angular_velocity: [local.x, local.y, local.z],
            linear_acceleration: [2., 0., 0.],
            angular_acceleration: [2. * local.x, 2. * local.y, 2. * local.z],
        };
        let packets = handler.advance(1.25, 0.01, &state).unwrap();
        assert_eq!(packets.len(), 3);
        for (packet, (channel, frame, scale)) in packets.iter().zip([
            ("pose", "map", 0.),
            ("twist", "base", 1.),
            ("accel", "base", 2.),
        ]) {
            assert_eq!(packet.topic, format!("/robot/{channel}"));
            let m = schema.decode(packet.type_name, &packet.bytes).unwrap();
            assert_eq!(m.string("header.frame_id"), Some(frame));
            assert_eq!(m.time_sec("header.stamp"), Some(1.25));
            if channel == "pose" {
                assert_eq!(m.f64("pose.position.z"), Some(3.));
                assert_eq!(m.f64("pose.orientation.w"), Some(q.w));
                continue;
            }
            for field in ["linear", "angular"] {
                let [x, y, z] = ["x", "y", "z"]
                    .map(|axis| m.f64(&format!("{channel}.{field}.{axis}")).unwrap());
                let v = Vec3::new(x, y, z);
                assert!((v - local * scale).norm() < 1e-12);
                assert!((q.rotate(v) - Vec3::X * scale).norm() < 1e-12);
            }
        }
    }
}
