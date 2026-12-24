use chrono_rs::{
    math::Vec3,
    ros::{calculate_covariance, ImuError, ImuHandler},
};

#[test]
fn compare_every_cdr_byte_and_rate_decision() {
    let mut rows = include_str!("ros-imu.csv").lines();
    for (case, (rate, frame)) in [(100., "imu"), (0., "base/link/imu"), (125., "left_μ")]
        .into_iter()
        .enumerate()
    {
        let mut handler = ImuHandler::new(rate, frame).unwrap();
        assert!(handler.set_magnetometer_handler(rate));
        for step in 1..=24 {
            let line = rows.next().unwrap();
            let mut fields = line.split(',');
            let header: Vec<_> = fields
                .by_ref()
                .take(12)
                .map(|f| f.parse::<f64>().unwrap())
                .collect();
            assert_eq!(header[..3], [case as f64, step as f64, rate]);
            let vector = |i: usize| Vec3::new(header[i], header[i + 1], header[i + 2]);
            let packet = handler
                .advance(header[3], header[4], vector(5), vector(8))
                .unwrap();
            assert_eq!(handler.tick_count(), header[11] as u64);
            let bytes: Vec<_> = fields.map(|s| s.parse::<u8>().unwrap()).collect();
            assert_eq!(packet.is_none(), bytes.is_empty());
            assert_eq!(
                packet.unwrap_or_default(),
                bytes,
                "frame {frame} step {step}"
            );
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn invalid_samples_do_not_advance_the_clock_or_mean() {
    for frame in ["", "a\0b", &"a".repeat(4097)] {
        assert!(ImuHandler::new(1., frame).is_none());
    }
    assert!(ImuHandler::new(-1., "imu").is_none());
    let mut h = ImuHandler::new(1., "imu").unwrap();
    assert!(h.set_magnetometer_handler(1.));
    assert!(h
        .advance(0.5, 0.5, Vec3::ZERO, Vec3::ZERO)
        .unwrap()
        .is_none());
    let mut reference = h.clone();
    for t in [-1., f64::INFINITY, i32::MAX as f64 + 1.] {
        assert_eq!(
            h.advance(t, 0.5, Vec3::ZERO, Vec3::Y),
            Err(ImuError::InvalidTime)
        );
    }
    assert_eq!(
        h.advance(1., 0.5, Vec3::X * f64::NAN, Vec3::Y),
        Err(ImuError::InvalidSample)
    );
    assert_eq!(
        h.advance(1., 0.5, Vec3::X, Vec3::Y),
        reference.advance(1., 0.5, Vec3::X, Vec3::Y)
    );
    assert_eq!(
        h.advance(2., 1., Vec3::X * f64::MAX, Vec3::Z),
        Err(ImuError::Overflow)
    );
    assert_eq!(h.tick_count(), 1);
    assert_eq!(
        h.advance(2., 1., Vec3::Y, Vec3::X),
        reference.advance(2., 1., Vec3::Y, Vec3::X)
    );
}

// ChROSIMUHandler::SetMagnetometerHandler: without it the tick counts and
// nothing is published (the C++ Tick prints an error and returns); a slower
// magnetometer is refused with no change (the C++ asserts).
#[test]
fn the_imu_publishes_only_with_a_magnetometer() {
    let mut h = ImuHandler::new(10., "imu").unwrap();
    assert_eq!(h.magnetometer_rate(), None);
    for step in 1..=3 {
        let t = 0.1 * step as f64;
        assert_eq!(h.advance(t, 0.1, Vec3::X, Vec3::Y), Ok(None));
        assert_eq!(h.tick_count(), step);
    }
    for slow in [9.99, -1., f64::NAN, f64::INFINITY] {
        assert!(!h.set_magnetometer_handler(slow));
        assert_eq!(h.magnetometer_rate(), None);
    }
    assert!(h.set_magnetometer_handler(0.));
    assert!(h.set_magnetometer_handler(10.));
    assert_eq!(h.magnetometer_rate(), Some(10.));
    assert!(h.advance(0.4, 0.1, Vec3::X, Vec3::Y).unwrap().is_some());
    // An IMU on every step needs a magnetometer on every step.
    let mut every = ImuHandler::new(0., "imu").unwrap();
    assert!(!every.set_magnetometer_handler(1000.));
    assert!(every.set_magnetometer_handler(0.));
    // ChROSIMUHandler::Initialize: the Imu publisher.
    let ends = every.initialize("/imu").unwrap();
    assert_eq!(
        (ends[0].topic.as_str(), ends[0].type_name, ends[0].subscribe),
        ("/imu", "sensor_msgs/msg/Imu", false)
    );
    assert!(every.initialize("").is_none());
}

// ChROSSensorHandlerUtilities::CalculateCovariance: (data - mean)(data - mean)ᵀ
// / count, row-major; exact for these dyadic values.
#[test]
fn calculate_covariance_is_the_outer_product_over_the_count() {
    let c = calculate_covariance([1.5, -2., 0.25], [0.5, 1., -0.75], 4).unwrap();
    assert_eq!(
        c,
        [0.25, -0.75, 0.25, -0.75, 2.25, -0.75, 0.25, -0.75, 0.25]
    );
    assert_eq!(
        calculate_covariance([1., 2., 3.], [1., 2., 3.], 1),
        Some([0.; 9])
    );
    assert_eq!(calculate_covariance([1., 2., 3.], [0., 0., 0.], 0), None);
}
