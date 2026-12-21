use chrono_rs::{
    math::Vec3,
    ros::{ImuError, ImuHandler},
};

#[test]
fn compare_every_cdr_byte_and_rate_decision() {
    let mut rows = include_str!("ros-imu.csv").lines();
    for (case, (rate, frame)) in [(100., "imu"), (0., "base/link/imu"), (125., "left_μ")]
        .into_iter()
        .enumerate()
    {
        let mut handler = ImuHandler::new(rate, frame).unwrap();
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
