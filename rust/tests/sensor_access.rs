//! ChFilterAccess of the ray-traced sensors in the manager, against
//! sensor-access.csv of src/tests/rust/sensor-graph.sh.
use chrono_rs::{
    math::Frame,
    sensor::{
        access::MAX_LAG_BUFFERS, AddError, BufferKind, Filter, FilterKind, FrameMeta, LagQueue,
        ManagedSensor, RadarCluster, RenderedSensor, Sensor, SensorClass, SensorFrame,
        SensorManager,
    },
};

// A manager with one sensor whose graph gives a buffer of `kind`, and the
// place of the access filter.
fn manager(kind: BufferKind, lag: f32, window: f32) -> (SensorManager, usize) {
    use BufferKind as B;
    let (class, before): (_, &[FilterKind]) = match kind {
        B::R8 => (
            SensorClass::Camera,
            &[FilterKind::ImageHalf4ToRgba8, FilterKind::Grayscale],
        ),
        B::Rgba8 => (SensorClass::Camera, &[FilterKind::ImageHalf4ToRgba8]),
        B::Rgba16 => (
            SensorClass::PhysCamera,
            &[
                FilterKind::RgbdHalf4ToImageHalf4,
                FilterKind::ImageHalf4ToRgba16,
            ],
        ),
        B::RgbdHalf4 => (SensorClass::PhysCamera, &[]),
        B::Semantic => (SensorClass::Segmentation, &[]),
        B::Depth => (SensorClass::Depth, &[]),
        B::Normal => (SensorClass::Normal, &[]),
        B::Di => (SensorClass::Lidar, &[]),
        B::Xyzi => (SensorClass::Lidar, &[FilterKind::PcFromDepth]),
        B::Radar => (SensorClass::Radar, &[]),
        B::RadarXyz => (SensorClass::Radar, &[FilterKind::RadarProcess]),
        other => panic!("{other:?}"),
    };
    let mut base = Sensor::new(0, 10., Frame::IDENTITY, 0.).unwrap();
    for &f in before {
        assert!(base.push_filter(Filter::new(f)));
    }
    assert!(base.push_filter(Filter::new(FilterKind::Access(kind))));
    assert!(base.set_lag(lag) && base.set_collection_window(window));
    let mut m = SensorManager::new().unwrap();
    let s = RenderedSensor::new(class, base).unwrap();
    assert_eq!(m.add_sensor(ManagedSensor::Rendered(s)), Ok(0));
    (m, before.len())
}

// The buffer of a row of kind 1.
fn frame(kind: BufferKind, r: &[f64]) -> SensorFrame {
    let [width, height, launched] = [r[2], r[3], r[4]].map(|v| v as u32);
    let dual = r[7] == 1.;
    let clusters = (0..r[9] as u32)
        .map(|i| {
            let v = (launched + i) as f32;
            RadarCluster {
                centroid: [v; 3],
                velocity: [v; 3],
                amplitude: v,
            }
        })
        .collect();
    let elements = width * height * if dual { 2 } else { 1 };
    let bytes = vec![launched as u8; elements as usize * kind.element_size().unwrap()];
    let meta = FrameMeta {
        returns: r[6] as u32,
        dual,
        invalid: r[8] as u32,
        clusters,
    };
    SensorFrame::new(kind, [width, height], bytes, launched, r[5] as f32, meta).unwrap()
}

#[test]
fn queues_match_the_access_filters() {
    let mut kind = BufferKind::R8;
    // The compiled manager, the documented one, and the last frames given.
    let mut state: Option<(SensorManager, SensorManager, usize, Vec<SensorFrame>)> = None;
    let mut reads = 0;
    for line in include_str!("sensor-access.csv").lines() {
        let r: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        if r[0] == 0. {
            kind = BufferKind::ALL[r[2] as usize];
            let (mut quirks, place) = manager(kind, r[3] as f32, r[4] as f32);
            quirks.set_compiled_quirks(true);
            let (plain, _) = manager(kind, r[3] as f32, r[4] as f32);
            state = Some((quirks, plain, place, Vec::new()));
            continue;
        }
        let (quirks, plain, place, given) = state.as_mut().unwrap();
        match r[0] as i32 {
            1 => {
                let f = frame(kind, &r);
                assert!(
                    quirks.deliver(0, *place, f.clone()) && plain.deliver(0, *place, f.clone())
                );
                given.push(f);
            }
            2 => {
                for m in [quirks, plain] {
                    let s = m.rendered_sensor_mut(0).unwrap();
                    assert!(s.base_mut().set_lag(r[2] as f32));
                }
            }
            _ => {
                reads += 1;
                let time = r[2];
                let got = quirks.most_recent_frame(0, kind, time).unwrap();
                let values = got.map_or(vec![0.; 10], |f| {
                    let [w, h] = f.size();
                    let m = &f.meta;
                    let ends = [f.bytes().first(), f.bytes().last()].map(|b| *b.unwrap());
                    vec![
                        f64::from(w),
                        f64::from(h),
                        f64::from(f.launched),
                        f64::from(f.time_stamp),
                        f64::from(m.returns),
                        f64::from(u8::from(m.dual)),
                        f64::from(m.invalid),
                        m.clusters.len() as f64,
                        f64::from(ends[0]),
                        f64::from(ends[1]),
                    ]
                });
                let stamp = |v: &mut Vec<f64>| v[3] = f64::from(v[3] as f32);
                let mut expected = r[3..].to_vec();
                stamp(&mut expected);
                assert_eq!(values, expected, "{line}");
                if let Some(f) = got {
                    let size = f.size().map(|v| v as usize);
                    let bytes = size[0] * size[1] * kind.element_size().unwrap();
                    assert_eq!(f.bytes().len(), bytes, "{line}");
                }
                // The documented queue delivers the same launch with its
                // metadata and both echoes of a dual scan.
                let got = plain.most_recent_frame(0, kind, time).unwrap();
                assert_eq!(got.map_or(0, |f| f.launched), r[5] as u32, "{line}");
                if let Some(f) = got {
                    let source = &given[f.launched as usize - 1];
                    assert_eq!(f.meta, source.meta, "{line}");
                    let cloud = matches!(kind, BufferKind::Xyzi | BufferKind::RadarXyz);
                    let count = if cloud {
                        assert_eq!(f.size(), [source.meta.returns, 1]);
                        source.meta.returns as usize * kind.element_size().unwrap()
                    } else {
                        assert_eq!(f.size(), source.size());
                        source.bytes().len()
                    };
                    assert_eq!(f.bytes(), &source.bytes()[..count], "{line}");
                }
            }
        }
    }
    assert_eq!(reads, 737);
}

#[test]
fn bad_frames_and_filters_are_refused() {
    let none = FrameMeta::default;
    let make = |kind, size, bytes: usize, meta| {
        SensorFrame::new(kind, size, vec![0; bytes], 1, 0.1, meta).is_some()
    };
    assert!(make(BufferKind::Rgba8, [4, 2], 32, none()));
    for (kind, size, bytes) in [
        (BufferKind::Rgba8, [4, 2], 31),
        (BufferKind::Rgba8, [0, 2], 0),
        (BufferKind::Gps, [1, 1], 4),
        (BufferKind::Xyzi, [u32::MAX, u32::MAX], 16),
    ] {
        assert!(!make(kind, size, bytes, none()), "{kind:?} {size:?}");
    }
    let dual = || FrameMeta {
        dual: true,
        ..none()
    };
    assert!(make(BufferKind::Di, [4, 2], 128, dual()));
    assert!(!make(BufferKind::Di, [4, 2], 64, dual()));
    assert!(!make(BufferKind::Rgba8, [4, 2], 64, dual()));
    let returns = |returns| FrameMeta { returns, ..none() };
    assert!(!make(BufferKind::Di, [4, 2], 64, returns(9)));
    assert!(!make(BufferKind::Depth, [4, 2], 32, returns(1)));
    let invalid = FrameMeta {
        invalid: 1,
        ..none()
    };
    assert!(!make(BufferKind::Di, [4, 2], 64, invalid));
    assert!(SensorFrame::new(BufferKind::R8, [1, 1], vec![0], 1, f32::NAN, none()).is_none());

    let (mut m, place) = manager(BufferKind::R8, 0., 0.);
    let gray = SensorFrame::new(BufferKind::R8, [1, 1], vec![7], 1, 0.1, none()).unwrap();
    let color = SensorFrame::new(BufferKind::Rgba8, [1, 1], vec![7; 4], 1, 0.1, none()).unwrap();
    // The colour filter, a place past the list, another kind and sensor.
    assert!(!m.deliver(0, 0, gray.clone()) && !m.deliver(0, 9, gray.clone()));
    assert!(!m.deliver(0, place, color) && !m.deliver(1, place, gray.clone()));
    assert_eq!(m.most_recent_frame(0, BufferKind::R8, 1.), Ok(None));
    assert!(m.deliver(0, place, gray.clone()));
    assert_eq!(m.most_recent_frame(0, BufferKind::R8, 1.), Ok(Some(&gray)));
    let error = m.most_recent_frame(0, BufferKind::Di, 1.).unwrap_err();
    assert!(error.ends_with("ChFilterDIAccess"), "{error}");
    assert!(m.most_recent_frame(1, BufferKind::R8, 1.).is_err());

    // A lag whose queue would be unbounded, refused by the manager.
    let mut base = Sensor::new(0, 1e4, Frame::IDENTITY, 0.).unwrap();
    assert!(base.push_filter(Filter::new(FilterKind::Access(BufferKind::Di))));
    assert!(base.set_lag(1.) && LagQueue::<u8>::new(&base).unwrap().capacity() == 10_001);
    assert!(base.set_lag(1e9) && LagQueue::<u8>::new(&base).is_none());
    // The longest queue and one buffer above.
    assert!(base.set_update_rate(1.) && base.set_collection_window(0.));
    assert!(base.set_lag((MAX_LAG_BUFFERS - 1) as f32));
    assert_eq!(
        LagQueue::<u8>::new(&base).unwrap().capacity(),
        MAX_LAG_BUFFERS
    );
    assert!(base.set_lag(MAX_LAG_BUFFERS as f32) && LagQueue::<u8>::new(&base).is_none());
    let s = RenderedSensor::new(SensorClass::Lidar, base).unwrap();
    assert_eq!(
        m.add_sensor(ManagedSensor::Rendered(s)),
        Err(AddError::LagQueue)
    );
    assert_eq!(m.num_sensors(), 1);
}

#[test]
fn lag_threshold_uses_the_two_adjacent_f32_times() {
    let mut base = Sensor::new(0, 2., Frame::IDENTITY, 0.).unwrap();
    assert!(base.set_lag(0.5));
    let mut queue = LagQueue::new(&base).unwrap();
    assert_eq!(queue.capacity(), 2);
    queue.push(0.25_f32);
    queue.push(0.5);
    queue.push(1.);
    // ChFilterAccess.h uses (stamp + lag) - 1e-7 and converts the clock to float.
    // For a deadline of 1, this lies between the two preceding representable times.
    let after = 1_f32.next_down();
    let before = after.next_down();
    assert_eq!(queue.deliver(f64::from(before), 0.5, |s| *s), None);
    assert_eq!(queue.deliver(f64::from(after), 0.5, |s| *s), Some(&0.5));
    assert_eq!(queue.deliver(1.25, 0.5, |s| *s), Some(&0.5));
    assert_eq!(queue.deliver(1.5, 0.5, |s| *s), Some(&1.));
}
