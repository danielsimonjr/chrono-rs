//! Replay sampled double-lane-change poses through both Chrono PID loops.
use chrono_rs::{
    controller::{PathSteering, Pid},
    curve::BezierCurve,
    math::{Frame, Quat, Vec3},
};

fn path() -> BezierCurve {
    let handle = Vec3::X * (25. / 3.);
    BezierCurve::with_controls(
        [
            (-30., 0., 0.),
            (15., 0., 0.1),
            (45., 4.825, 0.1),
            (70., 4.825, 0.1),
            (95., 0.2, 0.1),
            (210., 0.2, 0.1),
        ]
        .into_iter()
        .map(|(x, y, z)| {
            let p = Vec3::new(x, y, z);
            [p, p - handle, p + handle]
        })
        .collect(),
        false,
    )
    .unwrap()
}

#[test]
fn lane_change_and_reset_match_cpp() {
    let mut rows = include_str!("controller-steering.csv").lines();
    for rear in [false, true] {
        let mut controller = PathSteering::new(
            path(),
            if rear { -5. } else { 5. },
            [0.5, 0.025, 0.0625],
            rear,
        )
        .unwrap();
        let mut speed = Pid::new(0.4, 0.125, 0.03125).unwrap();
        let mut limits = [0; 4];
        for i in 0..=60 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 24);
            assert_eq!(row[0], f64::from(u8::from(rear)));
            assert_eq!(row[1], f64::from(i));
            let pose = Frame {
                position: Vec3::new(row[5], row[6], row[7]),
                rotation: Quat::new(row[8], row[9], row[10], row[11]),
            };
            if i == 0 || i == 30 {
                assert_eq!(row[2], 1.);
                controller.reset(pose).unwrap();
                speed.reset();
            }
            let sample = controller.advance(pose, row[4]).unwrap();
            let clipped = speed.update_limited(row[12], row[3], -1., 1.).unwrap();
            let (s, t) = (sample.sentinel, sample.target);
            let actual = [
                s.x,
                s.y,
                s.z,
                t.x,
                t.y,
                t.z,
                sample.error,
                sample.raw,
                sample.steering,
                speed.output(),
                clipped,
            ];
            for (value, &reference) in actual.into_iter().zip(&row[13..]) {
                assert!(
                    (value - reference).abs() < 1e-11,
                    "rear={rear}, step {i}: {value} vs {reference}"
                );
            }
            for (count, value) in
                limits
                    .iter_mut()
                    .zip([sample.steering, -sample.steering, clipped, -clipped])
            {
                if value == 1. {
                    *count += 1;
                }
            }
        }
        assert_eq!(limits, if rear { [9, 4, 2, 24] } else { [9, 2, 2, 24] });
    }
    assert!(rows.next().is_none());
}

#[test]
fn saturation_retains_raw_history_and_rejects_invalid_limits() {
    let mut speed = Pid::new(0., 1., 0.).unwrap();
    assert_eq!(speed.update_limited(4., 1., -1., 1.), Some(1.));
    assert_eq!(speed.output(), 2.);
    assert_eq!(speed.update_limited(5., 2., 2., 1.), None);
    assert_eq!(speed.update_limited(5., 2., 0., f64::NAN), None);
    assert_eq!(speed.update_limited(10., 1., 0., 1.5), Some(1.5));
    assert_eq!(speed.update_limited(-6., 2., -2., 2.), Some(1.));

    assert!(PathSteering::new(path(), 1., [f64::NAN; 3], false).is_none());
    let mut controller = PathSteering::new(path(), 5., [1., 1., 1.], false).unwrap();
    let pose = Frame::new(Vec3::Y, Quat::IDENTITY);
    controller.advance(pose, 0.5).unwrap();
    let mut copy = controller.clone();
    let invalid = Frame {
        position: Vec3::ZERO,
        rotation: Quat::new(0., 0., 0., 0.),
    };
    assert!(controller.reset(invalid).is_none());
    assert!(controller.advance(invalid, 0.5).is_none());
    assert!(controller.advance(pose, 0.).is_none());
    assert!(controller
        .advance(Frame::IDENTITY, f64::from_bits(1))
        .is_none());
    assert_eq!(controller.advance(pose, 0.5), copy.advance(pose, 0.5));
}

#[test]
fn closed_tracker_wraps_from_last_segment_to_first() {
    // Linear edges make the closest segment unambiguous on both sides of the seam.
    let points = [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y];
    let knots = (0..4)
        .map(|i| {
            let p = points[i];
            [
                p,
                p + (points[(i + 3) % 4] - p) / 3.,
                p + (points[(i + 1) % 4] - p) / 3.,
            ]
        })
        .collect();
    let path = BezierCurve::with_controls(knots, true).unwrap();
    let mut steering = PathSteering::new(path, 0.125, [1., 0., 0.], false).unwrap();
    let pose = |x, y| Frame::new(Vec3::new(x - 0.125, y, 0.), Quat::IDENTITY);
    let before = pose(-0.1, 0.8);
    steering.reset(before).unwrap();
    let a = steering.advance(before, 0.1).unwrap();
    assert!(a.target.x.abs() < 1e-12 && (a.target.y - 0.8).abs() < 1e-5);
    let b = steering.advance(pose(0.2, -0.1), 0.1).unwrap();
    assert!(b.target.y.abs() < 1e-12 && (b.target.x - 0.2).abs() < 1e-5);
}
