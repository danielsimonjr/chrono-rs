//! Four-segment closed path with variable timesteps. The forward drive
//! reverses at step 36. The second drive uses rear steering throughout.
use chrono_rs::{
    controller::{PathSteering, Pid},
    curve::BezierCurve,
    math::{Frame, Quat, Vec3},
};

fn path(repeat: bool) -> BezierCurve {
    let x = Vec3::new(12., 0., 0.);
    let y = Vec3::new(0., 9., 0.75);
    let u = Vec3::new(0., 5., 0.375);
    let v = Vec3::new(6., 0., 0.);
    let mut knots: Vec<_> = [(x, u), (y, -v), (-x, -u), (-y, v)]
        .into_iter()
        .map(|(p, d)| [p, p - d, p + d])
        .collect();
    if repeat {
        knots.push(knots[0]);
    }
    BezierCurve::with_controls(knots, true).unwrap()
}

#[test]
fn closed_curve_tracks_both_seam_directions() {
    let mut rows = include_str!("controller-loop.csv").lines();
    for rear in [false, true] {
        // Exercise both explicit and implicit closing knots.
        let mut steer = PathSteering::new(
            path(rear),
            if rear { -2.5 } else { 2.5 },
            [0.65, 0.125, 0.03125],
            rear,
        )
        .unwrap();
        let mut speed = Pid::new(0.4, 0.125, 0.03125).unwrap();
        // GetOutput without limits: the raw output column of the same table.
        let mut raw_speed = speed;
        assert_eq!(steer.tracked_segment(), 0);
        let mut switches = Vec::new();
        let mut clipped = [0; 4];
        let mut previous = 0;
        let mut time = 0.;
        for i in 0..=64 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 25);
            let reset = matches!(i, 0 | 16 | 32 | 54);
            assert_eq!(
                &row[..4],
                &[
                    u8::from(rear) as f64,
                    i as f64,
                    u8::from(reset) as f64,
                    time
                ]
            );
            let pose = Frame {
                position: Vec3::new(row[5], row[6], row[7]),
                rotation: Quat::new(row[8], row[9], row[10], row[11]),
            };
            if reset {
                steer.reset(pose).unwrap();
                speed.reset();
                raw_speed.reset();
            }
            // A failed trial at the seam must not consume a segment or PID error.
            if (!rear && matches!(i, 14 | 59)) || (rear && i == 28) {
                assert_eq!(steer.tracked_segment(), previous);
                assert!(steer.advance(pose, f64::from_bits(1)).is_none());
                assert_eq!(steer.tracked_segment(), previous);
            }
            let steering = steer.advance(pose, row[4]).unwrap();
            let drive = speed.update_limited(row[12], row[3], -1., 1.).unwrap();
            let unlimited = raw_speed.update(row[12], row[3]).unwrap();
            assert!(
                (unlimited - row[22]).abs() < 1e-11,
                "GetOutput at step {i}: {unlimited}"
            );
            let (s, t) = (steering.sentinel, steering.target);
            let actual = [
                s.x,
                s.y,
                s.z,
                t.x,
                t.y,
                t.z,
                steering.error,
                steering.raw,
                steering.steering,
                speed.output(),
                drive,
            ];
            for (field, (value, &reference)) in actual.into_iter().zip(&row[13..24]).enumerate() {
                assert!(
                    (value - reference).abs() < 1e-11,
                    "rear={rear}, step {i}, field {field}: {value} vs {reference}"
                );
            }
            let current = steer.tracked_segment();
            assert_eq!(current as f64, row[24]);
            if i != 0 && current != previous {
                switches.push((i, previous, current));
            }
            previous = current;
            time += row[4];
            for (count, value) in
                clipped
                    .iter_mut()
                    .zip([steering.steering, -steering.steering, drive, -drive])
            {
                *count += usize::from(value == 1.);
            }
        }
        if rear {
            assert_eq!(switches, [(28, 0, 3), (60, 3, 2)]);
            assert_eq!(clipped, [0, 7, 1, 27]);
        } else {
            assert_eq!(switches, [(14, 3, 0), (30, 0, 1), (43, 1, 0), (59, 0, 3)]);
            assert_eq!(clipped, [0, 7, 13, 11]);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn resets_reseed_the_search_after_a_teleport() {
    let mut loop_pid = PathSteering::new(path(false), 2.5, [0.65, 0.125, 0.03125], false).unwrap();
    let mut fresh = loop_pid.clone();
    let start = Frame::new(Vec3::new(9.5, 2., 0.), Quat::IDENTITY);
    let distant = Frame::new(Vec3::new(-14.5, -2., 0.), Quat::IDENTITY);
    loop_pid.advance(start, 0.125).unwrap();
    assert_eq!(loop_pid.tracked_segment(), 0);
    let mut unseeded = loop_pid.clone();
    loop_pid.reset(distant).unwrap();
    assert_eq!(loop_pid.tracked_segment(), 2);
    fresh.reset(distant).unwrap();
    let next = loop_pid.advance(distant, 0.125).unwrap();
    assert_eq!(next, fresh.advance(distant, 0.125).unwrap());
    assert_ne!(
        next.target,
        unseeded.advance(distant, 0.125).unwrap().target
    );
}

#[test]
fn closure_keeps_supplied_knots_at_each_constructors_cutoff() {
    for (dy, explicit_segments, spline_segments) in [(0.0005, 3, 3), (0.001, 4, 3), (0.0015, 4, 4)]
    {
        let endpoint = Vec3::Y * dy;
        let knots = [Vec3::ZERO, Vec3::X, Vec3::Y, endpoint].map(|p| [p; 3]);
        let curve = BezierCurve::with_controls(knots.to_vec(), true).unwrap();
        let text = format!("4 3\n0 0 0\n1 0 0\n0 1 0\n0 {dy} 0");
        let spline = BezierCurve::parse(&text, true).unwrap();
        if spline_segments == 3 {
            let y = |i| spline.sample_segment(i, 0.5).unwrap().position.y;
            assert!((y(0) - (-0.25 + dy / 8.)).abs() < 1e-14);
            assert!((y(2) - (0.625 + dy / 2.)).abs() < 1e-14);
        }
        for (path, segments) in [(curve, explicit_segments), (spline, spline_segments)] {
            assert_eq!(path.segment_count(), segments);
            assert_eq!(path.sample_segment(2, 1.).unwrap().position, endpoint);
            let mut steering = PathSteering::new(path, 0., [1., 0., 0.], false).unwrap();
            steering
                .reset(Frame::new(endpoint, Quat::IDENTITY))
                .unwrap();
            assert_eq!(steering.tracked_segment(), segments - 1);
        }
    }
}
