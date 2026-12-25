use chrono_rs::{
    math::{Frame, Quat, Vec3},
    pose_trajectory::{PoseTrajectory, Position, Rotation, TimeLaw, Timing},
};

fn timing(i: usize) -> Timing {
    let law = [
        TimeLaw::Linear,
        TimeLaw::Poly345,
        TimeLaw::ConstAcc,
        TimeLaw::Cycloidal,
    ][i % 4];
    if i % 8 < 4 {
        Timing::Single(law)
    } else {
        Timing::Piecewise(law)
    }
}

/// The position follows its own law; as compiled it follows that of the rotation.
#[test]
fn each_channel_has_its_own_law() {
    let points = [
        Frame::IDENTITY,
        Frame::new(Vec3::X * 2., Quat::new(0., 0., 0., 1.)),
    ];
    let timings = [
        Timing::Single(TimeLaw::Poly345),
        Timing::Single(TimeLaw::Linear),
    ];
    let mut path = PoseTrajectory::default();
    for quirks in [false, true] {
        path.set_compiled_quirks(quirks);
        assert!(path.setup(
            4.,
            &points,
            Position::Line,
            Rotation::BSpline1,
            timings,
            None
        ));
        // 10 s^3 - 15 s^4 + 6 s^5 at a quarter of the path.
        let u = if quirks { 0.25 } else { 53. / 512. };
        assert!((path.parameter(1.).unwrap() - u).abs() < 1e-15);
        assert!((path.rotation_parameter(1.).unwrap() - 0.25).abs() < 1e-15);
        assert!((path.evaluate(1.).unwrap().position.x - 2. * u).abs() < 1e-15);
        let manual = path.setup(
            4.,
            &points,
            Position::Line,
            Rotation::BSpline1,
            timings,
            Some(&[4.]),
        );
        // As compiled, given durations keep the times of the call before.
        let kept: &[f64] = if quirks { &[0., 4.] } else { &[] };
        assert!(manual && path.cumulative() == kept);
    }
    assert!(PoseTrajectory::default().rotation_parameter(1.).is_none());
}

#[test]
fn chrono_operation_space() {
    let points = [
        Frame::IDENTITY,
        Frame::new(Vec3::X, Quat::new(0.8, 0.6, 0., 0.)),
        Frame::new(Vec3::new(1., 2., 0.), Quat::new(0.5, 0.5, 0.5, -0.5)),
        Frame::new(Vec3::new(1., 2., -2.), Quat::new(-0.6, 0., 0.8, 0.)),
        Frame::new(Vec3::new(-2., 2., -2.), Quat::new(0.8, 0., 0., -0.6)),
    ];
    let mut rows = include_str!("robot-pose.csv").lines();
    for i in 0..9 {
        // The position law of the reference is the next one; as compiled it has no effect.
        let timings = [timing(i + 1), timing(i)];
        let pos = [Position::Line, Position::BSpline2, Position::Bezier][i % 3];
        let rot = [Rotation::BSpline1, Rotation::BSpline2, Rotation::Squad][i / 3];
        let manual = (i % 2 != 0).then_some([1., 0.5, 1.5, 1.]);
        let mut path = PoseTrajectory::default();
        path.set_compiled_quirks(true);
        let durations = manual.as_ref().map(|d| d.as_slice());
        assert!(path.setup(4., &points, pos, rot, timings, durations));
        assert_eq!(path.duration(), 4.);
        if manual.is_some() {
            assert!(path.cumulative().is_empty());
        } else {
            assert_eq!(path.cumulative(), [0., 0.5, 1.5, 2.5, 4.]);
        }
        for _ in 0..13 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 18);
            assert_eq!(
                row[0..4],
                [
                    (i % 8) as f64,
                    (i % 3) as f64,
                    (i / 3) as f64,
                    (i % 2) as f64
                ]
            );
            assert_eq!(path.durations(), &row[5..9]);
            let time = row[4];
            let u = path.parameter(time).unwrap();
            let v = path.rotation_parameter(time).unwrap();
            let Frame {
                position: p,
                rotation: q,
            } = path.evaluate(time).unwrap();
            for (a, b) in [u, v, p.x, p.y, p.z, q.w, q.x, q.y, q.z]
                .into_iter()
                .zip(&row[9..])
            {
                assert!((a - b).abs() < 1e-12, "case {i} time {time}: {a} vs {b}");
            }
        }
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn pure_rotation_needs_explicit_time() {
    let points = [
        Frame::IDENTITY,
        Frame::new(Vec3::ZERO, Quat::new(0., 0., 0., 1.)),
    ];
    let build = |durations| {
        PoseTrajectory::new(
            1.,
            &points,
            Position::Line,
            Rotation::BSpline1,
            [Timing::Single(TimeLaw::Linear); 2],
            durations,
        )
    };
    for durations in [None, Some(&[0.5][..]), Some(&[0.5, 0.5][..])] {
        assert!(build(durations).is_none());
    }
    let path = build(Some(&[1.])).unwrap();
    assert!(path.evaluate(f64::NAN).is_none());
    assert!(
        (path.evaluate(0.5).unwrap().rotation.z - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-14
    );
    assert_eq!(path.evaluate(1.), Some(Frame::IDENTITY));
}
