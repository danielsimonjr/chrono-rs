//! ChLineArc, ChLineSegment and the compiled ChLinePath schedule edits.
use chrono_rs::{
    line_path::{LinePath, Piece},
    line_spline::Line,
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

// Positions and frames are closed-form: 1e-12 absolute. ChLine::GetTangent
// divides a difference of two evaluations by 1e-8, so a roundoff of 1e-15 in
// either point becomes 1e-7: the tangent tolerance is 1e-6.
const TOL: f64 = 1e-12;
const TANGENT_TOL: f64 = 1e-6;

fn rows(kind: f64) -> Vec<Vec<f64>> {
    include_str!("core-line-pieces.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|x| x.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind)
        .collect()
}

fn near(a: Vec3, r: &[f64], tol: f64) {
    assert!(
        (a - Vec3::new(r[0], r[1], r[2])).norm() < tol,
        "{a:?} vs {r:?}"
    );
}

fn arcs() -> Vec<Piece> {
    vec![
        Piece::DEFAULT_ARC,
        Piece::Arc {
            origin: Frame::new(Vec3::new(1., 2., 3.), Quat::new(0.8, 0.6, 0., 0.)),
            radius: 2.,
            angle1: FRAC_PI_2,
            angle2: 0.,
            counterclockwise: true,
        },
        Piece::Arc {
            origin: Frame::new(Vec3::new(-1., 0.5, 0.), Quat::new(0.6, 0., 0., 0.8)),
            radius: 1.5,
            angle1: 0.,
            angle2: FRAC_PI_2,
            counterclockwise: false,
        },
        Piece::arc_degrees(Frame::IDENTITY, 0.75, 30., -45., true).unwrap(),
        Piece::Arc {
            origin: Frame::IDENTITY,
            radius: 1.,
            angle1: 1.,
            angle2: 1.,
            counterclockwise: true,
        },
    ]
}

#[test]
fn arcs_match_chrono() {
    let arcs = arcs();
    // Documented swept lengths: 2 pi, ccw pi/2 -> 2 pi, cw 0 -> -3pi/2, ccw 30 -> 315 deg, zero.
    let swept = [
        TAU,
        2. * 1.5 * PI,
        1.5 * 1.5 * PI,
        0.75 * 285_f64.to_radians(),
        0.,
    ];
    let rows = rows(0.);
    assert_eq!(rows.len(), 25);
    for r in rows {
        let (case, t) = (r[1] as usize, r[2]);
        let arc = arcs[case];
        // ChLineArc() keeps CSYSNULL, whose zero quaternion negates the local point.
        let sign = if case == 0 { -1. } else { 1. };
        near(arc.evaluate(t).unwrap() * sign, &r[3..6], TOL);
        near(arc.finite_tangent(t).unwrap() * sign, &r[6..9], TANGENT_TOL);
        assert!((arc.length(true) - r[9]).abs() < TOL, "{case}");
        assert!((arc.length(false) - swept[case]).abs() < TOL, "{case}");
        assert_eq!(arc.sampled_length(7), Some(arc.length(false)));
        assert_eq!((arc.complexity(), arc.is_closed()), (2, false));
        if t == 0. || t == 1. {
            // GetEndA and GetEndB are Evaluate(0) and Evaluate(1).
            let path = LinePath::new(vec![(arc, 1.)], false).unwrap();
            let ends = path.end_points().unwrap();
            near(ends[t as usize] * sign, &r[3..6], TOL);
        }
    }
}

#[test]
fn segments_and_frames_match_chrono() {
    let ends = [
        (Vec3::new(1., 2., 3.), Vec3::new(4., -2., 5.)),
        (Vec3::ZERO, Vec3::new(0., 3., 0.)),
        (Vec3::new(2., 1., 0.), Vec3::new(-1., 1., 0.)),
        (Vec3::new(1., 1., 1.), Vec3::new(1., 1., 1.)),
    ];
    let rows = rows(1.);
    assert_eq!(rows.len(), 20);
    for r in rows {
        let (start, end) = ends[r[1] as usize];
        let segment = Piece::Segment { start, end };
        near(segment.evaluate(r[2]).unwrap(), &r[3..6], TOL);
        assert!((segment.length(false) - r[6]).abs() < TOL);
        assert!((segment.sampled_length(1).unwrap() - r[7]).abs() < TOL);
        assert_eq!((segment.complexity(), segment.is_closed()), (2, false));
        let frame = segment.segment_frame().unwrap();
        near(frame.position, &r[8..11], TOL);
        for (j, axis) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
            let column = frame.rotation.rotate(axis);
            near(column, &[r[11 + j], r[14 + j], r[17 + j]], TOL);
        }
    }
}

fn segment(a: [f64; 3], b: [f64; 3]) -> Piece {
    Piece::Segment {
        start: Vec3::new(a[0], a[1], a[2]),
        end: Vec3::new(b[0], b[1], b[2]),
    }
}

#[test]
fn compiled_schedule_edits_match_chrono() {
    let mut path = LinePath::new(
        vec![
            (segment([0., 0., 0.], [1., 0., 0.]), 0.5),
            (segment([1., 0., 0.], [1., 2., 0.]), 1.),
            (segment([1., 2., 0.], [1., 2., 3.]), 1.5),
        ],
        false,
    )
    .unwrap();
    assert_eq!(path.complexity(), 2);
    assert!(path.set_compiled_quirks(true));
    let rows = rows(2.);
    assert_eq!(rows.len(), 54);
    let mut step = -1.;
    for r in rows {
        if r[1] != step {
            step = r[1];
            assert!(match step as usize {
                0 => true,
                1 => path.set_piece_duration(0, 0.25),
                2 => path.insert(1, segment([5., 5., 5.], [6., 5., 5.]), 2.),
                3 => path.erase(2),
                4 => path.set_duration(4.),
                _ => path.insert(3, segment([1., 2., 3.], [0., 0., 0.]), 0.5),
            });
        }
        assert_eq!(path.elements().len() as f64, r[3]);
        assert_eq!(path.duration(), r[4]);
        for i in 0..4 {
            assert_eq!(path.elements().get(i).map_or(-1., |e| e.1), r[5 + i]);
        }
        // C++ divides by a zero duration where Rust returns None.
        match path.evaluate(r[2]) {
            Some(p) => {
                assert_eq!(r[9], 1., "{r:?}");
                near(p, &r[10..13], TOL);
            }
            None => assert_eq!(r[9], 0., "{r:?}"),
        }
    }
}

fn summary_path(closed: bool) -> LinePath {
    let h = 0.5_f64.sqrt();
    let arc = Piece::Arc {
        origin: Frame::new(Vec3::new(2., 1., 0.), Quat::IDENTITY),
        radius: 1.,
        angle1: -FRAC_PI_2,
        angle2: FRAC_PI_2 * 0.5,
        counterclockwise: false,
    };
    LinePath::new(
        vec![
            (segment([0., 0., 0.], [2., 0., 0.]), 1.),
            (arc, 2.),
            (segment([2. + h, 1. + h, 0.], [0., 0.5, 0.]), 0.5),
        ],
        closed,
    )
    .unwrap()
}

#[test]
fn compiled_measures_match_chrono_and_documented_ones_are_analytic() {
    let rows = rows(3.);
    assert_eq!(rows.len(), 2);
    for r in rows {
        let closed = r[1] != 0.;
        let mut path = summary_path(closed);
        let h = 0.5_f64.sqrt();
        let chord = Vec3::new(2. + h, 0.5 + h, 0.).norm();
        assert!((path.length() - (2. + 1.25 * PI + chord)).abs() < TOL);
        let gap = if closed { 0.5 } else { 0. };
        assert!((path.continuity_max_error() - gap).abs() < TOL);
        assert!(path.set_compiled_quirks(true));
        assert!((path.length() - r[2]).abs() < TOL);
        assert!((path.sampled_length(1).unwrap() - r[2]).abs() < TOL);
        assert!((path.continuity_max_error() - r[3]).abs() < TOL);
        let [a, b] = path.end_points().unwrap();
        near(a, &r[4..7], TOL);
        near(b, &r[7..10], TOL);
    }
}

#[test]
fn documented_edits_keep_every_interval() {
    let mut path = summary_path(false);
    assert!(path.set_piece_duration(0, 0.25));
    assert_eq!(path.end_times_raw(), &[0.25, 2.25, 2.75]);
    assert!(path.insert(1, segment([5., 5., 5.], [6., 5., 5.]), 2.));
    assert_eq!(path.end_times_raw(), &[0.25, 2.25, 4.25, 4.75]);
    assert!(path.erase(0));
    assert_eq!(path.end_times_raw(), &[2., 4., 4.5]);
    assert_eq!(path.duration(), 4.5);
}

#[test]
fn invalid_input_is_rejected_unchanged() {
    let bad_arc = Piece::Arc {
        origin: Frame::IDENTITY,
        radius: 0.,
        angle1: 0.,
        angle2: 1.,
        counterclockwise: true,
    };
    assert_eq!(bad_arc.evaluate(0.5), None);
    assert_eq!(bad_arc.sampled_length(1), None);
    assert_eq!(bad_arc.segment_frame(), None);
    assert_eq!(Piece::DEFAULT_ARC.segment_frame(), None);
    assert!(Piece::arc_degrees(Frame::IDENTITY, 1., f64::NAN, 0., true).is_none());
    assert_eq!(segment([0.; 3], [1., 0., 0.]).evaluate(f64::NAN), None);
    assert_eq!(
        segment([f64::INFINITY, 0., 0.], [1., 0., 0.]).segment_frame(),
        None
    );
    // The midpoint (A + B) / 2 of GetFrame overflows although both ends are finite.
    assert_eq!(
        segment([1e308, 0., 0.], [1e308, 1., 0.]).segment_frame(),
        None
    );
    for quirks in [false, true] {
        let mut path = summary_path(true);
        assert!(path.set_compiled_quirks(quirks));
        let original = path.clone();
        assert!(!path.set_piece_duration(0, 0.));
        assert!(!path.set_piece_duration(3, 1.));
        assert!(!path.set_piece_duration(0, f64::NAN));
        assert!(!path.insert(4, segment([0.; 3], [1.; 3]), 1.));
        assert!(!path.insert(0, bad_arc, 1.));
        assert!(!path.insert(0, segment([0.; 3], [1.; 3]), -1.));
        assert!(!path.set_duration(0.));
        assert!(!path.set_duration(f64::INFINITY));
        assert!(!path.set_duration(f64::from_bits(1)));
        assert_eq!(path.evaluate(f64::NAN), None);
        assert_eq!(path, original);
        let mut single = LinePath::new(vec![(bad_arc, 1.)], false);
        assert!(single.is_none());
        single = LinePath::new(vec![(Piece::DEFAULT_ARC, 1.)], false);
        assert!(!single.as_mut().unwrap().erase(0));
    }
}

#[test]
fn leaving_compiled_quirks_restores_a_sorted_schedule() {
    let three = || {
        let mut path = LinePath::new(
            vec![
                (segment([0., 0., 0.], [1., 0., 0.]), 0.5),
                (segment([1., 0., 0.], [1., 2., 0.]), 1.),
                (segment([1., 2., 0.], [1., 2., 3.]), 1.5),
            ],
            false,
        )
        .unwrap();
        assert!(path.set_compiled_quirks(true));
        path
    };
    // A compiled retime leaves end times that disagree with the durations.
    let mut path = three();
    assert!(path.set_piece_duration(0, 0.25));
    assert_eq!(path.end_times_raw(), &[0.75, 1.5, 3.]);
    assert!(path.set_compiled_quirks(false));
    assert_eq!(path.end_times_raw(), &[0.25, 1.25, 2.75]);
    assert_eq!(path.duration(), 2.75);
    near(path.evaluate(0.25).unwrap(), &[1., 0., 0.], TOL);
    near(path.evaluate(2.).unwrap(), &[1., 2., 1.5], TOL);
    // A compiled insert leaves a zero duration and unsorted end times: the
    // documented schedule cannot hold them, so the switch is refused.
    let mut path = three();
    assert!(path.insert(1, segment([5., 5., 5.], [6., 5., 5.]), 2.));
    assert_eq!(path.end_times_raw(), &[0.5, 6.5, 3., 0.]);
    let before = path.clone();
    assert!(!path.set_compiled_quirks(false));
    assert_eq!(path, before);
    // Giving the last sub-line a duration again allows the switch.
    assert!(path.set_piece_duration(3, 1.));
    assert!(path.set_compiled_quirks(false));
    assert_eq!(path.end_times_raw(), &[0.5, 2.5, 4., 5.]);
    assert_eq!(path.duration(), 5.);
}

#[test]
fn compiled_search_gives_a_join_to_the_preceding_sub_line() {
    // ChLinePath::Evaluate stops at the first end time with u <= end_times[i].
    // A gap between the sub-lines makes the owner of the join visible.
    let mut path = LinePath::new(
        vec![
            (segment([0., 0., 0.], [1., 0., 0.]), 1.),
            (segment([5., 0., 0.], [6., 0., 0.]), 1.),
        ],
        false,
    )
    .unwrap();
    for quirks in [false, true] {
        assert!(path.set_compiled_quirks(quirks));
        near(path.evaluate(1.).unwrap(), &[1., 0., 0.], TOL);
        near(path.evaluate(1.5).unwrap(), &[5.5, 0., 0.], TOL);
    }
}
