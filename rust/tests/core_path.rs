//! ChLinePath with differently timed pieces and a deliberate discontinuity.
use chrono_rs::{
    line_path::{LinePath, Piece},
    line_spline::Line,
    math::{Frame, Quat, Vec3},
};
use std::f64::consts::FRAC_PI_2;

fn example(closed: bool) -> LinePath {
    let pieces = vec![
        (
            Piece::Segment {
                start: Vec3::ZERO,
                end: Vec3::new(1., 2.56, 4.92),
            },
            0.5,
        ),
        (
            Piece::Arc {
                origin: Frame::new(Vec3::new(1., 2., 3.), Quat::new(0.8, 0.6, 0., 0.)),
                radius: 2.,
                angle1: FRAC_PI_2,
                angle2: 0.,
                counterclockwise: true,
            },
            1.5,
        ),
        (
            Piece::Segment {
                start: Vec3::new(3.25, 2., 3.),
                end: Vec3::X,
            },
            1.,
        ),
        (
            Piece::Arc {
                origin: Frame::IDENTITY,
                radius: 1.,
                angle1: 0.,
                angle2: FRAC_PI_2,
                counterclockwise: false,
            },
            1.,
        ),
    ];
    // The reference values come from the compiled ChLineArc::Length and
    // closing-gap conventions.
    let mut path = LinePath::new(pieces, closed).unwrap();
    assert!(path.set_compiled_quirks(true));
    path
}

#[test]
fn matches_chrono_before_and_after_normalization() {
    let mut lines = include_str!("core-path.csv").lines();
    for closed in [false, true] {
        let mut path = example(closed);
        for scaled in [false, true] {
            if scaled {
                assert!(path.set_duration(1.));
            }
            for _ in 0..15 {
                let r: Vec<f64> = lines
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|x| x.parse().unwrap())
                    .collect();
                assert_eq!(r.len(), 12);
                assert_eq!(r[0] != 0., closed);
                assert_eq!(r[1] != 0., scaled);
                assert_eq!(path.duration(), r[3]);
                assert!((path.length() - r[4]).abs() < 1e-13);
                assert!((path.continuity_max_error() - r[5]).abs() < 1e-13);
                let p = path.evaluate(r[2]).unwrap();
                let tangent = path.tangent(r[2]).unwrap();
                assert!((p - Vec3::new(r[6], r[7], r[8])).norm() < 1e-13);
                // The fixed 1e-8 difference amplifies roundoff from the arc rotation.
                assert!((tangent - Vec3::new(r[9], r[10], r[11])).norm() < 1e-6);
            }
        }
    }
    assert!(lines.next().is_none());
}

#[test]
fn selects_left_piece_and_keeps_signed_remainder() {
    let path = example(true);
    assert_eq!(path.evaluate(4.), Some(Vec3::ZERO));
    assert_eq!(path.evaluate(-4.5), path.evaluate(-0.5));
    assert_ne!(path.evaluate(-4.5), path.evaluate(3.5));
    assert_eq!(path.evaluate(2.).unwrap().x, 3.);
    assert!(path.evaluate(2. + 1e-12).unwrap().x > 3.24);
    assert_eq!(path.sampled_length(100), Some(path.length()));
    let arc = Piece::Arc {
        origin: Frame::IDENTITY,
        radius: 1.,
        angle1: 0.,
        angle2: FRAC_PI_2,
        counterclockwise: false,
    };
    let mut clockwise = LinePath::new(vec![(arc, 1.)], false).unwrap();
    // The clockwise arc sweeps 3 pi/2; ChLineArc::Length reports pi/2.
    assert!((clockwise.length() - 3. * FRAC_PI_2).abs() < 1e-14);
    assert!(clockwise.set_compiled_quirks(true));
    assert_eq!(clockwise.length(), FRAC_PI_2);
    assert!((clockwise.evaluate(1. / 3.).unwrap() + Vec3::Y).norm() < 1e-14);
}

#[test]
fn rejects_invalid_schedule_atomically() {
    let mut path = example(false);
    let initial = path.clone();
    let segment = Piece::Segment {
        start: Vec3::ZERO,
        end: Vec3::X,
    };
    assert!(LinePath::new(vec![], false).is_none());
    assert!(LinePath::new(vec![(segment, f64::MAX), (segment, 1.)], false).is_none());
    for bad in [-1., 0., f64::NAN, f64::INFINITY] {
        assert!(LinePath::new(vec![(segment, bad)], false).is_none());
        assert!(!path.set_duration(bad));
        assert_eq!(path, initial);
    }
    assert!(path.evaluate(f64::NAN).is_none());
    assert!(path.tangent(f64::INFINITY).is_none());
    let arc = |rotation| Piece::Arc {
        origin: Frame {
            position: Vec3::ZERO,
            rotation,
        },
        radius: 1.,
        angle1: 0.,
        angle2: 1.,
        counterclockwise: false,
    };
    let bad = arc(Quat::new(f64::NAN, 0., 0., 0.));
    assert!(LinePath::new(vec![(bad, 1.)], false).is_none());
    // CSYSNULL, the origin of the default ChLineArc, is a valid origin.
    assert!(LinePath::new(vec![(arc(Quat::new(0., 0., 0., 0.)), 1.)], false).is_some());
}
