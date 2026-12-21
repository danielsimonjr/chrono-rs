//! ChLine distance queries with mixed curve types and timed paths.
use chrono_rs::{
    line_path::{LinePath, Piece},
    line_spline::{Line, LineBSpline},
    math::Vec3,
    nurbs::Nurbs,
};
use std::f64::consts::FRAC_1_SQRT_2;

fn straight(start: Vec3) -> LinePath {
    LinePath::new(
        vec![(
            Piece::Segment {
                start,
                end: start + Vec3::X,
            },
            1.,
        )],
        false,
    )
    .unwrap()
}

fn bent(closed: bool) -> LinePath {
    let joint = Vec3::new(0.375, 0.125, 0.25);
    LinePath::new(
        vec![
            (
                Piece::Segment {
                    start: Vec3::ZERO,
                    end: joint,
                },
                0.25,
            ),
            (
                Piece::Segment {
                    start: joint,
                    end: Vec3::X,
                },
                0.75,
            ),
        ],
        closed,
    )
    .unwrap()
}

#[test]
fn mixed_curves_replay_chrono() {
    let p = Vec3::new;
    let spline = LineBSpline::new(
        2,
        vec![
            p(-0.125, 0., 0.25),
            p(0.625, -0.25, 0.375),
            p(1., 0.125, 0.),
            p(1.25, 0.375, 0.5),
        ],
        None,
        false,
    )
    .unwrap();
    let arc = Nurbs::new(
        2,
        vec![Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        None,
        Some(vec![1., FRAC_1_SQRT_2, 1.]),
    )
    .unwrap();
    let mut slow = bent(false);
    let mut closed = bent(true);
    assert!(slow.set_duration(2.) && closed.set_duration(2.));
    let curves: [&dyn Line; 7] = [
        &straight(Vec3::ZERO),
        &straight(Vec3::Y),
        &bent(false),
        &spline,
        &arc,
        &slow,
        &closed,
    ];
    let mut rows = include_str!("curve-distance.csv").lines();
    for (i, j) in [
        (0, 1),
        (0, 2),
        (2, 3),
        (3, 4),
        (4, 2),
        (4, 4),
        (0, 5),
        (6, 4),
    ] {
        for n in [1, 6, 8, 10, 19, 32] {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|x| x.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 5);
            assert_eq!(row[..3], [i as f64, j as f64, n as f64]);
            for (a, b) in [(i, j), (j, i)] {
                let result = curves[a].curve_distance(curves[b], n).unwrap();
                assert!(
                    (result.mean - row[3]).abs() < 1e-12 && (result.maximum - row[4]).abs() < 1e-12,
                    "pair {a} {b}, samples {n}: {result:?} vs {row:?}"
                );
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn count_and_roundoff_match_chrono() {
    let a = straight(Vec3::ZERO);
    let b = straight(Vec3::Y);
    let exact = a.curve_distance(&b, 8).unwrap();
    assert_eq!((exact.mean, exact.maximum), (1., 1.));
    // t after ten additions of 0.1 is below 1, so both passes take 11 samples.
    let extra = a.curve_distance(&b, 10).unwrap();
    assert!(extra.mean > extra.maximum);
    for invalid in [0, 100_000, usize::MAX] {
        assert!(a.curve_distance(&b, invalid).is_none());
    }
}
