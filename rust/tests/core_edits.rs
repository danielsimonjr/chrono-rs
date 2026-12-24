//! ChLinePath schedules rebuilt from the edited C++ geometry.
use chrono_rs::{
    line_path::{Element, LinePath, Piece},
    line_spline::{Line, LineBSpline},
    math::Vec3,
};

fn start() -> Piece {
    Piece::Segment {
        start: Vec3::new(-1., 1., 0.),
        end: Vec3::ZERO,
    }
}
fn curve() -> LineBSpline {
    LineBSpline::new(
        2,
        vec![
            Vec3::ZERO,
            Vec3::new(1., 2., 1.),
            Vec3::new(2., -1., 0.5),
            2. * Vec3::X,
        ],
        None,
        false,
    )
    .unwrap()
}
fn close(p: Vec3, r: &[f64]) {
    assert!(
        (p - Vec3::new(r[0], r[1], r[2])).norm() < 1e-12,
        "{p:?} vs {r:?}"
    );
}

#[test]
fn composite_spline_projection_after_edits() {
    let mut rows = include_str!("core-edits.csv").lines();
    for closed in [false, true] {
        let end = Piece::Segment {
            start: 2. * Vec3::X,
            end: Vec3::new(4., -1., 0.25),
        };
        let mut path = LinePath::new(vec![(start(), 0.25), (end, 0.75)], closed).unwrap();
        // Raw totals/last intervals before rebuilding the C++ schedule.
        for (id, raw) in [
            [1., 0.75],
            [0., 0.],
            [1.5, 0.75],
            [0.5, 0.75],
            [2., 1.],
            [1., 0.5],
        ]
        .iter()
        .enumerate()
        {
            assert!(match id {
                0 => true,
                1 => path.insert(1, curve(), 0.5),
                2 => path.set_piece_duration(1, 0.25),
                3 => path.erase(0),
                4 => path.insert(2, start(), 1.),
                _ => path.set_duration(1.),
            });
            for i in -1..=9 {
                let row: Vec<f64> = rows
                    .next()
                    .unwrap()
                    .split(',')
                    .map(|s| s.parse().unwrap())
                    .collect();
                assert_eq!(row.len(), 16);
                let t = f64::from(i) / 8.;
                assert_eq!(row[..5], [f64::from(closed), id as f64, raw[0], raw[1], t]);
                assert_eq!(path.duration(), row[5]);
                assert!((path.sampled_length(4).unwrap() - row[6]).abs() < 1e-12);
                // The rebuilt C++ path measures its closing gap with the
                // compiled convention.
                let mut compiled = path.clone();
                assert!(compiled.set_compiled_quirks(true));
                assert!((compiled.continuity_max_error() - row[7]).abs() < 1e-12);
                let tol = if i % 2 != 0 { 1e-6 } else { 0.01 };
                let best = path.nearest(Vec3::new(t * 3., 0.5, 0.125), tol).unwrap();
                assert_eq!(best.parameter, row[8]);
                assert_eq!(best.converged, row[9] != 0.);
                close(path.evaluate(t).unwrap(), &row[10..13]);
                close(path.evaluate(best.parameter).unwrap(), &row[13..]);
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn failed_edits_leave_spline_unchanged() {
    let mut path = LinePath::from_elements(vec![(Element::Spline(curve()), 1.)], false).unwrap();
    let original = path.clone();
    assert!(!path.erase(0));
    assert!(!path.insert(2, start(), 1.));
    assert!(!path.insert(0, start(), f64::MAX));
    assert!(!path.set_piece_duration(1, 1.));
    assert!(!path.set_piece_duration(0, 0.));
    assert!(!path.set_piece_duration(0, f64::NAN));
    assert_eq!(path, original);
    assert_eq!(path.elements()[0].1, 1.);
    assert_eq!(path.length(), curve().sampled_length(1).unwrap());
}
