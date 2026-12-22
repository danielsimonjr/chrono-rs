//! Replay the knots, handles and segment samples of the three ChVehiclePath
//! generators (`src/tests/rust/vehicle-path.sh`).
use chrono_rs::{
    curve::BezierCurve,
    driver::{circle_path, double_lane_change_path, straight_line_path},
    math::Vec3,
};

/// The knots are sums of two or three rounded terms. Both sides form them in
/// the same order, so they agree to the last bit; the absolute bound covers
/// the evaluation of the cubic segments.
const TOL: f64 = 1e-11;

fn cases() -> Vec<BezierCurve> {
    let v = Vec3::new;
    vec![
        straight_line_path(v(0., 0., 0.), v(10., 0., 0.), 0),
        straight_line_path(v(1.5, -2., 0.25), v(-7., 9.5, 3.), 3),
        straight_line_path(v(-30., 4., 0.5), v(120., 4., 0.5), 7),
        circle_path(v(0., 0., 0.5), 20., 30., true, 1),
        circle_path(v(-5., 2., 0.1), 12.5, 40., false, 2),
        circle_path(v(3., 4., 0.), 8., 10., true, 0),
        circle_path(v(3., 4., 0.), -6., 15., true, 1),
        circle_path(v(0., 0., 0.), 0., 5., false, 1),
        double_lane_change_path(v(-50., 0., 0.5), 20., 3.5, 15., 50., true),
        double_lane_change_path(v(10., -1., 0.2), 12.5, 4.25, 30., 25., false),
    ]
    .into_iter()
    .map(Option::unwrap)
    .collect()
}

fn close(actual: &[f64], expected: &[f64], what: &str) -> f64 {
    assert_eq!(actual.len(), expected.len(), "{what}");
    let mut worst: f64 = 0.0;
    for (a, e) in actual.iter().zip(expected) {
        let err = (a - e).abs();
        assert!(err <= TOL, "{what}: {a} vs {e}");
        worst = worst.max(err);
    }
    worst
}

#[test]
fn vehicle_paths_match_cpp() {
    let paths = cases();
    let (mut knots, mut samples, mut worst) = (0, 0, 0.0f64);
    for line in include_str!("vehicle-path.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let path = &paths[row[0] as usize];
        let i = row[2] as usize;
        let what = format!("case {}, kind {}, index {i}", row[0], row[1]);
        if row[1] == 0.0 {
            let k = path.knots()[i];
            let actual: Vec<f64> = k.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
            worst = worst.max(close(&actual, &row[3..], &what));
            knots += 1;
        } else {
            let s = path.sample_segment(i, row[3]).unwrap();
            let actual: Vec<f64> = [s.position, s.derivative, s.second_derivative]
                .iter()
                .flat_map(|p| [p.x, p.y, p.z])
                .collect();
            worst = worst.max(close(&actual, &row[4..], &what));
            samples += 1;
        }
    }
    let expected_knots: usize = paths.iter().map(|p| p.knots().len()).sum();
    assert_eq!(knots, expected_knots);
    assert_eq!(samples, 5 * (expected_knots - paths.len()));
    eprintln!("{knots} knots, {samples} samples, largest error {worst:e}");
}

#[test]
fn degenerate_paths_are_rejected() {
    let o = Vec3::new(2.0, -1.0, 0.0);
    assert!(straight_line_path(o, o, 0).is_none());
    assert!(straight_line_path(o, Vec3::new(f64::NAN, 0.0, 0.0), 2).is_none());
    assert!(circle_path(Vec3::new(f64::INFINITY, 0.0, 0.0), 1.0, 1.0, true, 1).is_none());
    assert!(circle_path(o, 1.0, f64::NAN, true, 1).is_none());
    assert!(double_lane_change_path(o, f64::NAN, 1.0, 1.0, 1.0, true).is_none());
    assert!(straight_line_path(o, Vec3::ZERO, u32::MAX).is_none());
    assert!(circle_path(o, 1.0, 1.0, false, i32::MAX).is_none());
}
