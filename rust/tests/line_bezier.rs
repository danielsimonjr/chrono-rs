//! ChLineBezier wrapper behavior from line-bezier.sh.
use chrono_rs::{curve::BezierCurve, line_bezier::LineBezier, line_spline::Line, math::Vec3};

const RECORDS: [&str; 3] = [
    include_str!("line-bezier-0.json"),
    include_str!("line-bezier-1.json"),
    include_str!("line-bezier-2.json"),
];

fn explicit(closed: bool) -> LineBezier {
    let v = Vec3::new;
    let knots = vec![
        [Vec3::ZERO, v(0., 1., 2.), v(0., 0., 5.)],
        [v(2., 1., 0.25), v(1., -3., -2.), v(4., 4., 0.)],
        [v(1., 2., 0.5), v(-2., 2., 0.75), v(1., 2., 3.)],
    ];
    LineBezier::new(BezierCurve::with_controls(knots, closed).unwrap())
}

#[test]
fn control_polygon_and_file_paths() {
    let lines = [
        explicit(false),
        explicit(true),
        LineBezier::parse(include_str!("line-bezier.txt")).unwrap(),
    ];
    let restored = RECORDS.map(|text| LineBezier::from_archive(text).unwrap());
    let mut counts = [0; 3];
    for row in include_str!("line-bezier.csv").lines() {
        let v: Vec<f64> = row.split(',').map(|s| s.parse().unwrap()).collect();
        assert_eq!(v.len(), 20);
        let i = v[0] as usize;
        counts[i] += 1;
        let u = v[1];
        let p = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        for curve in [&lines[i], &restored[i]] {
            assert_eq!(curve.complexity(), v[2] as usize);
            assert_eq!(curve.is_closed(), v[3] != 0.);
            assert!((curve.sampled_length(1).unwrap() - v[4]).abs() < 1e-14);
            assert!((curve.sampled_length(8).unwrap() - v[5]).abs() < 1e-13);
            assert_eq!(curve.knot_bounds().min, p(6));
            assert_eq!(curve.knot_bounds().max, p(9));
            assert!((curve.evaluate(u).unwrap() - p(12)).norm() < 2e-15);
            let tangent = curve.tangent(u).unwrap();
            if i == 2 {
                // Roundoff in the fitted handles is amplified by 1e8.
                assert!((tangent - p(15)).norm() < 3e-8);
            } else {
                assert_eq!(tangent, p(15));
            }
            let hit = curve.nearest(Vec3::new(u, 0.2, 0.1), 2e-5).unwrap();
            assert!((hit.parameter - v[18]).abs() < 1e-14);
            assert_eq!(hit.converged, v[19] != 0.);
        }
    }
    assert_eq!(counts, [9; 3]);
    assert!(lines[0].evaluate(0.125).unwrap().z > lines[0].knot_bounds().max.z);
    assert!(lines[1].path().is_closed());
    assert!(!lines[1].is_closed());
    assert_eq!(lines[1].evaluate(0.), lines[1].evaluate(1.));
    assert!(lines[0].curve_distance(&lines[2], 8).unwrap().mean > 0.);
    assert!(lines[0].evaluate(f64::NAN).is_none());
}

#[test]
fn pointer_archive() {
    for row in RECORDS {
        let line = LineBezier::from_archive(row).unwrap();
        let copy = line.clone();
        assert!(std::ptr::eq(copy.path(), line.path()));
        let text = line.to_archive().unwrap();
        let restored = LineBezier::from_archive(&text).unwrap();
        assert_eq!(line.path().knots(), restored.path().knots());
        for key in [
            "_object_ID",
            "complexityU",
            "_version_ChLineBezier",
            "LINE_BEZIER",
            "m_points",
            "m_paramTol",
        ] {
            assert!(LineBezier::from_archive(&text.replace(key, "unsupported")).is_none());
        }
        assert!(LineBezier::from_archive(&text.replace("1000000001", "12")).is_none());
        assert!(LineBezier::from_archive(&text.replace("false", "true")).is_none());
    }
}
