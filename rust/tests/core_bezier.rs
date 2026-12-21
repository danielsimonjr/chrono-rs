//! Replay ChBezierCurve and ChBezierCurveTracker with C++ JSON control polygons.
use chrono_rs::{curve::BezierCurve, math::Vec3};

const RECORDS: [&str; 6] = [
    include_str!("core-bezier-0.json"),
    include_str!("core-bezier-1.json"),
    include_str!("core-bezier-2.json"),
    include_str!("core-bezier-3.json"),
    include_str!("core-bezier-4.json"),
    include_str!("core-bezier-5.json"),
];
fn closed(id: usize) -> bool {
    matches!(id, 1 | 4 | 5)
}

fn replay(id: usize, c: &BezierCurve, regenerated: bool) -> usize {
    let mut segment = c.seed_segment(c.point(0).unwrap()).unwrap();
    let mut count = 0;
    let mut max: f64 = 0.;
    for line in include_str!("core-bezier.csv").lines() {
        let row: Vec<f64> = line.split(',').map(|v| v.parse().unwrap()).collect();
        assert_eq!(row.len(), 37);
        if row[0] as usize != id {
            continue;
        }
        let i = row[1] as usize;
        let query = Vec3::new(row[3], row[4], row[5]);
        let global = c.sample(row[6]).unwrap();
        let local = c.sample_segment(i, row[2]).unwrap();
        let project = c.project_segment(i, query).unwrap();
        let (tracked, flag) = c.track_segment(segment, query).unwrap();
        segment = tracked.segment;
        assert_eq!(f64::from(flag), row[23]);
        let mut actual = Vec::new();
        let xyz = |v: Vec3| [v.x, v.y, v.z];
        for v in [
            global.position,
            local.position,
            local.derivative,
            local.second_derivative,
        ] {
            actual.extend(xyz(v));
        }
        actual.push(project.t);
        actual.extend(xyz(project.position));
        actual.push(f64::from(flag));
        actual.extend(xyz(tracked.position));
        actual.push(tracked.curvature().unwrap());
        for axis in tracked.tracker_axes().unwrap() {
            actual.extend(xyz(axis));
        }
        assert_eq!(actual.len(), 30);
        for (j, (got, want)) in actual.iter().zip(&row[7..]).enumerate() {
            let e = (got - want).abs();
            max = max.max(e);
            // A fresh natural spline solves for knot slopes. Its final
            // near-zero curvature magnifies roundoff in the N and B axes.
            let tol = if regenerated && flag != 0 && j >= 24 {
                2e-10
            } else {
                1e-12
            };
            assert!(
                e < tol,
                "case {id} sample {count} column {} {got} vs {want}",
                j + 7
            );
        }
        count += 1;
    }
    eprintln!("Bézier {id} maximum error {max:e}");
    count
}

#[test]
fn chrono_paths_and_tracking() {
    let mut total = 0;
    for (id, &json) in RECORDS.iter().enumerate() {
        let (name, curve) = BezierCurve::from_json(json, closed(id)).unwrap();
        assert_eq!(name, "guide");
        assert_eq!(curve.is_closed(), closed(id));
        assert_eq!(curve.segment_count(), [3, 4, 2, 1, 3, 3][id]);
        assert_eq!(curve.points().len(), curve.segment_count() + 1);
        assert_eq!(curve.point(curve.points().len()), None);
        let rewritten = curve.to_json(&name).unwrap();
        let (_, restored) = BezierCurve::from_json(&rewritten, closed(id)).unwrap();
        assert_eq!(restored.knots(), curve.knots());
        assert_eq!(restored.to_json(&name).unwrap(), rewritten);
        total += replay(id, &restored, false);
        // The nine-column output contains all control points even when
        // closure was applied before export.
        let mut imported = BezierCurve::parse(&curve.to_text(), false).unwrap();
        assert_eq!(imported.knots(), curve.knots());
        if id == 2 || id == 5 {
            let explicit =
                BezierCurve::with_controls(curve.knots()[..3].to_vec(), closed(id)).unwrap();
            assert_eq!(explicit.knots(), curve.knots());
            assert_ne!(curve.knots()[0][1], curve.knots()[0][0]);
        } else {
            let natural = BezierCurve::new(curve.points().collect(), closed(id)).unwrap();
            for (got, want) in natural
                .knots()
                .iter()
                .flatten()
                .zip(curve.knots().iter().flatten())
            {
                assert!((*got - *want).norm() < 1e-13);
            }
            replay(id, &natural, true);
        }
        imported.set_points(curve.knots()[..2].to_vec()).unwrap();
        assert_eq!(imported.segment_count(), 1);
        assert!(imported.set_points(vec![[Vec3::X; 3]]).is_none());
        assert!(imported
            .set_points(vec![[Vec3::X * f64::NAN; 3]; 2])
            .is_none());
        assert_eq!(imported.knots(), &curve.knots()[..2]);
    }
    assert_eq!(total, 70);
}

#[test]
fn closures_and_validation() {
    let input = RECORDS[4];
    let (_, c) = BezierCurve::from_json(input, true).unwrap();
    assert_eq!(c.seed_segment(c.point(3).unwrap()), Some(2));
    assert!(c.project_segment(3, Vec3::X).is_none());
    assert!(c.track_segment(0, Vec3::X * f64::NAN).is_none());
    assert!(c.seed_segment(Vec3::X * f64::INFINITY).is_none());
    let json = c.to_json("a \"b\"").unwrap();
    assert_eq!(BezierCurve::from_json(&json, false).unwrap().0, "a \"b\"");
    assert!(c.to_json("").is_none());
    assert!(c.to_json(&"x".repeat(1025)).is_none());
    for bad in [
        json.replace("m_points", "m_wrong"),
        json.replace("m_inCV", "m_outCV"),
        json.replace("m_maxNumIters\":50", "m_maxNumIters\":51"),
        json.replace("ChVector3IdEE\":0", "ChVector3IdEE\":2"),
        json.replace("ChBezierCurveE\":0", "ChBezierCurveE\":1"),
        json.replace("m_paramTol", "x"),
    ] {
        assert_ne!(json, bad);
        assert!(BezierCurve::from_json(&bad, false).is_none());
    }
    // The C++ forward-seam branch indexes past the last segment.
    // Rust wraps to zero in both tracking directions.
    let (_, looped) = BezierCurve::from_json(RECORDS[1], true).unwrap();
    for (i, j, t) in [(3, 0, 0.02), (0, 3, 0.98)] {
        let query = looped.sample_segment(j, t).unwrap().position;
        let (hit, flag) = looped.track_segment(i, query).unwrap();
        assert_eq!((hit.segment, flag), (j, 0));
    }
}
