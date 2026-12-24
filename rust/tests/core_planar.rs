//! Regenerate both traces with src/tests/rust/core-planar.sh.
use chrono_rs::math::{PlanarHull, Vec2};

fn rows(trace: &str) -> impl Iterator<Item = Vec<f64>> + '_ {
    trace
        .lines()
        .map(|line| line.split(',').map(|s| s.parse().unwrap()).collect())
}

fn compare(values: &[f64], expected: &[f64]) {
    assert_eq!(values.len(), expected.len());
    for (x, y) in values.iter().zip(expected) {
        assert!((x - y).abs() <= 3e-15 * y.abs().max(1.), "{x} vs {y}");
    }
}

#[test]
fn vector_operations_follow_chvector2d() {
    for row in rows(include_str!("core-planar.csv")) {
        let a = Vec2::new(row[0], row[1]);
        let b = Vec2::new(row[2], row[3]);
        let s = row[4];
        let mut out = Vec::new();
        for v in [a + b, a - b, a * b, a / b, -a, s * a, a / s] {
            out.extend([v.x, v.y]);
        }
        let mut unit = a;
        out.extend([
            a.dot(b),
            a.norm(),
            a.norm_squared(),
            a.norm_inf(),
            f64::from(unit.normalize()),
        ]);
        for v in [
            unit,
            a.orthogonal(),
            a.with_length(s),
            a.rotated(s),
            a.abs(),
        ] {
            out.extend([v.x, v.y]);
        }
        out.push(a.max_component() as f64);
        out.extend(
            [
                a == Vec2::ZERO,
                a == b,
                a.equals_within(b, s.abs()),
                a.all_lt(b),
                a.all_le(b),
                b.all_lt(a),
                b.all_le(a),
            ]
            .map(f64::from),
        );
        compare(&out, &row[5..]);
    }
    let mut v = Vec2::splat(1.);
    v[1] = 3.;
    v += Vec2::X;
    v *= Vec2::new(1., 2.);
    v /= 2.;
    assert_eq!([v[0], v[1]], [1., 3.]);
    assert!(!v.equals_within(Vec2::splat(1.), 2.));
    assert!(!v.all_lt(Vec2::new(1., 4.)));
    assert!(v.all_le(Vec2::new(1., 4.)));
}

#[test]
fn jarvis_replays_the_boundary_order_and_measures() {
    for row in rows(include_str!("planar-hull.csv")) {
        let n = row[0] as usize;
        let points: Vec<_> = row[1..=2 * n]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|a| Vec2::new(a[0], a[1]))
            .collect();
        let hull = PlanarHull::jarvis(&points).unwrap();
        // GRAHAM: the documented hull is the boundary of the wrapping method; the compiled
        // class leaves more than three points without a hull.
        assert_eq!(PlanarHull::graham(&points, false).unwrap(), hull);
        let compiled = PlanarHull::graham(&points, true).unwrap();
        if n > 3 {
            assert!(compiled.points.is_empty() && compiled.perimeter == 0. && compiled.area == 0.);
        } else {
            assert_eq!(compiled, hull);
        }
        let mut out = vec![hull.perimeter, hull.area, hull.points.len() as f64];
        for p in hull.points {
            out.extend([p.x, p.y]);
        }
        compare(&out, &row[2 * n + 1..]);
    }
    assert!(PlanarHull::jarvis(&[]).is_none());
    assert!(PlanarHull::graham(&[], true).is_none());
    assert!(PlanarHull::graham(&[Vec2::splat(f64::NAN)], false).is_none());
    assert!(PlanarHull::jarvis(&[Vec2::splat(f64::NAN)]).is_none());
    assert!(PlanarHull::jarvis(&[Vec2::ZERO, Vec2::splat(f64::MAX)]).is_none());
}
