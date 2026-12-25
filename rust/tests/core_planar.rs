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
        let hull = PlanarHull::jarvis(&points, true).unwrap();
        // GRAHAM gives the vertices of the wrapped boundary, unless all points lie on one line.
        let graham = PlanarHull::graham(&points, false).unwrap();
        if hull.area > 0. {
            compare(
                &[graham.perimeter, graham.area],
                &[hull.perimeter, hull.area],
            );
            assert!(graham.points.iter().all(|p| hull.points.contains(p)));
            // The documented JARVIS holds the same boundary points; only edge points can move.
            let documented = PlanarHull::jarvis(&points, false).unwrap();
            compare(
                &[documented.perimeter, documented.area],
                &[hull.perimeter, hull.area],
            );
            assert_eq!(documented.points.len(), hull.points.len());
            assert!(hull.points.iter().all(|p| documented.points.contains(p)));
        }
        let mut out = vec![hull.perimeter, hull.area, hull.points.len() as f64];
        for p in hull.points {
            out.extend([p.x, p.y]);
        }
        compare(&out, &row[2 * n + 1..]);
    }
    assert!(PlanarHull::jarvis(&[], true).is_none());
    assert!(PlanarHull::jarvis(&[Vec2::splat(f64::NAN)], true).is_none());
    assert!(PlanarHull::jarvis(&[Vec2::ZERO, Vec2::splat(f64::MAX)], true).is_none());
}

fn hull(points: &[[f64; 2]]) -> PlanarHull {
    let points: Vec<_> = points.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    PlanarHull::graham(&points, false).unwrap()
}

// The compiled hulls of both methods: JARVIS closes early on repeated and collinear points, and
// GRAHAM gives no hull above three points.
#[test]
fn compiled_methods_match_chrono() {
    let mut count = 0;
    for row in rows(include_str!("planar-hull-methods.csv")) {
        let n = row[1] as usize;
        let points: Vec<_> = row[2..2 + 2 * n]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|a| Vec2::new(a[0], a[1]))
            .collect();
        let hull = if row[0] == 0. {
            PlanarHull::jarvis(&points, true)
        } else {
            PlanarHull::graham(&points, true)
        };
        let hull = hull.unwrap();
        let mut out = vec![hull.perimeter, hull.area, hull.points.len() as f64];
        for p in &hull.points {
            out.extend([p.x, p.y]);
        }
        compare(&out, &row[2 + 2 * n..]);
        if n <= 3 {
            assert_eq!(PlanarHull::graham(&points, false).unwrap(), hull);
        }
        count += 1;
    }
    assert_eq!(count, 18);
}

// Analytic hulls of the documented Graham scan.
#[test]
fn graham_gives_the_vertices_of_repeated_and_collinear_points() {
    let square = [[0., 0.], [1., 0.], [1., 1.], [0., 1.], [0., 0.]].map(|p| Vec2::new(p[0], p[1]));
    for points in [
        &[[1., 1.], [0., 1.], [1., 0.], [0., 0.]][..],
        // Repeated corners, a repeated edge point and an interior point.
        &[
            [0., 0.],
            [0., 0.],
            [1., 0.],
            [1., 1.],
            [0., 1.],
            [1., 1.],
            [0.5, 0.],
            [0.5, 0.],
            [0.25, 0.5],
            [-0., 0.],
        ],
    ] {
        let hull = hull(points);
        assert_eq!(hull.points, square);
        assert_eq!((hull.perimeter, hull.area), (4., 1.));
    }
    // Points on one line: the ends and the way back.
    let line = hull(&[[1., 0.], [3., 0.], [0., 0.], [2., 0.], [3., 0.]]);
    assert_eq!(line.points, [Vec2::ZERO, Vec2::new(3., 0.), Vec2::ZERO]);
    assert_eq!((line.perimeter, line.area), (6., 0.));
    let line = hull(&[[4., 1.], [4., -2.], [4., 0.], [4., 5.]]);
    assert_eq!((line.perimeter, line.area), (14., 0.));
    let point = hull(&[[4., 5.]; 5]);
    assert_eq!(point.points, [Vec2::new(4., 5.)]);
    assert_eq!((point.perimeter, point.area), (0., 0.));
    for quirks in [false, true] {
        assert!(PlanarHull::graham(&[], quirks).is_none());
        assert!(PlanarHull::graham(&[Vec2::splat(f64::NAN); 5], quirks).is_none());
        assert!(PlanarHull::graham(&[Vec2::splat(f64::NAN)], quirks).is_none());
    }
    let far = [[0., 0.], [f64::MAX, 0.], [0., f64::MAX], [1., 1.]];
    let far = far.map(|p| Vec2::new(p[0], p[1]));
    assert!(PlanarHull::graham(&far, false).is_none());
}

// Analytic boundaries of the documented wrapping method, where the compiled one leaves out the
// vertex (2, 0) or closes early (planar-hull-methods.csv).
#[test]
fn jarvis_gives_every_boundary_point_in_order() {
    let v =
        |points: &[[f64; 2]]| -> Vec<_> { points.iter().map(|p| Vec2::new(p[0], p[1])).collect() };
    let square = v(&[
        [2., 1.5],
        [0., 0.],
        [1., 0.],
        [2., 0.],
        [2., 2.],
        [0., 2.],
        [1., 2.],
        [1., 1.],
        [2., 0.5],
        [1., 0.],
        [0., 0.],
    ]);
    let hull = PlanarHull::jarvis(&square, false).unwrap();
    let boundary = v(&[
        [0., 0.],
        [1., 0.],
        [2., 0.],
        [2., 0.5],
        [2., 1.5],
        [2., 2.],
        [1., 2.],
        [0., 2.],
        [0., 0.],
    ]);
    assert_eq!(hull.points, boundary);
    assert_eq!((hull.perimeter, hull.area), (8., 4.));
    let line = PlanarHull::jarvis(&v(&[[1., 0.], [0., 0.], [3., 0.], [2., 0.]]), false).unwrap();
    assert_eq!(
        line.points,
        v(&[[0., 0.], [1., 0.], [2., 0.], [3., 0.], [0., 0.]])
    );
    assert_eq!((line.perimeter, line.area), (6., 0.));
    let point = PlanarHull::jarvis(&[Vec2::Y; 4], false).unwrap();
    assert_eq!((point.points, point.perimeter), (vec![Vec2::Y], 0.));
    assert!(PlanarHull::jarvis(&[Vec2::splat(f64::NAN); 4], false).is_none());
    assert!(PlanarHull::jarvis(&[], false).is_none());
    // The bound on point visits: 4096 points of a parabola are all vertices.
    let parabola = |n: usize| -> Vec<_> {
        let x = |i: usize| i as f64 / 64.;
        (0..n).map(|i| Vec2::new(x(i), x(i) * x(i))).collect()
    };
    assert!(PlanarHull::jarvis(&parabola(2895), false).is_some());
    assert!(PlanarHull::jarvis(&parabola(2896), false).is_none());
}

#[test]
fn many_points_on_a_line_take_linear_time() {
    // The largest number that the browser interface accepts, each point given twice.
    let n = 1 << 15;
    let points: Vec<Vec2> = (0..2 * n).map(|i| Vec2::new((i % n) as f64, 0.)).collect();
    let hull = PlanarHull::jarvis(&points, false).unwrap();
    let ordered = (0..n).chain([0]).map(|i| Vec2::new(i as f64, 0.));
    assert!(hull.points.iter().copied().eq(ordered));
    assert_eq!((hull.perimeter, hull.area), (2. * (n - 1) as f64, 0.));
}

#[test]
fn hull_of_signed_zeros_and_of_points_near_an_edge() {
    let v = |x, y| Vec2::new(x, y);
    // -0 and 0 are one abscissa: the leftmost, lowest point is (0, -1).
    let zeros = [v(-0., 1.), v(0., -1.), v(-0., 0.), v(2., 0.), v(0., 0.)];
    let hull = PlanarHull::graham(&zeros, false).unwrap();
    assert_eq!(hull.points, [v(0., -1.), v(2., 0.), v(0., 1.), v(0., -1.)]);
    let hull = PlanarHull::jarvis(&zeros, false).unwrap();
    let edge = [v(0., -1.), v(2., 0.), v(0., 1.), v(0., 0.), v(0., -1.)];
    assert_eq!(hull.points, edge);
    // Twice the area of the triangle of (0, 0), (1, -1) and a point `gap` above the middle of
    // that edge is `gap`: on the edge below the threshold of 1e-10, inside above it.
    for (gap, on_edge) in [(5e-11, true), (2e-10, false)] {
        let near = v(0.5, -0.5 + gap);
        let square = [v(0., 0.), v(1., -1.), v(2., 0.), v(1., 1.), near];
        let hull = PlanarHull::jarvis(&square, false).unwrap();
        assert_eq!(hull.points.contains(&near), on_edge, "{gap}");
    }
}
