//! ChLineBSpline and ChLineNurbs defaults, SetClosed, knot maps and layout.
use chrono_rs::{
    line_spline::{Line, LineBSpline},
    math::Vec3,
    nurbs::Nurbs,
};

// Evaluations and maps are closed-form sums: 1e-12 absolute, relative to
// tangents of order 50 on the closed cubic. Knots, counts and projection
// parameters are exact.
const TOL: f64 = 1e-12;

fn bsplines() -> [LineBSpline; 4] {
    let points = vec![
        Vec3::ZERO,
        Vec3::new(1., 1., 0.),
        Vec3::new(1., 2., 1.),
        Vec3::new(2., 1., 3.),
        Vec3::new(4., 2., -1.),
        Vec3::new(5., 0., 1.),
    ];
    let knots = vec![-2., -2., -2., -2., 1., 1., 4., 4., 4., 4.];
    let open = LineBSpline::new(3, points, Some(knots), false).unwrap();
    let mut closed = open.clone();
    assert!(closed.set_closed(true));
    let mut reopened = closed.clone();
    assert!(reopened.set_closed(false));
    [LineBSpline::default(), open, closed, reopened]
}

fn nurbs() -> [Nurbs; 3] {
    let arc = Nurbs::new(
        2,
        vec![
            Vec3::X,
            Vec3::new(1., 1., 0.),
            Vec3::new(0., 1., 0.5),
            Vec3::new(-1., 1., 1.),
        ],
        Some(vec![0., 0., 0., 0.5, 2., 2., 2.]),
        Some(vec![1., 0.5, 2., 1.]),
    )
    .unwrap();
    let mut closed = arc.clone();
    closed.set_closed(true);
    [Nurbs::default(), arc, closed]
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() <= TOL * b.abs().max(1.), "{a} vs {b}");
}

#[test]
fn matches_chrono() {
    let b = bsplines();
    let n = nurbs();
    let rows: Vec<Vec<f64>> = include_str!("core-line-spline.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 73);
    for r in &rows {
        let id = r[1] as usize;
        let (line, basis, points, nurbs): (&dyn Line, _, _, _) = if id < 4 {
            (&b[id], b[id].basis(), b[id].points(), None)
        } else {
            let c = &n[id - 4];
            (c, c.basis(), c.points(), Some(c))
        };
        match r[0] as usize {
            0 => {
                let t = r[2];
                let (p, v) = match nurbs {
                    Some(c) => match (c.evaluate(t), c.tangent(t)) {
                        (Some(p), Some(v)) => (p, v),
                        // Nurbs is defined on [0,1]; C++ extrapolates. The
                        // C++ sum of ChLineNurbs over the rational basis of
                        // ChBasisToolsNurbs reproduces those samples.
                        _ => {
                            assert!(!(0. ..=1.).contains(&t), "{r:?}");
                            let u = basis.knot_from_u(t).unwrap();
                            let (first, rows) = basis.rational(u, c.weights(), 1).unwrap();
                            let sum = |row: &[f64]| {
                                row.iter()
                                    .zip(&points[first..])
                                    .fold(Vec3::ZERO, |a, (&r, &p)| a + p * r)
                            };
                            (sum(&rows[0]), sum(&rows[1]))
                        }
                    },
                    None => (b[id].evaluate(t).unwrap(), b[id].tangent(t).unwrap()),
                };
                for (x, y) in [p.x, p.y, p.z, v.x, v.y, v.z].into_iter().zip(&r[3..9]) {
                    near(x, *y);
                }
            }
            1 => {
                near(basis.u_from_knot(r[2]).unwrap(), r[3]);
                near(basis.knot_from_u(r[2]).unwrap(), r[4]);
            }
            _ => {
                assert_eq!(basis.degree() as f64, r[2]);
                assert_eq!(points.len() as f64, r[3]);
                assert_eq!(f64::from(line.is_closed()), r[4]);
                assert_eq!(line.complexity() as f64, r[5]);
                near(line.sampled_length(1).unwrap(), r[6]);
                let best = line.nearest(Vec3::new(0.3, 0.6, 0.25), 1e-4).unwrap();
                assert_eq!(best.parameter, r[7]);
                assert_eq!(f64::from(best.converged), r[8]);
                assert_eq!(basis.knots(), &r[9..]);
                if let Some(c) = nurbs {
                    assert_eq!(c.weights().len(), points.len());
                }
            }
        }
    }
}

#[test]
fn closing_round_trip_and_rejections() {
    let [_, open, closed, reopened] = bsplines();
    // Closing repeats the first degree controls; reopening drops them.
    assert_eq!(closed.points()[6..], open.points()[..3]);
    assert_eq!(reopened.points(), open.points());
    let mut same = closed.clone();
    assert!(same.set_closed(true));
    assert_eq!(same, closed);
    assert_eq!(open.basis().knot_from_u(f64::NAN), None);
    assert_eq!(open.basis().u_from_knot(f64::INFINITY), None);
    let mut line = LineBSpline::default();
    assert!(line.set_closed(true));
    assert_eq!(line.points().len(), 3);
    assert!(line.set_closed(false));
    assert_eq!(line, LineBSpline::default());
    let mut arc = Nurbs::default();
    arc.set_closed(true);
    assert!(arc.is_closed());
    assert_eq!(arc.evaluate(1.25), None);
}
