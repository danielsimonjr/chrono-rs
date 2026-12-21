//! Compare to ChCubicSpline in src/tests/rust/core-cubic.sh.
use chrono_rs::cubic_spline::{Boundary, CubicSpline};

#[test]
fn every_boundary_combination_matches_chrono() {
    let mut rows = include_str!("core-cubic.csv").lines();
    for (t, y) in [
        (&[-1., 2.][..], &[3., -1.][..]),
        (&[-2., -0.75, 0., 0.25, 2.5], &[1., -3., 0.125, 4., 2.]),
    ] {
        let conditions = |v| [Boundary::Default, Boundary::First(v), Boundary::Second(v)];
        for (l, left) in conditions(1.25).into_iter().enumerate() {
            for (r, right) in conditions(-2.5).into_iter().enumerate() {
                let spline = CubicSpline::with_boundaries(t, y, left, right).unwrap();
                for _ in 0..2 * t.len() - 1 {
                    let row: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|v| v.parse().unwrap())
                        .collect();
                    assert_eq!(row.len(), 9);
                    assert_eq!(row[..3], [t.len() as f64, l as f64, r as f64]);
                    let out = spline.evaluate(row[5]).unwrap();
                    for (v, w) in out.iter().zip(&row[6..]) {
                        assert!((v - w).abs() < 1e-12, "{row:?} vs {out:?}");
                    }
                }
            }
        }
    }
    assert_eq!(rows.next(), None);
}

#[test]
fn independent_curvatures_reproduce_a_cubic() {
    let t = [0., 0.5, 2.];
    let y = [0., 0.125, 8.];
    let (left, right) = (Boundary::Second(0.), Boundary::Second(12.));
    // This checkout's right SECOND_BC reads the left parameter instead.
    let chrono = CubicSpline::with_boundaries(&t, &y, left, right).unwrap();
    assert!(chrono.evaluate(2.).unwrap()[2].abs() < 1e-12);
    let independent = CubicSpline::with_independent_boundaries(&t, &y, left, right).unwrap();
    for x in [0., 0.125, 0.5, 1.25, 2.] {
        let [v, d, dd] = independent.evaluate(x).unwrap();
        assert!((v - x * x * x).abs() < 1e-12);
        assert!((d - 3. * x * x).abs() < 1e-12);
        assert!((dd - 6. * x).abs() < 1e-12);
    }
}

#[test]
fn rejects_invalid_samples_conditions_and_extrapolation() {
    let y = [0., 1.];
    for t in [
        &[][..],
        &[1.],
        &[1., 1.],
        &[1., 0.],
        &[0., f64::NAN],
        &[0., 1e-300],
        &[-f64::MAX, f64::MAX],
    ] {
        assert!(CubicSpline::new(t, &y).is_none());
    }
    assert!(CubicSpline::new(&y, &[0., f64::INFINITY]).is_none());
    assert!(
        CubicSpline::with_boundaries(&y, &y, Boundary::Default, Boundary::Second(f64::NAN))
            .is_none()
    );
    let spline = CubicSpline::new(&y, &y).unwrap();
    for x in [-0.01, 1.01, f64::NAN, f64::INFINITY] {
        assert_eq!(spline.evaluate(x), None);
    }
}
