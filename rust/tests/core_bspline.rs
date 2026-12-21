//! Scalar ChFunctionBSpline reference from src/tests/rust/core-bspline.sh.
use chrono_rs::spline_function::BSpline;

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 2e-11 * expected.abs().max(1.),
        "{actual} vs {expected}"
    );
}

fn curves() -> [BSpline; 7] {
    [
        BSpline::new(1, vec![0., 1., -1., 2., -2.], None).unwrap(),
        BSpline::new(3, vec![0.75, -1., 0.125, 1.5, -0.5, 2., -1.5], None).unwrap(),
        BSpline::new(
            3,
            vec![-1., 1.5, 2., -3., 0., 2., 0.25],
            Some(vec![-2., -2., -2., -2., -0.5, 0.25, 0.25, 2., 2., 2., 2.]),
        )
        .unwrap(),
        BSpline::new(
            4,
            vec![-1., 0., 3., 1., -2., 0.5],
            Some(vec![-6., -3., -2., -1., 0., 1., 2., 3., 4., 6., 8.]),
        )
        .unwrap(),
        BSpline::interpolate(
            3,
            &[(0.5, 0, 0.25), (0.5, 1, 2.), (0.5, 2, -3.), (0.5, 3, 6.)],
            None,
        )
        .unwrap(),
        // Recover x^3 from unordered rows and two interior knots.
        BSpline::interpolate(
            3,
            &[
                (1., 1, 3.),
                (0.625, 0, 0.625_f64.powi(3)),
                (0., 0, 0.),
                (0.25, 0, 0.25_f64.powi(3)),
                (1., 0, 1.),
                (0., 1, 0.),
            ],
            Some(vec![0., 0., 0., 0., 0.25, 0.625, 1., 1., 1., 1.]),
        )
        .unwrap(),
        BSpline::new(
            2,
            vec![1., 0., 2., 3., -1., 1.],
            Some(vec![0., 0., 0., 0.5, 0.5, 0.5, 1., 1., 1.]),
        )
        .unwrap(),
    ]
}

#[test]
fn control_polygons_and_first_three_derivatives_match_chrono() {
    let mut rows = include_str!("core-bspline.csv").lines();
    for (id, spline) in curves().iter().enumerate() {
        let n = spline.control_points().len();
        let abscissae = spline.abscissae();
        assert_eq!(abscissae.len(), n);
        assert_eq!(spline.knots().len(), n + spline.degree() + 1);
        let [start, end] = spline.domain();
        for i in 0..21 {
            let row: Vec<f64> = rows
                .next()
                .unwrap()
                .split(',')
                .map(|v| v.parse().unwrap())
                .collect();
            assert_eq!(row.len(), 8);
            assert_eq!(row[0], id as f64);
            assert_eq!(row[1], start + (end - start) * (i as f64 - 2.) / 16.);
            for (order, &value) in row[2..6].iter().enumerate() {
                close(spline.evaluate(row[1], order).unwrap(), value);
            }
            close(spline.control_points()[i % n], row[6]);
            close(abscissae[i % n], row[7]);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn defaults_internal_break_and_large_greville_coordinates() {
    let [linear, _, _, _, _, _, jump] = curves();
    assert_eq!(linear.knots(), &[0., 0., 0.25, 0.5, 0.75, 1., 1.]);
    assert_eq!(linear.evaluate(0.25, 1), Some(-8.));
    assert_eq!(linear.evaluate(-0.5, 0), Some(-2.));
    assert_eq!(jump.evaluate(0.5, 0), Some(3.));
    assert_eq!(jump.evaluate(0.5, 1), Some(-16.));
    assert_eq!(jump.evaluate(0.5, 1024), Some(0.));
    let end = f64::MAX;
    let large = BSpline::new(2, vec![1., 2., 3.], Some(vec![0., 0., 0., end, end, end])).unwrap();
    assert_eq!(large.abscissae(), [0., end / 2., end]);
}

#[test]
fn invalid_data_and_singular_constraint_rows_are_rejected() {
    assert!(BSpline::new(0, vec![0.], None).is_none());
    assert!(BSpline::new(2, vec![0., 1.], None).is_none());
    assert!(BSpline::new(1, vec![0., f64::NAN], None).is_none());
    assert!(BSpline::new(1, vec![0., 1.], Some(vec![0., 1., 0., 1.])).is_none());
    assert!(BSpline::new(1, vec![0., 1.], Some(vec![0., 1.])).is_none());
    let spline = BSpline::new(1, vec![1., 2.], None).unwrap();
    assert!(spline.evaluate(0., 1025).is_none());
    assert!(spline.evaluate(f64::INFINITY, 0).is_none());
    for row in [
        (0., 0, 1.),
        (0., 0, 2.),
        (0.5, 2, 0.),
        (-0.1, 0, 0.),
        (f64::NAN, 0, 0.),
        (1., 0, f64::INFINITY),
    ] {
        assert!(BSpline::interpolate(1, &[(0., 0, 1.), row], None).is_none());
    }
    assert!(BSpline::interpolate(1, &[(0., 1, 1.), (1., 1, 1.)], None).is_none());
    assert!(BSpline::interpolate(1, &vec![(0., 0, 0.); 4097], None).is_none());
}
