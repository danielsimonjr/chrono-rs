use chrono_rs::{
    line_spline::{Line, LineBSpline},
    math::Vec3,
    nurbs::Nurbs,
};

fn check(curve: &impl Line, tangent: impl Fn(f64) -> Option<Vec3>, row: &[f64]) {
    let t = row[1];
    let p = curve.evaluate(t).unwrap();
    let v = tangent(t).unwrap();
    let proj = curve.nearest(Vec3::new(0.3, 0.6, 0.25), 1e-4).unwrap();
    let values = [
        p.x,
        p.y,
        p.z,
        v.x,
        v.y,
        v.z,
        curve.sampled_length(4).unwrap(),
        proj.parameter,
        f64::from(proj.converged),
    ];
    assert_eq!(row.len(), values.len() + 2);
    for (a, b) in values.iter().zip(&row[2..]) {
        assert!((a - b).abs() < 1e-12, "{a} vs {b} at {row:?}");
    }
}

#[test]
fn open_closed_reopened_and_rational() {
    let points = vec![
        Vec3::ZERO,
        Vec3::new(1., 1., 0.),
        Vec3::new(1., 2., 1.),
        Vec3::new(2., 1., 3.),
        Vec3::new(4., 2., -1.),
        Vec3::new(5., 0., 1.),
    ];
    let knots = Some(vec![-2., -2., -2., -2., 1., 1., 4., 4., 4., 4.]);
    let curves = [
        LineBSpline::new(1, vec![-Vec3::X, Vec3::X], None, false).unwrap(),
        LineBSpline::new(3, points.clone(), knots.clone(), false).unwrap(),
        LineBSpline::new(3, points.clone(), knots, true).unwrap(),
        LineBSpline::new(3, points, None, false).unwrap(),
    ];
    let arc = Nurbs::new(
        2,
        vec![Vec3::X, Vec3::X + Vec3::Y, Vec3::Y],
        None,
        Some(vec![1., std::f64::consts::FRAC_1_SQRT_2, 1.]),
    )
    .unwrap();
    let csv = include_str!("core-line.csv");
    assert_eq!(csv.lines().count(), 61);
    for line in csv.lines() {
        let row: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        if row[0] == 4. {
            check(&arc, |t| arc.tangent(t), &row);
        } else {
            let curve = &curves[row[0] as usize];
            check(curve, |t| curve.tangent(t), &row);
        }
    }
    assert_eq!(curves[2].evaluate(1.), curves[2].evaluate(0.));
    assert_eq!(curves[2].complexity(), 9);
    assert_eq!(curves[0].nearest(Vec3::ZERO, 0.).unwrap().parameter, 0.5);
}

#[test]
fn rejects_bad_inputs() {
    let points = vec![Vec3::X, Vec3::Y];
    assert!(LineBSpline::new(2, points.clone(), None, true).is_none());
    assert!(LineBSpline::new(1, points.clone(), Some(vec![1.; 4]), true).is_none());
    let line = LineBSpline::new(1, points, None, false).unwrap();
    assert!(line.evaluate(f64::NAN).is_none());
    assert!(line.sampled_length(0).is_none());
    assert!(line.sampled_length(usize::MAX).is_none());
    assert!(line.nearest(Vec3::X, -1.).is_none());
}
