use chrono_rs::integral::Integral;

#[test]
fn tabulated_values_and_numerical_derivatives_match_chrono() {
    let csv = include_str!("core-integral.csv");
    assert_eq!(csv.lines().count(), 84);
    for line in csv.lines() {
        let r: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let f = Integral::new(r[0], r[1], r[2] as usize, r[3], |x| r[4] + r[5] * x).unwrap();
        assert_eq!(f.sample(r[6]), r[7..], "{line}");
    }
}

#[test]
fn trapezoids_then_linear_interpolation() {
    let mut calls = 0;
    let f = Integral::new(0., 1., 3, 2., |x| {
        calls += 1;
        x * x
    })
    .unwrap();
    assert_eq!(calls, 4);
    assert_eq!(f.value(-0.1), 0.);
    assert_eq!(f.value(0.), 2.);
    assert_eq!(f.value(0.25), 2.03125);
    assert_eq!(f.value(1.), 2.375);
    assert_eq!(f.value(1.1), 0.);
    assert!(f.value(f64::NAN).is_nan());
    assert!(Integral::new(0., 1., 2, 0., |_| f64::NAN).is_none());
    assert!(Integral::new(0., 1., 1, 0., |x| x).is_none());
    assert!(Integral::new(1., 1., 2, 0., |x| x).is_none());
    assert!(Integral::new(1., 0., 2, 0., |x| x).is_none());
    assert!(Integral::new(0., 1., usize::MAX, 0., |x| x).is_none());
}
