use chrono_rs::motion_profile::{const_acc, fillet3};

#[test]
fn compares_motion_profiles_to_chrono() {
    let csv = include_str!("core-profile.csv");
    assert_eq!(csv.lines().count(), 60);
    for line in csv.lines() {
        let v: Vec<f64> = line.split(',').map(|n| n.parse().unwrap()).collect();
        assert_eq!(v.len(), 11);
        let sample = if v[0] == 0. {
            const_acc(v[6], v[1], v[2], v[3], v[4])
        } else {
            fillet3(v[6], v[1], v[2], v[3], v[4], v[5])
        };
        for (actual, expected) in sample.into_iter().zip(&v[7..]) {
            assert!((actual - expected).abs() < 5e-13, "{line}: {actual}");
        }
    }
}

#[test]
fn endpoints_and_invalid_ranges() {
    assert_eq!(const_acc(0.5, 1., 0.5, 0.5, 1.), [0.5, 2., 0., 0.]);
    assert_eq!(fillet3(0., 1., 2., 3., -4., 5.), [2., 0., 0., 0.]);
    assert_eq!(fillet3(1., 1., 2., 3., -4., 5.), [3., 0., 0., 0.]);
    for values in [
        const_acc(1., 1., 0., 0.5, 1.),
        const_acc(0., 1., 0.75, 0.5, 1.),
        const_acc(0., 1., 0.5, 0.5, 0.),
        fillet3(0., -1., 1., 1., 1., 1.),
        fillet3(f64::NAN, 1., 1., 1., 1., 1.),
    ] {
        assert!(values.into_iter().all(f64::is_nan));
    }
}
