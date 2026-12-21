//! Replay ChFunctionConstJerk reference profiles, including exact phase boundaries.
use chrono_rs::constant_jerk::ConstantJerk;

#[test]
fn chrono_profiles() {
    let mut rows = 0;
    for line in include_str!("core-jerk.csv").lines() {
        rows += 1;
        let r: Vec<f64> = line
            .split(',')
            .map(|value| value.parse().unwrap())
            .collect();
        assert_eq!(r.len(), 26);
        let make = if r[0] == 0. {
            ConstantJerk::prescribed
        } else {
            ConstantJerk::limited
        };
        let motion = make(r[1], r[2], r[3], r[4], r[5], r[6], r[7]);
        assert_eq!(motion.is_some(), r[8] != 0.);
        let Some(m) = motion else {
            continue;
        };
        // Sample the exact endpoint on each platform despite cbrt roundoff.
        let t = if r[21] == r[9] { m.duration() } else { r[21] };
        let values = m
            .times()
            .into_iter()
            .chain(m.limits())
            .chain(m.reached())
            .chain(m.sample(t));
        for (actual, &expected) in values.zip(r[9..21].iter().chain(&r[22..])) {
            assert!(
                (actual - expected).abs() < 2e-12,
                "{actual} vs {expected} in {line}"
            );
        }
    }
    assert_eq!(rows, 173);
}

#[test]
fn derivatives_and_invalid_parameters() {
    let m = ConstantJerk::limited(2., 11., 0.5, 1.75, 2., 2., 8.).unwrap();
    for t in [0.125, 0.5, 0.875, 2., 4.625, 4.875] {
        let h = 1e-5;
        let before = m.sample(t - h);
        let after = m.sample(t + h);
        let current = m.sample(t);
        for i in 0..3 {
            assert!(((after[i] - before[i]) / (2. * h) - current[i + 1]).abs() < 1e-8);
        }
    }
    assert!(m.sample(f64::NAN).into_iter().all(f64::is_nan));
    assert!(ConstantJerk::prescribed(0., 1., 0., 0., 2., 1., 0.).is_none());
    assert!(ConstantJerk::prescribed(0., 1., 0., 0., 2., 1., 0.75).is_none());
    assert!(ConstantJerk::limited(0., 1., 0., 0., 1., 0., 1.).is_none());
    assert!(ConstantJerk::limited(0., 1., 3., 0., 1., 2., 4.).is_none());
    // The general no-cruise formula would overlap the two jerk ramps.
    assert!(ConstantJerk::limited(0., 0.1, 0.5, 0.5, 3., 4., 4.).is_none());
    let still = ConstantJerk::limited(3., 3., 0., 0., 1., 2., 3.).unwrap();
    assert_eq!(still.sample(0.), [3., 0., 0., 0.]);
}
