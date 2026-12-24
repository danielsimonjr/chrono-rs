//! ChLineCam profiles with sinusoidal and piecewise cubic follower laws.
use chrono_rs::{
    cam::{Cam, Follower},
    functions,
    math::Vec3,
};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

fn followers() -> [Follower; 5] {
    [
        Follower::TranslatingInline {
            base_radius: 2.,
            roller_radius: 0.25,
        },
        Follower::TranslatingOffset {
            base_radius: 2.,
            roller_radius: 0.25,
            offset: -0.375,
        },
        Follower::TranslatingFlat { base_radius: 2. },
        Follower::OscillatingRoller {
            roller_radius: 0.25,
            arm_length: 1.5,
            distance: 3.,
            angle0: 0.75,
        },
        Follower::OscillatingFlat {
            offset: 0.375,
            distance: 3.,
            angle0: 0.75,
        },
    ]
}

#[test]
fn five_profiles_match_chrono_including_cubic_rise_boundaries() {
    let mut rows = include_str!("core-cam.csv").lines();
    for (index, follower) in followers().into_iter().enumerate() {
        let cases = if matches!(index, 2 | 4) { 2 } else { 4 };
        for flags in 0..cases {
            let cam = Cam::new(
                follower,
                [0.5, -1.25],
                0.3125,
                flags & 1 != 0,
                flags & 2 != 0,
            )
            .unwrap();
            for law in 0..2 {
                for i in 0..=8 {
                    let row: Vec<f64> = rows
                        .next()
                        .unwrap()
                        .split(',')
                        .map(|x| x.parse().unwrap())
                        .collect();
                    assert_eq!(row.len(), 10);
                    let u = i as f64 / 8.;
                    assert_eq!(&row[..4], &[index as f64, flags as f64, law as f64, u]);
                    let s = cam
                        .evaluate(u, |x| {
                            if law == 0 {
                                functions::sine(x, 0.125, 2. / TAU, 0.375, 0.0625)
                            } else {
                                functions::poly23(x, 0.25, FRAC_PI_2, 1.5 * PI)
                            }
                        })
                        .unwrap();
                    let actual = [
                        cam.base_radius(),
                        s.point.x,
                        s.point.y,
                        s.point.z,
                        s.pressure_angle,
                        s.curvature_radius,
                    ];
                    for (v, &reference) in actual.into_iter().zip(&row[4..]) {
                        assert!((v - reference).abs() < 1e-12, "{row:?}, got {actual:?}");
                    }
                }
            }
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn default_circle_and_oversize_roller_branch() {
    for (roller_radius, expected_x) in [(0., 2.), (0.25, 2.), (3., -2.)] {
        let follower = Follower::TranslatingInline {
            base_radius: 2.,
            roller_radius,
        };
        let cam = Cam::new(follower, [0.; 2], 0., false, false).unwrap();
        let s = cam.evaluate(0., |_| functions::constant(0.)).unwrap();
        assert!((s.point - Vec3::X * expected_x).norm() < 1e-14);
        assert_eq!(s.pressure_angle, 0.);
        assert!((s.curvature_radius - 2.).abs() < 1e-14);
    }
}

#[test]
fn rejects_invalid_parameters_and_singular_samples() {
    let make = |f| Cam::new(f, [0.; 2], 0., false, false);
    for bad in [
        Follower::TranslatingInline {
            base_radius: 1.,
            roller_radius: -0.1,
        },
        Follower::TranslatingFlat {
            base_radius: f64::NAN,
        },
        Follower::OscillatingRoller {
            roller_radius: 1.,
            arm_length: 1.,
            distance: 1.,
            angle0: 0.,
        },
        Follower::OscillatingFlat {
            offset: 2.,
            distance: 1.,
            angle0: 0.5,
        },
    ] {
        assert!(make(bad).is_none());
    }
    let cam = make(followers()[4]).unwrap();
    for u in [f64::NAN, -1., 1.1] {
        assert!(cam
            .evaluate(u, |_| panic!("invalid u reached motion law"))
            .is_none());
    }
    assert!(cam.evaluate(0., |_| [0., 1., 0., 0.]).is_none());
    assert!(cam.evaluate(0., |_| [0., 0., f64::INFINITY, 0.]).is_none());
    assert!(cam.evaluate(0., |_| [0., 0., 0., 0.]).is_some());
}
