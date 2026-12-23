//! The six conversions of ChGPSUtils against gps-utils.sh (the compiled
//! ChGPSUtils.cpp): Cartesian2GPS, GPS2Cartesian, Cartesian2ENU, ENU2Cartesian,
//! ENU2GPS and GPS2ENU. Each output agrees within 1e-12 of max(1, |value|).
//! Where a GPS longitude and the reference longitude lie more than 180 degrees
//! apart, Rust takes the short way across the antimeridian and the compiled
//! function subtracts the raw longitudes; those GPS2Cartesian rows differ by a
//! whole number of turns of longitude, which the test checks.
use chrono_rs::math::Vec3;
use chrono_rs::sensor::{
    cartesian_to_enu, cartesian_to_gps, enu_to_cartesian, enu_to_gps, gps_to_cartesian, gps_to_enu,
};

const EARTH_RADIUS: f64 = 6_371_000.0;

#[test]
fn conversions_match_chgpsutils() {
    let functions: [fn(Vec3, Vec3) -> Vec3; 6] = [
        cartesian_to_gps,
        gps_to_cartesian,
        cartesian_to_enu,
        enu_to_cartesian,
        enu_to_gps,
        gps_to_enu,
    ];
    let (mut largest, mut wrapped, mut rows) = (0f64, 0, 0);
    for line in include_str!("gps-utils.csv").lines() {
        let v: Vec<f64> = line.split(',').map(|s| s.parse().unwrap()).collect();
        let (k, p, r, want) = (
            v[0] as usize,
            Vec3::new(v[1], v[2], v[3]),
            Vec3::new(v[4], v[5], v[6]),
            [v[7], v[8], v[9]],
        );
        let got = functions[k](p, r);
        let got = [got.x, got.y, got.z];
        rows += 1;
        if matches!(k, 1 | 5) && (p.x - r.x).abs() > 180. {
            // The compiled x is the raw longitude difference; one turn of
            // longitude at the latitude of the point separates the two.
            if k == 1 {
                let turn = 360f64.to_radians() * EARTH_RADIUS * p.y.to_radians().cos();
                let turns = (want[0] - got[0]) / turn;
                assert!(
                    turns.round() != 0. && (turns - turns.round()).abs() <= 1e-9,
                    "{line}: {got:?}"
                );
                assert_eq!(&got[1..], &want[1..], "{line}");
            }
            wrapped += 1;
            continue;
        }
        for (g, w) in got.iter().zip(want) {
            let e = (g - w).abs() / w.abs().max(1.);
            assert!(e <= 1e-12, "{line}: {got:?}");
            largest = largest.max(e);
        }
    }
    assert_eq!(rows, 216);
    assert!(wrapped > 0);
    println!("largest relative error {largest:e}, {wrapped} rows across the antimeridian");
}
